#include "power_control.h"

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include "bkhal/bkassert.h"
#include "bkhal/bkdelay.h"
#include "bkhal/bkgpio.h"
#include "bkhal/bklog.h"
#include "bkhal/bktime.h"

#include "debounce.h"
#include "scheduler.h"
#include "shared_config.h"
#include "util.h"

#define GPIO_POWER_ON	10
#define GPIO_CHARGE_EN	 1

#define CHARGER_WATCHDOG_RESET_INTERVAL_MS	10000
#define INPUT_RECONNECT_TIME_MS			 5000

#define DEFAULT_BATTERY_DISCHARGE_SOC	60
#define BATTERY_DISCHARGE_MIN_SOC	40

typedef enum power_state {
	POWER_STATE_ON,
	POWER_STATE_SOFT_OFF,
	POWER_STATE_HARD_OFF
} power_state_t;

typedef enum battery_storage_state {
	BATTERY_STORAGE_STATE_IDLE,
	BATTERY_STORAGE_STATE_CHARGING,
	BATTERY_STORAGE_STATE_DISCHARGING,
	BATTERY_STORAGE_STATE_TERMINATE,
	BATTERY_STORAGE_STATE_DONE,
} battery_storage_state_t;

typedef struct power_control {
	bq24295_t *charger;
	bq27546_t *gauge;
	int64_t timestamp_charger_watchdog_reset;
	shared_config_t shared_cfg;
	debounce_bool_t power_switch_debounce;
	debounce_bool_t power_good_debounce;
	power_state_t power_state;
	battery_storage_state_t battery_storage_state;
	int64_t timestamp_input_reconnect;
	bool ignore_power_switch;
	bool battery_discharge_mode_enabled;
	unsigned int battery_discharge_soc;
	scheduler_task_t update_task;
} power_control_t;

#define FLAG_IGNORE_POWER_SWITCH	BIT(0)
#define FLAG_BATTERY_DISCHARGE_MODE	BIT(1)

typedef struct power_control_packet {
	uint8_t packet_type;
	uint8_t flags;
	uint8_t battery_discharge_soc;
	shared_config_hdr_t shared_cfg_hdr;
} __attribute__((packed)) power_control_packet_t;

static const char *TAG = "power_control";

static power_control_t power_control = { 0 };

static void power_control_tx(void) {
	power_control_packet_t packet = {
		WIRELESS_PACKET_TYPE_POWER_CONTROL,
		.flags =
			(power_control.ignore_power_switch ? FLAG_IGNORE_POWER_SWITCH : 0) |
			(power_control.battery_discharge_mode_enabled ? FLAG_BATTERY_DISCHARGE_MODE : 0),
		.battery_discharge_soc = power_control.battery_discharge_soc
	};
	shared_config_hdr_init(&power_control.shared_cfg, &packet.shared_cfg_hdr);
	wireless_broadcast((const uint8_t *)&packet, sizeof(packet));
	shared_config_tx_done(&power_control.shared_cfg);
}

static void config_changed(void) {
	shared_config_update_local(&power_control.shared_cfg);

	for (int i = 0; i < SHARED_CONFIG_TX_TIMES; i++) {
		power_control_tx();
	}
}

void power_control_rx(const wireless_packet_t *packet) {
	power_control_packet_t config_packet;
	if (packet->len < sizeof(config_packet)) {
		BK_LOGD(TAG, "Received short packet, expected %u bytes but got only %u bytes",
		         sizeof(config_packet), packet->len);
		return;
	}
	memcpy(&config_packet, packet->data, sizeof(config_packet));

	if (shared_config_update_remote(&power_control.shared_cfg, &config_packet.shared_cfg_hdr)) {
		power_control.ignore_power_switch = !!(config_packet.flags & FLAG_IGNORE_POWER_SWITCH);
		power_control.battery_discharge_mode_enabled = !!(config_packet.flags & FLAG_BATTERY_DISCHARGE_MODE);

		unsigned int target_soc = config_packet.battery_discharge_soc;
		if (target_soc >= BATTERY_DISCHARGE_MIN_SOC && target_soc <= 100) {
			power_control.battery_discharge_soc = target_soc;
		}
	}
}

static void force_input_current_limit(void) {
	int err;
	unsigned int current_limit_ma;
	err = bq24295_get_input_current_limit(power_control.charger, &current_limit_ma);
	if (err) {
		BK_LOGW(TAG, "Failed to check input current limit: %d", err);
		return;
	}

	if (current_limit_ma != 1500) {
		bq24295_set_input_current_limit(power_control.charger, 1500);
	}
}

static void set_charger_enable(bool enable) {
	if (enable) {
		bkgpio_set_level(GPIO_CHARGE_EN, 0);
	} else {
		bkgpio_set_level(GPIO_CHARGE_EN, 1);
	}
}

static void disconnect_battery(void) {
	// Disable watchdog and other timers
	BK_ASSERT_ZERO(bq24295_set_watchdog_timeout(power_control.charger, BQ24295_WATCHDOG_TIMEOUT_DISABLED));
	// Disable BATFET
	BK_ASSERT_ZERO(bq24295_set_shutdown(power_control.charger, true));
}

static void reconnect_battery(void) {
	// Reenable watchdog and other timers
	BK_ASSERT_ZERO(bq24295_set_watchdog_timeout(power_control.charger, BQ24295_WATCHDOG_TIMEOUT_40S));
	// Enable BATFET
	BK_ASSERT_ZERO(bq24295_set_shutdown(power_control.charger, false));
}

static void battery_storage_update(void) {
	if (!power_control.gauge || !power_control.charger) {
		return;
	}

	int soc = bq27546_get_state_of_charge_percent(power_control.gauge);

	if (soc < 0) {
		BK_LOGW(TAG, "Failed to read battery SoC, ignoring SoC target mode");
		return;
	}

	switch (power_control.battery_storage_state) {
	case BATTERY_STORAGE_STATE_IDLE:
		if (power_control.battery_discharge_mode_enabled) {
			BK_LOGI(TAG, "Battery storage mode enabled");
			BK_LOGI(TAG, "Enabling BATFET...");
			reconnect_battery();
			BK_LOGI(TAG, "IDLE -> CHARGING");
			power_control.battery_storage_state = BATTERY_STORAGE_STATE_CHARGING;
		}
		break;
	case BATTERY_STORAGE_STATE_CHARGING:
		if (!power_control.battery_discharge_mode_enabled ||
		    soc == power_control.battery_discharge_soc) {
			BK_LOGI(TAG, "Battery storage mode disabled or soc == target_soc");
			power_control.timestamp_input_reconnect = bktime_get_monotonic_us();
			BK_LOGI(TAG, "CHARGING -> TERMINATE");
			power_control.battery_storage_state = BATTERY_STORAGE_STATE_TERMINATE;
		} else if (soc > power_control.battery_discharge_soc) {
			BK_LOGI(TAG, "Above target SoC");
			BK_LOGI(TAG, "Disabling charger...");
			set_charger_enable(false);
			BK_LOGI(TAG, "Enabling HIZ mode...");
			BK_ASSERT_ZERO(bq24295_set_hiz_enable(power_control.charger, true));
			BK_LOGI(TAG, "CHARGING -> DISCHARGING");
			power_control.battery_storage_state = BATTERY_STORAGE_STATE_DISCHARGING;
		}
		break;
	case BATTERY_STORAGE_STATE_DISCHARGING:
		if (!power_control.battery_discharge_mode_enabled ||
		    soc == power_control.battery_discharge_soc) {
			BK_LOGI(TAG, "Battery storage mode disabled or soc == target_soc");
			BK_ASSERT_ZERO(bq24295_set_hiz_enable(power_control.charger, false));
			power_control.timestamp_input_reconnect = bktime_get_monotonic_us();
			BK_LOGI(TAG, "DISCHARGING -> TERMINATE");
			power_control.battery_storage_state = BATTERY_STORAGE_STATE_TERMINATE;
		} else if (soc < power_control.battery_discharge_soc) {
			BK_LOGI(TAG, "Below target SoC");
			BK_LOGI(TAG, "Disabling HIZ mode...");
			BK_ASSERT_ZERO(bq24295_set_hiz_enable(power_control.charger, false));
			BK_LOGI(TAG, "Enabling charger...");
			set_charger_enable(true);
			BK_LOGI(TAG, "DISCHARGING -> CHARGING");
			power_control.battery_storage_state = BATTERY_STORAGE_STATE_CHARGING;
		}
		break;
	case BATTERY_STORAGE_STATE_TERMINATE: {
		int64_t now = bktime_get_monotonic_us();
		if (now > power_control.timestamp_input_reconnect + MS_TO_US(INPUT_RECONNECT_TIME_MS)) {
			BK_LOGI(TAG, "Battery reconnect time elapsed");
			if (power_control.battery_discharge_mode_enabled) {
				BK_LOGI(TAG, "Disabling charger...");
				set_charger_enable(false);
				BK_LOGI(TAG, "Disabling BATFET...");
				disconnect_battery();
				BK_LOGI(TAG, "TERMINATE -> DONE");
				power_control.battery_storage_state = BATTERY_STORAGE_STATE_DONE;
			} else {
				if (power_control.power_state == POWER_STATE_HARD_OFF) {
					BK_LOGI(TAG, "Disabling BATFET...");
					disconnect_battery();
				}
				BK_LOGI(TAG, "TERMINATE -> IDLE");
				power_control.battery_storage_state = BATTERY_STORAGE_STATE_IDLE;
			}
		}
		break;
	}
	case BATTERY_STORAGE_STATE_DONE:
		if (!power_control.battery_discharge_mode_enabled) {
			BK_LOGI(TAG, "Battery storage mode disabled");
			if (power_control.power_state != POWER_STATE_HARD_OFF) {
				BK_LOGI(TAG, "Enabling BATFET...");
				reconnect_battery();
			}
			set_charger_enable(true);
			BK_LOGI(TAG, "DONE -> IDLE");
			power_control.battery_storage_state = BATTERY_STORAGE_STATE_IDLE;
		}
	}
}

static void power_control_update(void *arg) {
	if (!power_control.gauge || !power_control.charger) {
		return;
	}

	bool power_switch_state = bkgpio_get_level(GPIO_POWER_ON) || power_control.ignore_power_switch;
	debounce_bool_update(&power_control.power_switch_debounce, power_switch_state);
	switch (power_control.power_state) {
	case POWER_STATE_ON:
		if (debounce_bool_get_value(&power_control.power_switch_debounce) == DEBOUNCE_FALSE) {
			debounce_bool_reset(&power_control.power_good_debounce);
			power_control.power_state = POWER_STATE_SOFT_OFF;
		}
		break;
	case POWER_STATE_SOFT_OFF:
		if (debounce_bool_get_value(&power_control.power_switch_debounce) == DEBOUNCE_TRUE) {
			power_control.power_state = POWER_STATE_ON;
		} else if (debounce_bool_get_value(&power_control.power_switch_debounce) == DEBOUNCE_FALSE) {
			bool power_good;
			int err = bq24295_is_power_good(power_control.charger, &power_good);
			if (!err && debounce_bool_update(&power_control.power_good_debounce, power_good) &&
			    debounce_bool_get_value(&power_control.power_good_debounce) == DEBOUNCE_FALSE) {
				if (!power_control.battery_discharge_mode_enabled) {
					disconnect_battery();
				}
				power_control.power_state = POWER_STATE_HARD_OFF;
			}
		}
		break;
	case POWER_STATE_HARD_OFF:
		if (debounce_bool_get_value(&power_control.power_switch_debounce) == DEBOUNCE_TRUE) {
			power_control.power_state = POWER_STATE_ON;
		}
	}

	uint64_t now = bktime_get_monotonic_us();
	uint64_t ms_since_last_watchdog_reset = (now - power_control.timestamp_charger_watchdog_reset) / 1000LL;
	if (ms_since_last_watchdog_reset >= CHARGER_WATCHDOG_RESET_INTERVAL_MS) {
		battery_storage_update();
		force_input_current_limit();
		bq24295_watchdog_reset(power_control.charger);
		power_control.timestamp_charger_watchdog_reset = now;
	}

	if (shared_config_should_tx(&power_control.shared_cfg)) {
		power_control_tx();
	}
	scheduler_schedule_task_relative(&power_control.update_task, power_control_update, NULL, MS_TO_US(250));
}

int power_control_init(bq24295_t *charger, bq27546_t *gauge) {
	if (charger) {
		bkgpio_reset_pin(GPIO_CHARGE_EN);
		bkgpio_set_direction(GPIO_CHARGE_EN, BKGPIO_DIR_OUT);
		set_charger_enable(true);

		bkgpio_reset_pin(GPIO_POWER_ON);
		bkgpio_set_direction(GPIO_POWER_ON, BKGPIO_DIR_IN);
		bkgpio_set_pull_mode(GPIO_POWER_ON, BKGPIO_PULL_DOWN);

		// Enable BATFET
		int err = bq24295_set_shutdown(charger, false);
		if (err) {
			BK_LOGE(TAG, "Failed to enable batfet: %d", err);
			return err;
		}

		// Reset charger to default settings
		err = bq24295_reset(charger);
		if (err) {
			BK_LOGE(TAG, "Failed to reset charger: %d", err);
			return err;
		}
		bkdelay_ms(10);

		// Setup charger settings
		// Min system voltage 3.0V
		err = bq24295_set_min_system_voltage(charger, 3000);
		if (err) {
			BK_LOGE(TAG, "Failed to set minimum system voltage: %d", err);
			return err;
		}
		// Boost voltage 4.55V
		err = bq24295_set_boost_voltage(charger, 4550);
		if (err) {
			BK_LOGE(TAG, "Failed to set LED boost voltage: %d", err);
			return err;
		}
		// Set input current limit to 1A
		err = bq24295_set_input_current_limit(charger, 1500);
		if (err) {
			BK_LOGE(TAG, "Failed to set input current limit: %d", err);
			return err;
		}
		// Set charging current to 1024mA
		err = bq24295_set_charge_current(charger, 1024);
		if (err) {
			BK_LOGE(TAG, "Failed to set charging current: %d", err);
			return err;
		}
		// Terminate charge at 128mA
		err = bq24295_set_termination_current(charger, 128);
		if (err) {
			BK_LOGE(TAG, "Failed to set charge termination current: %d", err);
			return err;
		}
		// Assert battery low at 2.8V
		err = bq24295_set_battery_low_threshold(charger, BQ24295_BATTERY_LOW_THRESHOLD_2_8V);
		if (err) {
			BK_LOGE(TAG, "Failed to set battery low threshold: %d", err);
			return err;
		}
		// Recharge battery if 300mV below charging voltage after charging
		err = bq24295_set_recharge_threshold(charger, BQ24295_RECHARGE_THRESHOLD_300MV);
		if (err) {
			BK_LOGE(TAG, "Failed to set recharge threshold: %d", err);
			return err;
		}
	}

	power_control.charger = charger;
	power_control.gauge = gauge;
	power_control.battery_discharge_soc = DEFAULT_BATTERY_DISCHARGE_SOC;
	power_control.power_state = POWER_STATE_ON;
	power_control.battery_storage_state = BATTERY_STORAGE_STATE_CHARGING;

	if (charger) {
		debounce_bool_init(&power_control.power_switch_debounce, 3);
		debounce_bool_init(&power_control.power_good_debounce, 5);
	}

	scheduler_task_init(&power_control.update_task);
	scheduler_schedule_task_relative(&power_control.update_task, power_control_update, NULL, MS_TO_US(100));
	return 0;
}

void power_control_set_ignore_power_switch(bool ignore) {
	if (ignore != power_control.ignore_power_switch) {
		power_control.ignore_power_switch = ignore;
		config_changed();
	}
}

bool power_control_is_powered_off(void) {
	return power_control.power_state != POWER_STATE_ON;
}

void power_control_set_battery_storage_mode_enable(bool enable) {
	if (enable != power_control.battery_discharge_mode_enabled) {
		power_control.battery_discharge_mode_enabled = enable;
		config_changed();
	}
}

bool power_control_is_battery_storage_mode_enabled() {
	return power_control.battery_discharge_mode_enabled;
}

int power_control_set_battery_storage_soc(unsigned int target_soc) {
	if (target_soc < BATTERY_DISCHARGE_MIN_SOC || target_soc > 100) {
		return -EINVAL;
	}

	if (target_soc != power_control.battery_discharge_soc) {
		power_control.battery_discharge_soc = target_soc;
		config_changed();
	}
	return 0;
}
