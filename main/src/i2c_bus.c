#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include "bkhal/bkdelay.h"
#include "bkhal/bklog.h"
#include "bkhal/bktask.h"
#include "bkhal/bktime.h"

#include "i2c_bus.h"
#include "util.h"

#define I2C_UNSTICK_BITS 32

static const char *TAG = "I2C_BUS";

int i2c_bus_init(i2c_bus_t* bus, bkgpio_t gpio_sda, bkgpio_t gpio_scl, uint32_t speed_hz) {
	bus->gpio_sda = gpio_sda;
	bus->gpio_scl = gpio_scl;
	bus->speed_hz = speed_hz;
	bklock_mutex_init(&bus->lock);
	return bki2c_init(&bus->hal_bus);
}

int i2c_bus_deinit(i2c_bus_t* bus) {
	return bki2c_deinit(&bus->hal_bus);
}

static void i2c_unstick_bus(i2c_bus_t* bus) {
	bki2c_deinit(&bus->hal_bus); // TODO: assert-check return

	bkgpio_reset_pin(bus->gpio_sda);
	bkgpio_set_direction(bus->gpio_sda, BKGPIO_DIR_IN);
	bkgpio_reset_pin(bus->gpio_scl);
	bkgpio_set_direction(bus->gpio_scl, BKGPIO_DIR_OUT); // TODO: Shouldn't this be open drain?
	for (int i = 0; i < I2C_UNSTICK_BITS; i++) {
		bkgpio_set_level(bus->gpio_scl, 0);
		bkdelay_busy_us(DIV_ROUND_UP(1000000UL, bus->speed_hz));
		bkgpio_set_level(bus->gpio_scl, 1);
		bkdelay_busy_us(DIV_ROUND_UP(1000000UL, bus->speed_hz));
	}

	bki2c_init(&bus->hal_bus); // TODO: assert-check return
}

int i2c_bus_write_then_read(i2c_bus_t *bus, uint8_t address,
					 const uint8_t *data_write, unsigned int write_len,
					 uint8_t *data_read, unsigned int read_len) {
	bklock_mutex_acquire(&bus->lock);
	int err = bki2c_write_then_read(&bus->hal_bus, address, data_write, write_len, data_read, read_len);
	if (err == -ETIMEDOUT) {
		BK_LOGW(TAG, "I2C bus timeout, trying to unstick bus...");
		i2c_unstick_bus(bus);
	}
	bklock_mutex_release(&bus->lock);
	return err;
}

int i2c_bus_read_byte(i2c_bus_t *bus, uint8_t address, uint8_t reg, uint8_t *res) {
	return i2c_bus_write_then_read(bus, address, &reg, 1, res, 1);
}

int i2c_bus_write_byte(i2c_bus_t *bus, uint8_t address, uint8_t reg, uint8_t val) {
	uint8_t data[] = { reg, val };
	return i2c_bus_write_then_read(bus, address, data, 2, NULL, 0);
}

void i2c_bus_enter_soft_exclusive(i2c_bus_t *bus) {
	bklock_mutex_acquire(&bus->lock);
	bki2c_deinit(&bus->hal_bus); // TODO: assert-check return

	bkgpio_reset_pin(bus->gpio_sda);
	bkgpio_reset_pin(bus->gpio_scl);
	bkgpio_set_direction(bus->gpio_sda, BKGPIO_DIR_IN_OUT_OD);
	bkgpio_set_direction(bus->gpio_scl, BKGPIO_DIR_IN_OUT_OD);
	bkgpio_set_level(bus->gpio_sda, 1);
	bkgpio_set_level(bus->gpio_scl, 1);
}

void i2c_bus_leave_soft_exclusive(i2c_bus_t *bus) {
	bki2c_init(&bus->hal_bus); // TODO: assert-check return
	bklock_mutex_release(&bus->lock);
}

static int i2c_wait_bus_idle(i2c_bus_t *bus, unsigned int timeout_ms) {
	int64_t deadline = bktime_get_monotonic_us() + (int64_t)timeout_ms * 1000LL;
	bool level_sda, level_scl;
	do {
		level_sda = bkgpio_get_level(bus->gpio_sda);
		level_scl = bkgpio_get_level(bus->gpio_scl);
		if (!level_sda || !level_scl) {
			int64_t now = bktime_get_monotonic_us();
			if (now > deadline) {
				return -ETIMEDOUT;
			}
			bktask_yield();
		}
	} while (!level_sda || !level_scl);

	return 0;
}

static int i2c_wait_clock_idle(i2c_bus_t *bus, unsigned int timeout_ms) {
	int64_t deadline = bktime_get_monotonic_us() + (int64_t)timeout_ms * 1000LL;
	bool level_scl;
	do {
		level_scl = bkgpio_get_level(bus->gpio_scl);
		if (!level_scl) {
			int64_t now = bktime_get_monotonic_us();
			if (now > deadline) {
				return -ETIMEDOUT;
			}
			bktask_yield();
		}
	} while (!level_scl);

	return 0;
}

static int i2c_bus_clock_out_byte(i2c_bus_t *bus, uint8_t datum, unsigned int clock_stretch_timeout_ms) {
	/* Clock out bits */
	for (int i = 7; i >= 0; i--) {
		unsigned int bit = datum & (1 << i);
		bkgpio_set_level(bus->gpio_scl, 0);
		bkdelay_busy_us(DIV_ROUND_UP(1000000UL / 4UL, bus->speed_hz));
		bkgpio_set_level(bus->gpio_sda, bit ? 1 : 0);
		bkdelay_busy_us(DIV_ROUND_UP(1000000UL / 4UL, bus->speed_hz));
		bkgpio_set_level(bus->gpio_scl, 1);
		bkdelay_busy_us(DIV_ROUND_UP(1000000UL / 2UL, bus->speed_hz));
		int err = i2c_wait_clock_idle(bus, clock_stretch_timeout_ms);
		if (err) {
			BK_LOGE(TAG, "Clock stretch timeout after bit %u", i);
			return err;
		}
	}

	/* Release SDA for ack */
	bkgpio_set_level(bus->gpio_scl, 0);
	bkdelay_busy_us(DIV_ROUND_UP(1000000UL / 4UL, bus->speed_hz));
	bkgpio_set_level(bus->gpio_sda, 1);
	bkdelay_busy_us(DIV_ROUND_UP(1000000UL / 4UL, bus->speed_hz));
	bkgpio_set_level(bus->gpio_scl, 1);
	bkdelay_busy_us(DIV_ROUND_UP(1000000UL, bus->speed_hz));

	/* Wait for clock stretching */
	int err = i2c_wait_clock_idle(bus, clock_stretch_timeout_ms);

	/* Finish clock pulse */
	bkdelay_busy_us(DIV_ROUND_UP(1000000UL / 2UL, bus->speed_hz));
	bkgpio_set_level(bus->gpio_scl, 0);
	bkdelay_busy_us(DIV_ROUND_UP(1000000UL / 4UL, bus->speed_hz));

	return err;
}

static int i2c_bus_clock_in_byte(i2c_bus_t *bus, uint8_t *datum, bool ack, unsigned int clock_stretch_timeout_ms) {
	/* Clock in bits */
	uint8_t byt = 0;
	for (int i = 7; i >= 0; i--) {
		bkgpio_set_level(bus->gpio_scl, 0);
		bkdelay_busy_us(DIV_ROUND_UP(1000000UL / 2UL, bus->speed_hz));
		bkgpio_set_level(bus->gpio_scl, 1);
		bkdelay_busy_us(DIV_ROUND_UP(1000000UL / 4UL, bus->speed_hz));
		int err = i2c_wait_clock_idle(bus, clock_stretch_timeout_ms);
		if (err) {
			BK_LOGE(TAG, "Clock stretch timeout on bit %u", i);
			return err;
		}
		bool bit = gpio_get_level(bus->gpio_sda);
		byt |= (bit ? 1 : 0) << i;
		bkdelay_busy_us(DIV_ROUND_UP(1000000UL / 4UL, bus->speed_hz));
	}
	*datum = byt;

	/* Send ack / nak */
	bkgpio_set_level(bus->gpio_scl, 0);
	bkdelay_busy_us(DIV_ROUND_UP(1000000UL / 4UL, bus->speed_hz));
	bkgpio_set_level(bus->gpio_sda, ack ? 0 : 1);
	bkdelay_busy_us(DIV_ROUND_UP(1000000UL / 4UL, bus->speed_hz));
	bkgpio_set_level(bus->gpio_scl, 1);

	/* SDA back to idle */
	bkdelay_busy_us(DIV_ROUND_UP(1000000UL / 2UL, bus->speed_hz));
	bkgpio_set_level(bus->gpio_scl, 0);
	bkdelay_busy_us(DIV_ROUND_UP(1000000UL / 4UL, bus->speed_hz));
	bkgpio_set_level(bus->gpio_sda, 1);

	return 0;
}

int i2c_bus_soft_write_then_read(i2c_bus_t *bus, uint8_t address,
                                       const uint8_t *data_write, unsigned int write_len,
                                       uint8_t *data_read, unsigned int read_len,
				       unsigned int idle_timeout_ms) {

	/* Wait for bus to become idle */
	bkgpio_set_level(bus->gpio_sda, 1);
	bkgpio_set_level(bus->gpio_scl, 1);
	int err = i2c_wait_bus_idle(bus, idle_timeout_ms);
	if (err) {
		BK_LOGE(TAG, "Bus did not become idle");
		return err;
	}

	/* Send start condition */
	bkgpio_set_level(bus->gpio_sda, 0);
	bkdelay_busy_us(DIV_ROUND_UP(1000000UL, bus->speed_hz));

	err = i2c_wait_clock_idle(bus, idle_timeout_ms);
	if (err) {
		BK_LOGE(TAG, "Clock stretch timeout after start condition");
		return err;
	}

	/* Send address (W) */
	err = i2c_bus_clock_out_byte(bus, address << 1, idle_timeout_ms);
	if (err) {
		BK_LOGE(TAG, "Clock stretch timeout after address (W)");
		return err;
	}

	bkdelay_busy_us(DIV_ROUND_UP(1000000UL, bus->speed_hz));
	/* Send data */
	for (unsigned int i = 0; i < write_len; i++) {
		err = i2c_bus_clock_out_byte(bus, data_write[i], idle_timeout_ms);
		if (err) {
			BK_LOGE(TAG, "Clock stretch timeout on byte %u", i);
			return err;
		}
	}

	if (read_len) {
		/* Send repeated start */
		bkgpio_set_level(bus->gpio_sda, 1);
		bkdelay_busy_us(DIV_ROUND_UP(1000000UL / 2UL, bus->speed_hz));
		bkgpio_set_level(bus->gpio_scl, 1);
		bkdelay_busy_us(DIV_ROUND_UP(1000000UL / 2UL, bus->speed_hz));
		bkgpio_set_level(bus->gpio_sda, 0);
		bkdelay_busy_us(DIV_ROUND_UP(1000000UL / 2UL, bus->speed_hz));

		err = i2c_wait_clock_idle(bus, idle_timeout_ms);
		if (err) {
			BK_LOGE(TAG, "Clock stretch timeout after repeated start condition");
			return err;
		}

		/* Send address (R) */
		err = i2c_bus_clock_out_byte(bus, (address << 1) | 1, idle_timeout_ms);
		if (err) {
			BK_LOGE(TAG, "Clock stretch timeout after address (R)");
			return err;
		}

		bkdelay_busy_us(DIV_ROUND_UP(1000000UL, bus->speed_hz));
		/* Receive data */
		for (unsigned int i = 0; i < read_len; i++) {
			i2c_bus_clock_in_byte(bus, &data_read[i], i != read_len - 1, idle_timeout_ms);
		}
	}

	/* Send stop condition */
	bkgpio_set_level(bus->gpio_sda, 0);
	bkdelay_busy_us(DIV_ROUND_UP(1000000UL / 2UL, bus->speed_hz));
	bkgpio_set_level(bus->gpio_scl, 1);
	bkdelay_busy_us(DIV_ROUND_UP(1000000UL / 2UL, bus->speed_hz));
	bkgpio_set_level(bus->gpio_sda, 1);
	bkdelay_busy_us(DIV_ROUND_UP(1000000UL / 2UL, bus->speed_hz));
	return 0;
}
