#include "shell.h"

#include <errno.h>
#include <stdio.h>

#include <esp_console.h>
#include <esp_log.h>
#include <esp_system.h>
#include <argtable3/argtable3.h>

#include "brightness.h"
#include "color_channel_offset.h"
#include "color_override.h"
#include "default_color.h"
#include "neighbour.h"
#include "node_info.h"
#include "ota.h"
#include "platform_laempan.h"
#include "power_control.h"
#include "rainbow_fade.h"
#include "reboot.h"
#include "settings.h"
#include "state_of_charge.h"
#include "uid.h"
#include "usb.h"
#include "util.h"
#include "wireless.h"

static const char *TAG = "repl";

void main_loop_lock(void);
void main_loop_unlock(void);

static bonk_t *the_bonk;
static platform_t *platform;

static int serve_ota(int argc, char **argv) {
	main_loop_lock();
	esp_err_t err = ota_serve_update(true);
	if (err) {
		printf("Failed to start serving updates: %d\r\n", err);
	} else {
		printf("Serving OTA update to neighbours\r\n");
	}
	main_loop_unlock();
	return 0;
}

static int stop_serving_ota(int argc, char **argv) {
	main_loop_lock();
	ota_serve_update(false);
	main_loop_unlock();
	return 0;
}

static int list_neighbours(int argc, char **argv) {
	main_loop_lock();
	neighbour_print_list();
	main_loop_unlock();
	return 0;
}

static int parse_mac_address(const char *str, uint8_t *address) {
	int num_bytes_out = 0;
	while (*str && num_bytes_out < ESP_NOW_ETH_ALEN) {
		if (*str == ':') {
			str++;
			continue;
		}

		if (!str[1]) {
			return -EINVAL;
		}

		address[num_bytes_out++] = hex_to_byte(str);
		str += 2;
	}

	return num_bytes_out == ESP_NOW_ETH_ALEN ? 0 : -EINVAL;
}

static struct {
	struct arg_str *address;
	struct arg_end *end;
} node_info_args;

static int node_info(int argc, char **argv) {
	node_info_args.address->sval[0] = "";

	int errors = arg_parse(argc, argv, (void **)&node_info_args);
	if (errors) {
		arg_print_errors(stderr, node_info_args.end, argv[0]);
		return 1;
	}

	if (node_info_args.address->sval[0] && strlen(node_info_args.address->sval[0])) {
		uint8_t address[ESP_NOW_ETH_ALEN];
		int err = parse_mac_address(node_info_args.address->sval[0], address);
		if (err) {
			fprintf(stderr, "'%s' is not a valid node address\r\n", node_info_args.address->sval[0]);
			return 1;
		}

		main_loop_lock();
		const neighbour_t *neigh = neighbour_find_by_address(address);
		if (neigh) {
			node_info_print_remote(neigh);
		} else {
			fprintf(stderr, "No neighbour with address '%s' found\r\n", node_info_args.address->sval[0]);
		}
		main_loop_unlock();
	} else {
		main_loop_lock();
		node_info_print_local();
		main_loop_unlock();
	}
	return 0;
}

static int ota_status(int argc, char **argv) {
	main_loop_lock();
	ota_print_status();
	main_loop_unlock();
	return 0;
}

static int ota_ignore_version(int argc, char **argv) {
	ota_set_ignore_version(true);
	return 0;
}

static struct {
	struct arg_str *address;
	struct arg_end *end;
} reboot_args;

static int reboot(int argc, char **argv) {
	reboot_args.address->sval[0] = "";

	int errors = arg_parse(argc, argv, (void **)&reboot_args);
	if (errors) {
		arg_print_errors(stderr, reboot_args.end, argv[0]);
		return 1;
	}

	if (reboot_args.address->sval[0] && strlen(reboot_args.address->sval[0])) {
		uint8_t address[ESP_NOW_ETH_ALEN];
		int err = parse_mac_address(reboot_args.address->sval[0], address);
		if (err) {
			fprintf(stderr, "'%s' is not a valid node address\r\n", reboot_args.address->sval[0]);
			return 1;
		}

		reboot_tx(address);
	} else {
		esp_restart();
	}

	return 0;
}

static struct {
	struct arg_str *address;
	struct arg_str *enable;
	struct arg_end *end;
} uid_args;

static int parse_on_off(const char *str, bool *on) {
	if (!strcasecmp(str, "on") ||
	    !strcasecmp(str, "true") ||
	    !strcasecmp(str, "enable") ||
	    !strcasecmp(str, "1")) {
		*on = true;
		return 0;
	}
	if (!strcasecmp(str, "off") ||
	    !strcasecmp(str, "false") ||
	    !strcasecmp(str, "disable") ||
	    !strcasecmp(str, "0")) {
		*on = false;
		return 0;
	}

	return -EINVAL;
}

static int uid(int argc, char **argv) {
	uid_args.address->sval[0] = "";
	uid_args.enable->sval[0] = "";

	int errors = arg_parse(argc, argv, (void **)&uid_args);
	if (errors) {
		arg_print_errors(stderr, uid_args.end, argv[0]);
		return 1;
	}

	uint8_t address[ESP_NOW_ETH_ALEN];
	int err = parse_mac_address(uid_args.address->sval[0], address);
	if (err) {
		fprintf(stderr, "'%s' is not a valid node address\r\n", uid_args.address->sval[0]);
		return 1;
	}

	bool enable;
	err = parse_on_off(uid_args.enable->sval[0], &enable);
	if (err) {
		fprintf(stderr, "'%s' is neither on nor off\r\n", uid_args.enable->sval[0]);
		return 1;
	}

	uid_enable(address, enable);
	uid_enable(address, enable);
	uid_enable(address, enable);

	return 0;
}

static struct {
	struct arg_str *enable;
	struct arg_end *end;
} rainbow_fade_args;

static int rainbow_fade(int argc, char **argv) {
	rainbow_fade_args.enable->sval[0] = "";
	int errors = arg_parse(argc, argv, (void **)&rainbow_fade_args);
	if (errors) {
		arg_print_errors(stderr, rainbow_fade_args.end, argv[0]);
		return 1;
	}

	bool enable;
	int err = parse_on_off(rainbow_fade_args.enable->sval[0], &enable);
	if (err) {
		fprintf(stderr, "'%s' is neither on nor off\r\n", rainbow_fade_args.enable->sval[0]);
		return 1;
	}

	rainbow_fade_set_enable(enable);

	return 0;
}

static struct {
	struct arg_str *enable;
	struct arg_end *end;
} rainbow_fade_rssi_delay_args;

static int rainbow_fade_rssi_delay(int argc, char **argv) {
	rainbow_fade_rssi_delay_args.enable->sval[0] = "";
	int errors = arg_parse(argc, argv, (void **)&rainbow_fade_rssi_delay_args);
	if (errors) {
		arg_print_errors(stderr, rainbow_fade_rssi_delay_args.end, argv[0]);
		return 1;
	}

	bool enable;
	int err = parse_on_off(rainbow_fade_rssi_delay_args.enable->sval[0], &enable);
	if (err) {
		fprintf(stderr, "'%s' is neither on nor off\r\n", rainbow_fade_rssi_delay_args.enable->sval[0]);
		return 1;
	}

	rainbow_fade_set_phase_shift_enable(enable);

	return 0;
}

typedef struct rssi_delay_model_args {
	struct arg_int *threshold;
	struct arg_int *limit;
	struct arg_int *delay;
	struct arg_int *delay_limit;
} rssi_delay_model_args_t;

static int handle_rssi_delay_model_args(const rssi_delay_model_args_t *args, neighbour_rssi_delay_model_t *model) {
	int threshold = *args->threshold->ival;
	if (threshold < -128 || threshold > 127) {
		fprintf(stderr, "RSSI threshold must be -128 - 127\r\n");
		return 1;
	}

	int limit = *args->limit->ival;
	if (limit < -128 || limit > 127) {
		fprintf(stderr, "RSSI limit must be -128 - 127\r\n");
		return 1;
	}

	model->us_delay_per_rssi_step = *args->delay->ival;
	model->delay_limit_us = *args->delay_limit->ival;
	model->delay_rssi_threshold = threshold;
	model->delay_rssi_limit = limit;
	return 0;
}

static struct {
	rssi_delay_model_args_t delay_model_args;
	struct arg_end *end;
} rainbow_fade_rssi_delay_model_args;

static int rainbow_fade_rssi_delay_model(int argc, char **argv) {
	int errors = arg_parse(argc, argv, (void **)&rainbow_fade_rssi_delay_model_args);
	if (errors) {
		arg_print_errors(stderr, rainbow_fade_rssi_delay_model_args.end, argv[0]);
		return 1;
	}

	neighbour_rssi_delay_model_t delay_model;
	int err = handle_rssi_delay_model_args(&rainbow_fade_rssi_delay_model_args.delay_model_args, &delay_model);
	if (err) {
		return err;
	}

	rainbow_fade_set_rssi_delay_model(&delay_model);

	return 0;
}

static struct {
	struct arg_int *cycle_time_ms;
	struct arg_end *end;
} rainbow_fade_cycle_time_args;

static int rainbow_fade_cycle_time(int argc, char **argv) {
	int errors = arg_parse(argc, argv, (void **)&rainbow_fade_cycle_time_args);
	if (errors) {
		arg_print_errors(stderr, rainbow_fade_cycle_time_args.end, argv[0]);
		return 1;
	}

	int cycle_time_ms = *rainbow_fade_cycle_time_args.cycle_time_ms->ival;
	if (cycle_time_ms <= 0) {
		fprintf(stderr, "Cycle time must be >= 0\r\n");
		return 1;
	}

	rainbow_fade_set_cycle_time(cycle_time_ms);

	return 0;
}

static struct {
	struct arg_str *enable;
	struct arg_end *end;
} color_override_args;

static int color_override(int argc, char **argv) {
	color_override_args.enable->sval[0] = "";
	int errors = arg_parse(argc, argv, (void **)&color_override_args);
	if (errors) {
		arg_print_errors(stderr, color_override_args.end, argv[0]);
		return 1;
	}

	bool enable;
	int err = parse_on_off(color_override_args.enable->sval[0], &enable);
	if (err) {
		fprintf(stderr, "'%s' is neither on nor off\r\n", color_override_args.enable->sval[0]);
		return 1;
	}

	color_override_set_enable(enable);

	return 0;
}

typedef struct rgb16_args {
	struct arg_int *r;
	struct arg_int *g;
	struct arg_int *b;
} rgb16_args_t;

static int handle_rgb16_args(const rgb16_args_t *args, rgb16_t *color) {
	int r = *args->r->ival;
	if (r < 0 || r > 65535) {
		fprintf(stderr, "Red portion must be 0 - 65535\r\n");
		return 1;
	}

	int g = *args->g->ival;
	if (g < 0 || g > 65535) {
		fprintf(stderr, "Green portion must be 0 - 65535\r\n");
		return 1;
	}

	int b = *args->b->ival;
	if (b < 0 || b > 65535) {
		fprintf(stderr, "Blue portion must be 0 - 65535\r\n");
		return 1;
	}

	color->r = r;
	color->g = g;
	color->b = b;
	return 0;
}

typedef struct hsv_args {
	struct arg_int *h;
	struct arg_int *s;
	struct arg_int *v;
} hsv_args_t;

static int handle_hsv_args(const hsv_args_t *args, color_hsv_t *color) {
	int h = *args->h->ival;
	if (h < 0 || h > HSV_HUE_MAX) {
		fprintf(stderr, "Hue must be 0 - %u\r\n", HSV_HUE_MAX);
		return 1;
	}

	int s = *args->s->ival;
	if (s < 0 || s > HSV_SAT_MAX) {
		fprintf(stderr, "Saturation must be 0 - %u\r\n", HSV_SAT_MAX);
		return 1;
	}

	int v = *args->v->ival;
	if (v < 0 || v > HSV_VAL_MAX) {
		fprintf(stderr, "Brightness must be 0 - %u\r\n", HSV_VAL_MAX);
		return 1;
	}

	color->h = h;
	color->s = s;
	color->v = v;
	return 0;
}

static struct {
	rgb16_args_t rgb;
	struct arg_end *end;
} color_override_color_args;

static int color_override_color(int argc, char **argv) {
	int errors = arg_parse(argc, argv, (void **)&color_override_color_args);
	if (errors) {
		arg_print_errors(stderr, color_override_color_args.end, argv[0]);
		return 1;
	}

	rgb16_t color;
	int err = handle_rgb16_args(&color_override_color_args.rgb, &color);
	if (err) {
		return err;
	}
	color_override_set_color(&color);

	return 0;
}

static struct {
	struct arg_str *address;
	rgb16_args_t rgb;
	struct arg_int *duration;
	struct arg_end *end;
} color_override_remote_color_args;

static int color_override_remote_color(int argc, char **argv) {
	color_override_remote_color_args.address->sval[0] = "";
	int errors = arg_parse(argc, argv, (void **)&color_override_remote_color_args);
	if (errors) {
		arg_print_errors(stderr, color_override_remote_color_args.end, argv[0]);
		return 1;
	}

	bool broadcast = true;
	wireless_address_t dst_addr;
	if (strlen(color_override_remote_color_args.address->sval[0])) {
		int err = parse_mac_address(color_override_remote_color_args.address->sval[0], dst_addr);
		if (err) {
			fprintf(stderr, "'%s' is not a valid node address\r\n", color_override_remote_color_args.address->sval[0]);
			return err;
		}
		broadcast = false;
	}

	rgb16_t color;
	int err = handle_rgb16_args(&color_override_remote_color_args.rgb, &color);
	if (err) {
		return err;
	}

	int duration_ms = *color_override_remote_color_args.duration->ival;
	if (duration_ms <= 0) {
		fprintf(stderr, "duration must be >= 0\r\n");
		return 1;
	}

	main_loop_lock();
	int64_t now_global = neighbour_get_global_clock();
	int64_t override_stop = now_global + (int64_t)duration_ms * 1000LL;

	for (int i = 0; i < 3; i++) {
		if (broadcast) {
			color_override_broadcast(&color, now_global, override_stop);
		} else {
			color_override_tx(&color, now_global, override_stop, dst_addr);
		}
	}
	main_loop_unlock();

	return 0;
}

static struct {
	struct arg_str *enable;
	struct arg_end *end;
} bonk_args;

static int bonk(int argc, char **argv) {
	bonk_args.enable->sval[0] = "";
	int errors = arg_parse(argc, argv, (void **)&bonk_args);
	if (errors) {
		arg_print_errors(stderr, bonk_args.end, argv[0]);
		return 1;
	}

	bool enable;
	int err = parse_on_off(bonk_args.enable->sval[0], &enable);
	if (err) {
		fprintf(stderr, "'%s' is neither on nor off\r\n", bonk_args.enable->sval[0]);
		return 1;
	}

	main_loop_lock();
	bonk_set_enable(the_bonk, enable);
	main_loop_unlock();

	return 0;
}

static struct {
	struct arg_int *magnitude;
	struct arg_end *end;
} do_bonk_args;

static int do_bonk(int argc, char **argv) {
	do_bonk_args.magnitude->ival[0] = 10000;

	int errors = arg_parse(argc, argv, (void **)&do_bonk_args);
	if (errors) {
		arg_print_errors(stderr, do_bonk_args.end, argv[0]);
		return 1;
	}

	main_loop_lock();
	bonk_trigger(the_bonk, do_bonk_args.magnitude->ival[0]);
	main_loop_unlock();

	return 0;
}

static struct {
	struct arg_int *bonk_duration_ms;
	struct arg_end *end;
} bonk_duration_args;

static int bonk_duration(int argc, char **argv) {
	int errors = arg_parse(argc, argv, (void **)&bonk_duration_args);
	if (errors) {
		arg_print_errors(stderr, bonk_duration_args.end, argv[0]);
		return 1;
	}

	int bonk_duration_ms = *bonk_duration_args.bonk_duration_ms->ival;
	if (bonk_duration_ms < 0 || bonk_duration_ms > 65535) {
		fprintf(stderr, "Bonk duration must be 0ms - 65535ms\r\n");
		return 1;
	}

	main_loop_lock();
	bonk_set_duration(the_bonk, bonk_duration_ms);
	main_loop_unlock();

	return 0;
}

static struct {
	struct arg_str *enable;
	struct arg_end *end;
} bonk_rssi_delay_args;

static int bonk_rssi_delay(int argc, char **argv) {
	bonk_rssi_delay_args.enable->sval[0] = "";
	int errors = arg_parse(argc, argv, (void **)&bonk_rssi_delay_args);
	if (errors) {
		arg_print_errors(stderr, bonk_rssi_delay_args.end, argv[0]);
		return 1;
	}

	bool enable;
	int err = parse_on_off(bonk_rssi_delay_args.enable->sval[0], &enable);
	if (err) {
		fprintf(stderr, "'%s' is neither on nor off\r\n", bonk_rssi_delay_args.enable->sval[0]);
		return 1;
	}

	main_loop_lock();
	bonk_set_delay_enable(the_bonk, enable);
	main_loop_unlock();

	return 0;
}

static struct {
	rssi_delay_model_args_t delay_model_args;
	struct arg_end *end;
} bonk_rssi_delay_model_args;

static int bonk_rssi_delay_model(int argc, char **argv) {
	int errors = arg_parse(argc, argv, (void **)&bonk_rssi_delay_model_args);
	if (errors) {
		arg_print_errors(stderr, bonk_rssi_delay_model_args.end, argv[0]);
		return 1;
	}

	neighbour_rssi_delay_model_t delay_model;
	int err = handle_rssi_delay_model_args(&bonk_rssi_delay_model_args.delay_model_args, &delay_model);
	if (err) {
		return err;
	}

	main_loop_lock();
	bonk_set_rssi_delay_model(the_bonk, &delay_model);
	main_loop_unlock();

	return 0;
}

static struct {
	struct arg_str *enable;
	struct arg_end *end;
} bonk_decay_args;

static int bonk_decay(int argc, char **argv) {
	bonk_decay_args.enable->sval[0] = "";
	int errors = arg_parse(argc, argv, (void **)&bonk_decay_args);
	if (errors) {
		arg_print_errors(stderr, bonk_decay_args.end, argv[0]);
		return 1;
	}

	bool enable;
	int err = parse_on_off(bonk_decay_args.enable->sval[0], &enable);
	if (err) {
		fprintf(stderr, "'%s' is neither on nor off\r\n", bonk_decay_args.enable->sval[0]);
		return 1;
	}

	main_loop_lock();
	bonk_set_decay_enable(the_bonk, enable);
	main_loop_unlock();

	return 0;
}

static struct {
	struct arg_str *enable;
	struct arg_end *end;
} ignore_power_switch_args;

static int ignore_power_switch(int argc, char **argv) {
	ignore_power_switch_args.enable->sval[0] = "";
	int errors = arg_parse(argc, argv, (void **)&ignore_power_switch_args);
	if (errors) {
		arg_print_errors(stderr, ignore_power_switch_args.end, argv[0]);
		return 1;
	}

	bool enable;
	int err = parse_on_off(ignore_power_switch_args.enable->sval[0], &enable);
	if (err) {
		fprintf(stderr, "'%s' is neither on nor off\r\n", ignore_power_switch_args.enable->sval[0]);
		return 1;
	}

	main_loop_lock();
	power_control_set_ignore_power_switch(enable);
	main_loop_unlock();

	return 0;
}

static struct {
	hsv_args_t hsv;
	struct arg_end *end;
} default_color_args;

static int default_color(int argc, char **argv) {
	int errors = arg_parse(argc, argv, (void **)&default_color_args);
	if (errors) {
		arg_print_errors(stderr, default_color_args.end, argv[0]);
		return 1;
	}

	color_hsv_t color;
	int err = handle_hsv_args(&default_color_args.hsv, &color);
	if (err) {
		return err;
	}
	main_loop_lock();
	default_color_set_color(&color);
	main_loop_unlock();

	return 0;
}

static struct {
	struct arg_str *enable;
	struct arg_end *end;
} soc_display_args;

static int soc_display(int argc, char **argv) {
	soc_display_args.enable->sval[0] = "";
	int errors = arg_parse(argc, argv, (void **)&soc_display_args);
	if (errors) {
		arg_print_errors(stderr, soc_display_args.end, argv[0]);
		return 1;
	}

	bool enable;
	int err = parse_on_off(soc_display_args.enable->sval[0], &enable);
	if (err) {
		fprintf(stderr, "'%s' is neither on nor off\r\n", soc_display_args.enable->sval[0]);
		return 1;
	}

	main_loop_lock();
	state_of_charge_set_display_enable(enable);
	main_loop_unlock();

	return 0;
}

static struct {
	struct arg_str *enable;
	struct arg_end *end;
} wireless_encryption_args;

static int wireless_encryption(int argc, char **argv) {
	wireless_encryption_args.enable->sval[0] = "";
	int errors = arg_parse(argc, argv, (void **)&wireless_encryption_args);
	if (errors) {
		arg_print_errors(stderr, wireless_encryption_args.end, argv[0]);
		return 1;
	}

	bool enable;
	int err = parse_on_off(wireless_encryption_args.enable->sval[0], &enable);
	if (err) {
		fprintf(stderr, "'%s' is neither on nor off\r\n", wireless_encryption_args.enable->sval[0]);
		return 1;
	}

	wireless_set_encryption_enable(enable);

	return 0;
}

static struct {
	struct arg_str *disable;
	struct arg_end *end;
} usb_disable_args;

static int usb_disable(int argc, char **argv) {
	usb_disable_args.disable->sval[0] = "";
	int errors = arg_parse(argc, argv, (void **)&usb_disable_args);
	if (errors) {
		arg_print_errors(stderr, usb_disable_args.end, argv[0]);
		return 1;
	}

	bool disable;
	int err = parse_on_off(usb_disable_args.disable->sval[0], &disable);
	if (err) {
		fprintf(stderr, "'%s' is neither on nor off\r\n", usb_disable_args.disable->sval[0]);
		return 1;
	}

	main_loop_lock();
	if (disable && !usb_is_enable_overriden()) {
		fprintf(stderr, "WARNING: USB override not enabled, enabling it now!\r\n");
		usb_set_enable_override(true);
	}
	usb_set_enable(!disable);
	main_loop_unlock();

	return 0;
}

static struct {
	struct arg_str *enable;
	struct arg_end *end;
} usb_enable_override_args;

static int usb_enable_override(int argc, char **argv) {
	usb_enable_override_args.enable->sval[0] = "";
	int errors = arg_parse(argc, argv, (void **)&usb_enable_override_args);
	if (errors) {
		arg_print_errors(stderr, usb_enable_override_args.end, argv[0]);
		return 1;
	}

	if (usb_enable_override_args.enable->sval[0] && strlen(usb_enable_override_args.enable->sval[0])) {
		bool enable;
		int err = parse_on_off(usb_enable_override_args.enable->sval[0], &enable);
		if (err) {
			fprintf(stderr, "'%s' is neither on nor off\r\n", usb_enable_override_args.enable->sval[0]);
			return 1;
		}

		main_loop_lock();
		usb_set_enable_override(enable);
		main_loop_unlock();
	} else {
		bool enable = usb_is_enable_overriden();
		printf("USB enable override is %s\n", enable ? "enabled" : "disabled");
	}

	return 0;
}

static struct {
	struct arg_str *enable;
	struct arg_end *end;
} wireless_replay_protection_args;

static int wireless_replay_protection(int argc, char **argv) {
	wireless_replay_protection_args.enable->sval[0] = "";
	int errors = arg_parse(argc, argv, (void **)&wireless_replay_protection_args);
	if (errors) {
		arg_print_errors(stderr, wireless_replay_protection_args.end, argv[0]);
		return 1;
	}

	bool enable;
	int err = parse_on_off(wireless_replay_protection_args.enable->sval[0], &enable);
	if (err) {
		fprintf(stderr, "'%s' is neither on nor off\r\n", wireless_replay_protection_args.enable->sval[0]);
		return 1;
	}

	wireless_set_replay_protection_enable(enable);

	return 0;
}

static struct {
	struct arg_int *soc;
	struct arg_str *enable;
	struct arg_end *end;
} battery_storage_mode_args;

static int battery_storage_mode(int argc, char **argv) {
	battery_storage_mode_args.soc->ival[0] = -1;
	battery_storage_mode_args.enable->sval[0] = "";

	int errors = arg_parse(argc, argv, (void **)&battery_storage_mode_args);
	if (errors) {
		arg_print_errors(stderr, battery_storage_mode_args.end, argv[0]);
		return 1;
	}

	bool enable;
	int err = parse_on_off(battery_storage_mode_args.enable->sval[0], &enable);
	if (err) {
		fprintf(stderr, "'%s' is neither on nor off\r\n", wireless_replay_protection_args.enable->sval[0]);
		return 1;
	}

	main_loop_lock();
	if (battery_storage_mode_args.soc->count) {
		int target_soc = battery_storage_mode_args.soc->ival[0];
		if (target_soc < 0) {
			main_loop_unlock();
			fprintf(stderr, "Invalid target soc of %d%%\r\n", target_soc);
			return 1;
		}

		if (power_control_set_battery_storage_soc(target_soc)) {
			main_loop_unlock();
			fprintf(stderr, "Failed to set target soc to %d%%\r\n", target_soc);
			return 1;
		}
	}

	power_control_set_battery_storage_mode_enable(enable);
	main_loop_unlock();

	return 0;
}

static struct {
	struct arg_str *key;
	struct arg_end *end;
} wireless_key_args;

static int wireless_encryption_key(int argc, char **argv) {
	wireless_key_args.key->sval[0] = "";

	int errors = arg_parse(argc, argv, (void **)&wireless_key_args);
	if (errors) {
		arg_print_errors(stderr, wireless_key_args.end, argv[0]);
		return 1;
	}

	uint8_t key[WIRELESS_ENCRYPTION_KEY_SIZE];
	ssize_t decoded_len_or_err = hex_decode(key, sizeof(key), wireless_key_args.key->sval[0], strlen(wireless_key_args.key->sval[0]));
	if (decoded_len_or_err < 0) {
		esp_err_t err = decoded_len_or_err;
		fprintf(stderr, "Failed to decode wireless key: %d\r\n", err);
		return 1;
	}

	main_loop_lock();
	unsigned int decoded_len = decoded_len_or_err;
	esp_err_t err = wireless_set_encryption_key(key, decoded_len);
	main_loop_unlock();
	if (err) {
		fprintf(stderr, "Failed to set wireless key: %d\r\n", err);
		return 1;
	}

	return 0;
}

static struct {
	struct arg_str *address;
	struct arg_int *channel;
	struct arg_int *offset;
	struct arg_end *end;
} color_channel_zero_offset_args;

static int color_channel_zero_offset(int argc, char **argv) {
	color_channel_zero_offset_args.address->sval[0] = "";
	color_channel_zero_offset_args.channel->ival[0] = -1;
	color_channel_zero_offset_args.offset->ival[0] = -1;

	int errors = arg_parse(argc, argv, (void **)&color_channel_zero_offset_args);
	if (errors) {
		arg_print_errors(stderr, color_channel_zero_offset_args.end, argv[0]);
		return 1;
	}

	int channel = color_channel_zero_offset_args.channel->ival[0];
	if (channel < 0) {
		fprintf(stderr, "Channel must be >= 0\r\n");
		return 1;
	}
	int offset = color_channel_zero_offset_args.offset->ival[0];
	if (offset < 0) {
		fprintf(stderr, "Offset must be >= 0\r\n");
		return 1;
	}

	if (color_channel_zero_offset_args.address->sval[0] && strlen(color_channel_zero_offset_args.address->sval[0])) {
		uint8_t address[ESP_NOW_ETH_ALEN];
		int err = parse_mac_address(color_channel_zero_offset_args.address->sval[0], address);
		if (err) {
			fprintf(stderr, "'%s' is not a valid node address\r\n", color_channel_zero_offset_args.address->sval[0]);
			return 1;
		}

		color_channel_offset_tx(channel, offset, address);
	} else {
		esp_err_t err = platform_set_color_channel_offset(platform, channel, offset);
		if (err) {
			fprintf(stderr, "'Failed to set offset on channel %d \r\n", channel);
			return 1;
		}
	}
	return 0;
}

static struct {
	struct arg_str *address;
	struct arg_int *brightness;
	struct arg_end *end;
} set_white_brightness_args;

static int set_white_brightness(int argc, char **argv) {
	set_white_brightness_args.address->sval[0] = "";
	set_white_brightness_args.brightness->ival[0] = -1;

	int errors = arg_parse(argc, argv, (void **)&set_white_brightness_args);
	if (errors) {
		arg_print_errors(stderr, set_white_brightness_args.end, argv[0]);
		return 1;
	}

	int brightness = set_white_brightness_args.brightness->ival[0];
	if (brightness < 0) {
		fprintf(stderr, "Brightness must be >= 0\r\n");
		return 1;
	}

	if (set_white_brightness_args.address->sval[0] && strlen(set_white_brightness_args.address->sval[0])) {
		uint8_t address[ESP_NOW_ETH_ALEN];
		int err = parse_mac_address(set_white_brightness_args.address->sval[0], address);
		if (err) {
			fprintf(stderr, "'%s' is not a valid node address\r\n", set_white_brightness_args.address->sval[0]);
			return 1;
		}

		platform_brightness_white_tx(platform, brightness, address);
	} else {
		platform_set_brightness_white(platform, brightness);
	}
	return 0;
}

static struct {
	struct arg_int *palette_index;
	struct arg_end *end;
} set_color_palette_args;

static int set_color_palette(int argc, char **argv) {
	set_color_palette_args.palette_index->ival[0] = -1;

	int errors = arg_parse(argc, argv, (void **)&set_color_palette_args);
	if (errors) {
		arg_print_errors(stderr, set_color_palette_args.end, argv[0]);
		return 1;
	}

	int palette_idx = set_color_palette_args.palette_index->ival[0];
	if (palette_idx < 0) {
		fprintf(stderr, "Palette index must be >= 0\r\n");
		return 1;
	}

	rainbow_fade_set_color_palette_index((unsigned int)palette_idx);
	return 0;
}

static struct {
	struct arg_int *brightness;
	struct arg_end *end;
} set_brightness_args;

static int set_brightness(int argc, char **argv) {
	set_brightness_args.brightness->ival[0] = -1;

	int errors = arg_parse(argc, argv, (void **)&set_brightness_args);
	if (errors) {
		arg_print_errors(stderr, set_brightness_args.end, argv[0]);
		return 1;
	}

	int brightness = set_brightness_args.brightness->ival[0];
	if (brightness < 0 || brightness > 255) {
		fprintf(stderr, "Brightness most be [0 - 255]\r\n");
		return 1;
	}

	brightness_set_brightness((unsigned int)brightness);
	return 0;
}

static struct {
	struct arg_str *address;
	struct arg_end *end;
} settings_erase_all_args;

static int settings_erase_all_handler(int argc, char **argv) {
	settings_erase_all_args.address->sval[0] = "";

	int errors = arg_parse(argc, argv, (void **)&settings_erase_all_args);
	if (errors) {
		arg_print_errors(stderr, settings_erase_all_args.end, argv[0]);
		return 1;
	}

	if (settings_erase_all_args.address->sval[0] && strlen(settings_erase_all_args.address->sval[0])) {
		uint8_t address[ESP_NOW_ETH_ALEN];
		int err = parse_mac_address(settings_erase_all_args.address->sval[0], address);
		if (err) {
			fprintf(stderr, "'%s' is not a valid node address\r\n", settings_erase_all_args.address->sval[0]);
			return 1;
		}

		settings_erase_all_tx(address);
	} else {
		settings_erase_all();
	}
	return 0;
}

#define ADD_COMMAND(name_, help_, func_) \
	ADD_COMMAND_ARGS(name_, help_, func_, NULL)

#define ADD_COMMAND_ARGS(name_, help_, func_, arg_) do {\
	const esp_console_cmd_t cmd = { 		\
		.command = (name_),			\
		.help = (help_),			\
		.func = &(func_),			\
		.hint = NULL,				\
		.argtable = (arg_)			\
	};						\
	esp_err_t err =					\
		esp_console_cmd_register(&cmd);		\
	if (err) {					\
		ESP_LOGE(TAG, "Failed to register %s",	\
			 (name_));			\
		return err;				\
	}						\
} while (0)

static void delay_model_args_init(rssi_delay_model_args_t *args) {
	args->threshold = arg_int1(NULL, NULL, "min rssi", "RSSI to start delaying at");
	args->limit = arg_int1(NULL, NULL, "max rssi", "RSSI to limit delay calculation to");
	args->delay = arg_int1(NULL, NULL, "us", "Delay in us per RSSI step");
	args->delay_limit = arg_int1(NULL, NULL, "us", "Maximum delay in us (set to 0 to disable)");
}

static void rgb16_args_init(rgb16_args_t *args) {
	args->r = arg_int1(NULL, NULL, "r", "Red color portion, 0 - 65535");
	args->g = arg_int1(NULL, NULL, "g", "Green color portion, 0 - 65535");
	args->b = arg_int1(NULL, NULL, "b", "Blue color portion, 0 - 65535");
}

static void hsv_args_init(hsv_args_t *args) {
	args->h = arg_int1(NULL, NULL, "h", "Hue, 0 - 49151");
	args->s = arg_int1(NULL, NULL, "s", "Saturation, 0 - 65535");
	args->v = arg_int1(NULL, NULL, "v", "Brightness, 0 - 65535");
}

esp_err_t shell_init(bonk_t *bonk_, platform_t *platform_) {
	the_bonk = bonk_;
	platform = platform_;

	esp_console_repl_t *repl = NULL;
	esp_console_repl_config_t repl_config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
	repl_config.prompt = "blinkekatze >";
	repl_config.max_cmdline_length = 255;
	esp_console_register_help_command();

	ADD_COMMAND("list_neighbours",
		    "List wireless neighbours",
		    list_neighbours);

	ADD_COMMAND("serve_ota",
		    "Serve own firmware via OTA update to neighbours",
		    serve_ota);

	ADD_COMMAND("stop_serving_ota",
		    "Stop serving own firmware via OTA",
		    stop_serving_ota);

	do_bonk_args.magnitude = arg_int0(NULL, NULL, "magnitude", "Magnitude of bonk");
	do_bonk_args.end = arg_end(1);

	ADD_COMMAND_ARGS("do_bonk",
			 "Software-controlled bonk",
			 do_bonk,
			 &do_bonk_args);

	node_info_args.address = arg_str0(NULL, NULL, "address", "Address of target node. Local node if omitted");
	node_info_args.end = arg_end(1);

	ADD_COMMAND_ARGS("node_info",
    			 "Show information about local node",
    			 node_info,
			 &node_info_args);

	ADD_COMMAND("ota_status",
		    "Show OTA update status",
		    ota_status);

	ADD_COMMAND("ota_ignore_version",
		    "Force OTA update even if version already installed",
		    ota_ignore_version);

	reboot_args.address = arg_str0(NULL, NULL, "address", "Address of target node. Local node if omitted");
	reboot_args.end = arg_end(1);
	ADD_COMMAND_ARGS("reboot",
			 "Reboot a node",
			 reboot,
			 &reboot_args);

	uid_args.address = arg_str1(NULL, NULL, "address", "Address of target node");
	uid_args.enable = arg_str1(NULL, NULL, "on|off", "Switch uid light on or off");
	uid_args.end = arg_end(2);

	ADD_COMMAND_ARGS("uid",
			 "Identify device",
			 uid,
			 &uid_args);

	rainbow_fade_args.enable = arg_str1(NULL, NULL, "on|off", "Disable/enable rainbow fade");
	rainbow_fade_args.end = arg_end(1);

	ADD_COMMAND_ARGS("rainbow_fade",
			 "Enable or disable rainbow fade",
			 rainbow_fade,
			 &rainbow_fade_args);

	rainbow_fade_rssi_delay_args.enable = arg_str1(NULL, NULL, "on|off", "Disable/enable rainbow fade phase shift based on RSSI");
	rainbow_fade_rssi_delay_args.end = arg_end(1);

	ADD_COMMAND_ARGS("rainbow_fade_rssi_delay",
			 "Enable or disable rainbow fade phase shift based on RSSI",
			 rainbow_fade_rssi_delay,
			 &rainbow_fade_rssi_delay_args);

	delay_model_args_init(&rainbow_fade_rssi_delay_model_args.delay_model_args);
	rainbow_fade_rssi_delay_model_args.end = arg_end(4);

	ADD_COMMAND_ARGS("rainbow_fade_rssi_delay_model",
			 "Configure model used to calculate rainbow fade phase shift",
			 rainbow_fade_rssi_delay_model,
			 &rainbow_fade_rssi_delay_model_args);

	rainbow_fade_cycle_time_args.cycle_time_ms = arg_int1(NULL, NULL, "cycle time ms", "Rainbow fade cycle time in milliseconds");
	rainbow_fade_cycle_time_args.end = arg_end(1);

	ADD_COMMAND_ARGS("rainbow_fade_cycle_time",
			 "Set rainbow fade cycle time",
			 rainbow_fade_cycle_time,
			 &rainbow_fade_cycle_time_args);

	color_override_args.enable = arg_str1(NULL, NULL, "on|off", "Disable/enable local color override");
	color_override_args.end = arg_end(1);

	ADD_COMMAND_ARGS("color_override",
			 "Enable or disable local color override",
			 color_override,
			 &color_override_args);

	rgb16_args_init(&color_override_color_args.rgb);
	color_override_color_args.end = arg_end(3);

	ADD_COMMAND_ARGS("color_override_color",
			 "Set local color override color",
			 color_override_color,
			 &color_override_color_args);

	rgb16_args_init(&color_override_remote_color_args.rgb);
	color_override_remote_color_args.address = arg_str0("a", "address", "address", "Target a specific node");
	color_override_remote_color_args.duration = arg_int1(NULL, NULL, "duration ms", "Duration of the override in ms");
	color_override_remote_color_args.end = arg_end(4);

	ADD_COMMAND_ARGS("color_override_remote_color",
			 "Set temporary global remote color override",
			 color_override_remote_color,
			 &color_override_remote_color_args);

	bonk_args.enable = arg_str1(NULL, NULL, "on|off", "Disable/enable bonk");
	bonk_args.end = arg_end(1);

	ADD_COMMAND_ARGS("bonk",
			 "Enable or disable bonk",
			 bonk,
			 &bonk_args);

	bonk_duration_args.bonk_duration_ms = arg_int1(NULL, NULL, "bonk duration ms", "Bonk duration in milliseconds");
	bonk_duration_args.end = arg_end(1);

	ADD_COMMAND_ARGS("bonk_duration",
			 "Set rainbow fade cycle time",
			 bonk_duration,
			 &bonk_duration_args);

	bonk_rssi_delay_args.enable = arg_str1(NULL, NULL, "on|off", "Disable/enable bonk delay based on RSSI");
	bonk_rssi_delay_args.end = arg_end(1);

	ADD_COMMAND_ARGS("bonk_rssi_delay",
			 "Enable or disable bonk delay based on RSSI",
			 bonk_rssi_delay,
			 &bonk_rssi_delay_args);

	delay_model_args_init(&bonk_rssi_delay_model_args.delay_model_args);
	bonk_rssi_delay_model_args.end = arg_end(4);

	ADD_COMMAND_ARGS("bonk_rssi_delay_model",
			 "Configure model used to calculate bonk delay",
			 bonk_rssi_delay_model,
			 &bonk_rssi_delay_model_args);

	bonk_decay_args.enable = arg_str1(NULL, NULL, "on|off", "Disable/enable bonk brightness decay");
	bonk_decay_args.end = arg_end(1);

	ADD_COMMAND_ARGS("bonk_decay",
			 "Enable or disable bonk brightness decay",
			 bonk_decay,
			 &bonk_decay_args);

	ignore_power_switch_args.enable = arg_str1(NULL, NULL, "on|off", "Enable/disable ignoring the physical power switch");
	ignore_power_switch_args.end = arg_end(1);

	ADD_COMMAND_ARGS("ignore_power_switch",
			 "Enable or disable physical power switch",
			 ignore_power_switch,
			 &ignore_power_switch_args);

	hsv_args_init(&default_color_args.hsv);
	default_color_args.end = arg_end(3);

	ADD_COMMAND_ARGS("default_color",
			 "Set default color",
			 default_color,
			 &default_color_args);

	soc_display_args.enable = arg_str1(NULL, NULL, "on|off", "Disable/enable SOC display");
	soc_display_args.end = arg_end(1);

	ADD_COMMAND_ARGS("soc_display",
			 "Enable or disable SOC display",
			 soc_display,
			 &soc_display_args);

	wireless_encryption_args.enable = arg_str1(NULL, NULL, "on|off", "Disable/enable wireless encryption");
	wireless_encryption_args.end = arg_end(1);

	ADD_COMMAND_ARGS("wireless_encryption",
			 "Enable or disable wireless encryption",
			 wireless_encryption,
			 &wireless_encryption_args);

	usb_enable_override_args.enable = arg_str1(NULL, NULL, "on|off", "Disable/enable USB enable override");
	usb_enable_override_args.end = arg_end(1);

	ADD_COMMAND_ARGS("usb_enable_override",
			 "Enable or disable local USB port enable override",
			 usb_enable_override,
			 &usb_enable_override_args);

	usb_disable_args.disable = arg_str1(NULL, NULL, "on|off", "Disable/enable USB ports");
	usb_disable_args.end = arg_end(1);

	ADD_COMMAND_ARGS("usb_disable",
			 "Enable or disable local USB port enable override",
			 usb_disable,
			 &usb_disable_args);

	wireless_replay_protection_args.enable = arg_str1(NULL, NULL, "on|off", "Disable/enable wireless replay protection");
	wireless_replay_protection_args.end = arg_end(1);

	ADD_COMMAND_ARGS("wireless_replay_protection",
			 "Enable or disable wireless replay protection",
			 wireless_replay_protection,
			 &wireless_replay_protection_args);

	battery_storage_mode_args.soc = arg_int0("s", "soc", "soc", "Target SoC");
	battery_storage_mode_args.enable = arg_str1(NULL, NULL, "on|off", "Disable/enable battery storage mode");
	battery_storage_mode_args.end = arg_end(1);

	ADD_COMMAND_ARGS("battery_storage_mode",
			 "Enable or disable battery storage mode",
			 battery_storage_mode,
			 &battery_storage_mode_args);

	battery_storage_mode_args.soc = arg_int0("s", "soc", "soc", "Target SoC");
	battery_storage_mode_args.enable = arg_str1(NULL, NULL, "on|off", "Disable/enable battery storage mode");
	battery_storage_mode_args.end = arg_end(1);

	ADD_COMMAND_ARGS("battery_storage_mode",
			 "Enable or disable battery storage mode",
			 battery_storage_mode,
			 &battery_storage_mode_args);

	wireless_key_args.key = arg_str1(NULL, NULL, "key", "Hex encoded "XSTRINGIFY(WIRELES_KEY_SIZE)" byte key");
	wireless_key_args.end = arg_end(1);

	ADD_COMMAND_ARGS("wireless_encryption_key",
			 "Set wireless encryption key",
			 wireless_encryption_key,
			 &wireless_key_args);

	color_channel_zero_offset_args.address = arg_str0("a", "address", "address", "Target a remote node");
	color_channel_zero_offset_args.channel = arg_int1(NULL, NULL, "channel", "Color channel to configure");
	color_channel_zero_offset_args.offset = arg_int1(NULL, NULL, "offset", "Offset to set");
	color_channel_zero_offset_args.end = arg_end(2);

	ADD_COMMAND_ARGS("color_zero_offset",
			 "Set zero offset on color channel (11 bit)",
			 color_channel_zero_offset,
			 &color_channel_zero_offset_args);

	set_white_brightness_args.address = arg_str0("a", "address", "address", "Target a remote node");
	set_white_brightness_args.brightness = arg_int1(NULL, NULL, "brightness", "Brightness to set");
	set_white_brightness_args.end = arg_end(1);

	ADD_COMMAND_ARGS("set_white_brightness",
			 "Set brightness of white channel",
			 set_white_brightness,
			 &set_white_brightness_args);

	set_color_palette_args.palette_index = arg_int1(NULL, NULL, "palette index", "Index of color palette to use");
	set_color_palette_args.end = arg_end(1);

	ADD_COMMAND_ARGS("set_color_palette",
			 "Set colot palette to use",
			 set_color_palette,
			 &set_color_palette_args);

	set_brightness_args.brightness = arg_int1(NULL, NULL, "brightness", "Global brightnes (0 - 255)");
	set_brightness_args.end = arg_end(1);

	ADD_COMMAND_ARGS("set_brightness",
			 "Set global brightness (0 - 255)",
			 set_brightness,
			 &set_brightness_args);

	settings_erase_all_args.address = arg_str0(NULL, NULL, "address", "Address of target node. Local node if omitted");
	settings_erase_all_args.end = arg_end(1);

	ADD_COMMAND_ARGS("settings_erase_all",
			 "Erase all persistently stored settings",
			 settings_erase_all_handler,
			 &settings_erase_all_args);

	esp_console_dev_usb_serial_jtag_config_t hw_config = ESP_CONSOLE_DEV_USB_SERIAL_JTAG_CONFIG_DEFAULT();
	esp_err_t err = esp_console_new_repl_usb_serial_jtag(&hw_config, &repl_config, &repl);
	if (err) {
		return err;
	}

	return esp_console_start_repl(repl);
}
