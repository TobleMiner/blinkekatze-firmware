#include "settings.h"

#include <errno.h>

#include "bkhal/bkkvs.h"

static bkkvs_t kvs;

void settings_init() {
	bkkvs_init(&kvs, "settings");
}

static bool nvs_get_bool(const char *key, bool default_value) {
	bool val;

	if (bkkvs_get_bool(&kvs, key, &val)) {
		return default_value;
	}

	return val;
}

static void nvs_set_bool(const char *key, bool value) {
	bkkvs_set_bool(&kvs, key, value);
}

static unsigned int nvs_get_uint(const char *key, unsigned int default_value) {
	uint16_t val;

	if (bkkvs_get_u16(&kvs, key, &val)) {
		return default_value;
	}

	return val;
}

static void nvs_set_string(const char *key, const char *value) {
	bkkvs_set_str(&kvs, key, value);
}

static char *nvs_get_string(const char *key) {
	char *val = NULL;

	bkkvs_get_str(&kvs, key, &val);
	return val;
}

static void nvs_set_uint(const char *key, unsigned int value) {
	bkkvs_set_u16(&kvs, key, value);
}

void settings_set_usb_enable(bool enable) {
	nvs_set_bool("usb_en", enable);
}

bool settings_get_usb_enable(void) {
	return nvs_get_bool("usb_en", true);
}

void settings_set_usb_enable_override(bool enable) {
	nvs_set_bool("usb_en_override", enable);
}

bool settings_get_usb_enable_override(void) {
	return nvs_get_bool("usb_en_override", false);
}

void settings_set_color_channel_zero_offset(unsigned int channel, unsigned int offset) {
	char nvs_name[16];
	snprintf(nvs_name, sizeof(nvs_name), "cc_offset_%u", channel);
	nvs_set_uint(nvs_name, offset);
}

unsigned int settings_get_color_channel_zero_offset(unsigned int channel) {
	char nvs_name[16];
	snprintf(nvs_name, sizeof(nvs_name), "cc_offset_%u", channel);
	return nvs_get_uint(nvs_name, 20);
}

void settings_set_platform_name(const char *name) {
	nvs_set_string("platform", name);
}

char *settings_get_platform_name(void) {
	return nvs_get_string("platform");
}
