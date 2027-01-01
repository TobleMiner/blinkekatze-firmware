#include "settings.h"

#include <stdlib.h>
#include <string.h>

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include <esp_log.h>
#include <esp_mac.h>
#include <nvs_flash.h>

#include "nvs.h"

#define SETTINGS_PACKET_XMIT_TIMES 5

typedef enum settings_packet_subtype {
	SETTINGS_ERASE_ALL,
} settings_packet_subtype_t;

typedef struct settings_packet {
	uint8_t packet_type;
	uint8_t node_address[ESP_NOW_ETH_ALEN];
	uint8_t packet_subtype;
} __attribute__((packed)) settings_packet_t;

static const char *TAG = "settings";

static nvs_handle_t nvs;

void settings_init() {
	nvs_init();
	ESP_ERROR_CHECK(nvs_open("settings", NVS_READWRITE, &nvs));
}

static const char *ellipsize_key(const char *key) {
	if (strlen(key) >= NVS_KEY_NAME_MAX_SIZE) {
		key += strlen(key) - NVS_KEY_NAME_MAX_SIZE + 1;
		ESP_LOGW(TAG, "Ellipsized NVS key to \"%s\"", key);
	}

	return key;
}

static char *nvs_get_string(const char *key) {
	char *str;
	size_t len;
	esp_err_t err;

	key = ellipsize_key(key);

	err = nvs_get_str(nvs, key, NULL, &len);
	if (err) {
		if (err != ESP_ERR_NVS_NOT_FOUND) {
			ESP_LOGE(TAG, "Failed to load string size '%s' from NVS: %d", key, err);
		}
		return NULL;
	}

	str = calloc(1, len);
	if (!str) {
		return NULL;
	}
	err = nvs_get_str(nvs, key, str, &len);
	if (err) {
		if (err != ESP_ERR_NVS_NOT_FOUND) {
			ESP_LOGE(TAG, "Failed to load string '%s' from NVS: %d", key, err);
		}
		free(str);
		return NULL;
	}

	return str;
}

static void nvs_set_string(const char *key, const char *value) {
	key = ellipsize_key(key);

	if (value) {
		esp_err_t err = nvs_set_str(nvs, key, value);
		if (err) {
			ESP_LOGE(TAG, "Failed to store string '%s' to NVS: %d", key, err);
		} else {
			nvs_commit(nvs);
		}
	} else {
		nvs_erase_key(nvs, key);
		nvs_commit(nvs);
	}
}

static bool nvs_get_bool(const char *key, bool default_value) {
	esp_err_t err;
	uint8_t val;

	key = ellipsize_key(key);
	err = nvs_get_u8(nvs, key, &val);
	if (err) {
		if (err != ESP_ERR_NVS_NOT_FOUND) {
			ESP_LOGE(TAG, "Failed to load bool '%s' from NVS: %d", key, err);
		}
		return default_value;
	}

	return !!val;
}

static void nvs_set_bool(const char *key, bool value) {
	esp_err_t err;

	key = ellipsize_key(key);
	err = nvs_set_u8(nvs, key, value ? 1 : 0);
	if (err) {
		ESP_LOGE(TAG, "Failed to store bool '%s' to NVS: %d", key, err);
	} else {
		nvs_commit(nvs);
	}
}

static unsigned int nvs_get_uint(const char *key, unsigned int default_value) {
	esp_err_t err;
	uint16_t val;

	key = ellipsize_key(key);
	err = nvs_get_u16(nvs, key, &val);
	if (err) {
		if (err != ESP_ERR_NVS_NOT_FOUND) {
			ESP_LOGE(TAG, "Failed to load uint '%s' from NVS: %d", key, err);
		}
		return default_value;
	}

	return val;
}

static void nvs_set_uint(const char *key, unsigned int value) {
	esp_err_t err;

	key = ellipsize_key(key);
	err = nvs_set_u16(nvs, key, (uint16_t)value);
	if (err) {
		ESP_LOGE(TAG, "Failed to store uint '%s' to NVS: %d", key, err);
	} else {
		nvs_commit(nvs);
	}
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

void settings_erase_all() {
	nvs_erase_all(nvs);
	nvs_commit(nvs);
}

void settings_erase_all_tx(const uint8_t *address) {
	settings_packet_t settings_packet = {
		.packet_type = WIRELESS_PACKET_TYPE_SETTINGS,
		.packet_subtype = SETTINGS_ERASE_ALL
	};
	memcpy(settings_packet.node_address, address, sizeof(settings_packet.node_address));

	for (uint8_t i = 0; i < SETTINGS_PACKET_XMIT_TIMES; i++) {
		wireless_broadcast((const uint8_t *)&settings_packet, sizeof(settings_packet));
	}

	const uint8_t *mac_address = wireless_get_mac_address();
	const uint8_t *bcast_address = wireless_get_broadcast_address();
	if (memcmp(mac_address, settings_packet.node_address, sizeof(settings_packet.node_address)) &&
	    memcmp(bcast_address, settings_packet.node_address, sizeof(settings_packet.node_address))) {
		settings_erase_all();
	}
}

esp_err_t settings_rx(const wireless_packet_t *packet) {
	settings_packet_t settings_packet;
	if (packet->len < sizeof(settings_packet)) {
		ESP_LOGD(TAG, "Settings packet received. Expected %u byte but got only %u bytes",
			 sizeof(settings_packet), (unsigned int)packet->len);
		return ESP_ERR_INVALID_ARG;
	}
	memcpy(&settings_packet, packet->data, sizeof(settings_packet));

	ESP_LOGV(TAG, "Got %u settings for "MACSTR,
		 settings_packet.packet_subtype,
		 MAC2STR(settings_packet.node_address));
	const uint8_t *mac_address = wireless_get_mac_address();
	const uint8_t *bcast_address = wireless_get_broadcast_address();
	if (memcmp(mac_address, settings_packet.node_address, sizeof(settings_packet.node_address)) &&
	    memcmp(bcast_address, settings_packet.node_address, sizeof(settings_packet.node_address))) {
		return ESP_OK;
	}

	switch ((settings_packet_subtype_t)settings_packet.packet_subtype) {
	case SETTINGS_ERASE_ALL:
		settings_erase_all();
		break;
	default:
		ESP_LOGI(TAG, "Received unknown settings packet subtype %u", settings_packet.packet_subtype);
		return ESP_ERR_INVALID_ARG;
	}

	return ESP_OK;
}
