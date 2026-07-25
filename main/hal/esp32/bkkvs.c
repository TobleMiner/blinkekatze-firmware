#include "bkhal/bkkvs.h"

#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include <esp_log.h>

static const char *TAG = "bkkvs";

int bkkvs_init(bkkvs_t *kvs, const char *ns) {
	return nvs_open(ns, NVS_READWRITE, &kvs->nvs);

}

static const char *ellipsize_key(const char *key) {
	if (strlen(key) >= NVS_KEY_NAME_MAX_SIZE) {
		key += strlen(key) - NVS_KEY_NAME_MAX_SIZE + 1;
		ESP_LOGW(TAG, "Ellipsized NVS key to \"%s\"", key);
	}

	return key;
}

int bkkvs_get_bool(bkkvs_t *kvs, const char *key, bool *out) {
	esp_err_t err;
	uint8_t val;

	key = ellipsize_key(key);
	err = nvs_get_u8(kvs->nvs, key, &val);
	if (err) {
		if (err == ESP_ERR_NVS_NOT_FOUND) {
			err = -ENOENT;
		} else {
			ESP_LOGE(TAG, "Failed to load bool '%s' from NVS: %d", key, err);
		}
		return err;
	}

	*out = !!val;
	return 0;
}

int bkkvs_set_bool(bkkvs_t *kvs, const char *key, bool val) {
	esp_err_t err;

	key = ellipsize_key(key);
	err = nvs_set_u8(kvs->nvs, key, val ? 1 : 0);
	if (err) {
		ESP_LOGE(TAG, "Failed to store bool '%s' to NVS: %d", key, err);
	} else {
		nvs_commit(kvs->nvs);
	}
	return err;
}

int bkkvs_get_u16(bkkvs_t *kvs, const char *key, uint16_t *out) {
	esp_err_t err;
	uint16_t val;

	key = ellipsize_key(key);
	err = nvs_get_u16(kvs->nvs, key, &val);
	if (err) {
		if (err == ESP_ERR_NVS_NOT_FOUND) {
			err = -ENOENT;
		} else {
			ESP_LOGE(TAG, "Failed to load u16 '%s' from NVS: %d", key, err);
		}
		return err;
	}

	*out = val;
	return 0;
}

int bkkvs_set_u16(bkkvs_t *kvs, const char *key, uint16_t val) {
	esp_err_t err;

	key = ellipsize_key(key);
	err = nvs_set_u16(kvs->nvs, key, (uint16_t)val);
	if (err) {
		ESP_LOGE(TAG, "Failed to store uint '%s' to NVS: %d", key, err);
	} else {
		nvs_commit(kvs->nvs);
	}

	return err;
}

int bkkvs_get_str(bkkvs_t *kvs, const char *key, char **out) {
	char *str;
	size_t len;
	esp_err_t err;

	key = ellipsize_key(key);

	err = nvs_get_str(kvs->nvs, key, NULL, &len);
	if (err) {
		if (err == ESP_ERR_NVS_NOT_FOUND) {
			err = -ENOENT;
		} else {
			ESP_LOGE(TAG, "Failed to load string size '%s' from NVS: %d", key, err);
		}
		return err;
	}

	str = calloc(1, len);
	if (!str) {
		return -ENOMEM;
	}
	err = nvs_get_str(kvs->nvs, key, str, &len);
	if (err) {
		if (err == ESP_ERR_NVS_NOT_FOUND) {
			err = -ENOENT;
		} else {
			ESP_LOGE(TAG, "Failed to load string '%s' from NVS: %d", key, err);
		}
		free(str);
		return err;
	}

	*out = str;
	return 0;
}

int bkkvs_set_str(bkkvs_t *kvs, const char *key, const char *str) {
	key = ellipsize_key(key);

	if (str) {
		esp_err_t err = nvs_set_str(kvs->nvs, key, str);
		if (err) {
			ESP_LOGE(TAG, "Failed to store string '%s' to NVS: %d", key, err);
		} else {
			nvs_commit(kvs->nvs);
		}
		return err;
	} else {
		nvs_erase_key(kvs->nvs, key);
		nvs_commit(kvs->nvs);
	}

	return 0;
}
