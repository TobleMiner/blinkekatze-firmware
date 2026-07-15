#include "bkhal/bkfwinfo.h"

#include <esp_app_desc.h>

const char *bkfwinfo_get_version() {
	const esp_app_desc_t *app_desc = esp_app_get_description();
	return app_desc->version;
}

const uint8_t *bkfwinfo_get_sha256_hash() {
	const esp_app_desc_t *app_desc = esp_app_get_description();
	return app_desc->app_elf_sha256;
}
