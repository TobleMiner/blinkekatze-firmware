#pragma once

#include <stdbool.h>
#include <stdint.h>

#include <nvs_flash.h>

typedef struct bkkvs {
	nvs_handle_t nvs;
} bkkvs_t;

int bkkvs_init(bkkvs_t *kvs, const char *ns);

int bkkvs_get_bool(bkkvs_t *kvs, const char *key, bool *out);
int bkkvs_set_bool(bkkvs_t *kvs, const char *key, bool val);

int bkkvs_get_u16(bkkvs_t *kvs, const char *key, uint16_t *out);
int bkkvs_set_u16(bkkvs_t *kvs, const char *key, uint16_t val);

int bkkvs_get_str(bkkvs_t *kvs, const char *key, char **out);
int bkkvs_set_str(bkkvs_t *kvs, const char *key, const char *str);
