#pragma once

#include <stdint.h>

// Return currently running firmware version descripiton as a string
const char *bkfwinfo_get_version(void);

// Return sha256 hash of currently running firmware image as binary data
const uint8_t *bkfwinfo_get_sha256_hash(void);
