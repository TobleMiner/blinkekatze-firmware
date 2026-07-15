#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef uint32_t bkgpio_t;

typedef enum bkgpio_direction {
	BKGPIO_DIR_IN,
	BKGPIO_DIR_OUT,
	BKGPIO_DIR_IN_OUT_OD,
} bkgpio_direction_e;

void bkgpio_init(void);

void bkgpio_reset_pin(bkgpio_t gpio);
void bkgpio_set_direction(bkgpio_t gpio, bkgpio_direction_e dir);
void bkgpio_set_level(bkgpio_t gpio, bool level);
bool bkgpio_get_level(bkgpio_t gpio);
