#include "bkhal/bkgpio.h"

#include <stdbool.h>

#include <driver/gpio.h>

static bool gpio_initialized = false;

void bkgpio_init() {
	if (!gpio_initialized) {
		gpio_install_isr_service(0);
		gpio_initialized = true;
	}
}

void bkgpio_reset_pin(bkgpio_t gpio) {
	ESP_ERROR_CHECK(gpio_reset_pin(gpio));
}

void bkgpio_set_direction(bkgpio_t gpio, bkgpio_direction_e dir) {
	switch (dir) {
	case BKGPIO_DIR_IN:
		ESP_ERROR_CHECK(gpio_set_direction(gpio, GPIO_MODE_INPUT));
		break;
	case BKGPIO_DIR_OUT:
		ESP_ERROR_CHECK(gpio_set_direction(gpio, GPIO_MODE_OUTPUT));
		break;
	case BKGPIO_DIR_IN_OUT_OD:
		ESP_ERROR_CHECK(gpio_set_direction(gpio, GPIO_MODE_INPUT_OUTPUT_OD));
		break;
	}
}

void bkgpio_set_level(bkgpio_t gpio, bool level) {
	ESP_ERROR_CHECK(gpio_set_level(gpio, level));
}

bool bkgpio_get_level(bkgpio_t gpio) {
	return !!gpio_get_level(gpio);
}
