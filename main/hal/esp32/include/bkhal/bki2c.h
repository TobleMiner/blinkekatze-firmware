#pragma once

#include <stdint.h>

#include "bkhal/bkgpio.h"

#include <driver/i2c.h>

typedef struct bki2c_bus {
	i2c_port_t i2c_port;
	bkgpio_t gpio_sda;
	bkgpio_t gpio_scl;
	uint32_t speed_hz;
	uint8_t cmd_buf[I2C_LINK_RECOMMENDED_SIZE(3)];
} bki2c_bus_t;

void bki2c_configure(bki2c_bus_t *bus, i2c_port_t i2c_port, bkgpio_t gpio_sda, bkgpio_t gpio_scl, uint32_t speed_hz);
int bki2c_init(bki2c_bus_t *bus);
int bki2c_deinit(bki2c_bus_t *bus);
int bki2c_write_then_read(bki2c_bus_t *bus, uint8_t address,
			  const uint8_t *data_write, unsigned int write_len,
			  uint8_t *data_read, unsigned int read_len);
