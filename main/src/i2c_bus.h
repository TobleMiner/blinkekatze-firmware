#pragma once

#include <stdint.h>

#include "bkhal/bkgpio.h"
#include "bkhal/bki2c.h"
#include "bkhal/bklock.h"

typedef struct i2c_bus {
	bki2c_bus_t hal_bus;
	bkgpio_t gpio_sda;
	bkgpio_t gpio_scl;
	uint32_t speed_hz;
	bklock_mutex_t lock;
} i2c_bus_t;

int i2c_bus_init(i2c_bus_t* bus, bkgpio_t gpio_sda, bkgpio_t gpio_scl, uint32_t speed_hz);
int i2c_bus_deinit(i2c_bus_t* bus);
int i2c_bus_write_then_read(i2c_bus_t *bus, uint8_t address,
				  const uint8_t *data_write, unsigned int write_len,
				  uint8_t *data_read, unsigned int read_len);
int i2c_bus_read_byte(i2c_bus_t *bus, uint8_t address, uint8_t reg, uint8_t *res);
int i2c_bus_write_byte(i2c_bus_t *bus, uint8_t address, uint8_t reg, uint8_t val);

static inline int i2c_bus_write(i2c_bus_t *bus, uint8_t address,
				      const uint8_t *data_write, unsigned int write_len) {
	return i2c_bus_write_then_read(bus, address, data_write, write_len, NULL, 0);
}

/* Soft I2C API */
void i2c_bus_enter_soft_exclusive(i2c_bus_t *bus);
void i2c_bus_leave_soft_exclusive(i2c_bus_t *bus);
int i2c_bus_soft_write_then_read(i2c_bus_t *bus, uint8_t address,
                                       const uint8_t *data_write, unsigned int write_len,
                                       uint8_t *data_read, unsigned int read_len,
				       unsigned int idle_timeout_ms);

static inline int i2c_bus_soft_write(i2c_bus_t *bus, uint8_t address,
					   const uint8_t *data_write, unsigned int write_len,
					   unsigned int idle_timeout_ms) {
	return i2c_bus_soft_write_then_read(bus, address, data_write, write_len, NULL, 0, idle_timeout_ms);
}
