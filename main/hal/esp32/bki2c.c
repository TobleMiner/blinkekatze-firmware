#include "bkhal/bki2c.h"

#include "errno.h"

void bki2c_configure(bki2c_bus_t *bus, i2c_port_t i2c_port, bkgpio_t gpio_sda, bkgpio_t gpio_scl, uint32_t speed_hz) {
	bus->i2c_port = i2c_port;
	bus->gpio_sda = gpio_sda;
	bus->gpio_scl = gpio_scl;
	bus->speed_hz = speed_hz;
}

int bki2c_init(bki2c_bus_t *bus) {
	i2c_config_t i2c_config = {
		.mode = I2C_MODE_MASTER,
		.sda_io_num = bus->gpio_sda,
		.scl_io_num = bus->gpio_scl,
		.master.clk_speed = bus->speed_hz
	};

	esp_err_t err = i2c_param_config(bus->i2c_port, &i2c_config);
	if (err) {
		return err;
	}
	return i2c_driver_install(bus->i2c_port, I2C_MODE_MASTER, 0, 0, 0);
}

int bki2c_deinit(bki2c_bus_t *bus) {
	return i2c_driver_delete(bus->i2c_port);
}

// TODO: replace with new link-less ESP32 I2C API
int bki2c_write_then_read(bki2c_bus_t *bus, uint8_t address,
			  const uint8_t *data_write, unsigned int write_len,
			  uint8_t *data_read, unsigned int read_len) {
	esp_err_t err;
	i2c_cmd_handle_t cmd = i2c_cmd_link_create_static(bus->cmd_buf, sizeof(bus->cmd_buf));
	if (!cmd) {
		err = -ENOMEM;
		goto fail;
	}
	if ((err = i2c_master_start(cmd))) {
		goto fail_link;
	}
	if ((err = i2c_master_write_byte(cmd, address << 1, 1))) {
		goto fail_link;
	}
	if ((err = i2c_master_write(cmd, data_write, write_len, true))) {
		goto fail_link;
	}
	if (read_len) {
		if ((err = i2c_master_start(cmd))) {
			goto fail_link;
		}
		if ((err = i2c_master_write_byte(cmd, (address << 1) | 1, 1))) {
			goto fail_link;
		}
		if ((err = i2c_master_read(cmd, data_read, read_len, I2C_MASTER_LAST_NACK))) {
			goto fail_link;
		}
	}
	if ((err = i2c_master_stop(cmd))) {
		goto fail_link;
	}
	err = i2c_master_cmd_begin(bus->i2c_port, cmd, pdMS_TO_TICKS(100));
	if (err == ESP_ERR_TIMEOUT) {
		err = -ETIMEDOUT; // Translate bus timeout into well-known error code for upper layer
	}
fail_link:
	i2c_cmd_link_delete_static(cmd);
fail:
	return err;
}
