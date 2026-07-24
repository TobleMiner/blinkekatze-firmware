#include <esp_err.h>
#include <driver/gpio.h>

#include "nvs.h"
#include "network.h"

void blinkekatze_main(void);

void app_main(void) {
	gpio_reset_pin(0);
	gpio_reset_pin(2);

	nvs_init();
	ESP_ERROR_CHECK(network_init());

	blinkekatze_main();
}
