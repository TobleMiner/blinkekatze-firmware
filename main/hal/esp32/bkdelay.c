#include "bkhal/bkdelay.h"

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <rom/ets_sys.h>

void bkdelay_ms(uint32_t ms) {
	vTaskDelay(pdMS_TO_TICKS(ms));
}

void bkdelay_busy_us(uint32_t us) {
	ets_delay_us(us);
}
