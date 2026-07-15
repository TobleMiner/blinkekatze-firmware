#include "bkhal/bkdelay.h"

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

void bkdelay_ms(uint32_t ms) {
	vTaskDelay(pdMS_TO_TICKS(ms));
}
