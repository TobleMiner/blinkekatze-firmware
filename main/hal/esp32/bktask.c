#include "bkhal/bktask.h"

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

void bktask_yield(void) {
	vTaskDelay(1);
}
