#include "bkhal/bktime.h"

#include <esp_timer.h>

int64_t bktime_get_monotonic_us() {
	return esp_timer_get_time();
}
