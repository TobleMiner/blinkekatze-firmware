#include "bkhal/bktimer.h"

#include <stdbool.h>

int bktimer_init(bktimer_t *timer, bktimer_cb_f callback, void *ctx) {
	esp_timer_create_args_t timer_args = {
		.callback = callback,
		.arg = ctx,
		.dispatch_method = ESP_TIMER_TASK,
		.skip_unhandled_events = true
	};
	return esp_timer_create(&timer_args, &timer->timer);
}

void bktimer_start_once(bktimer_t *timer, uint64_t timeout_us) {
	esp_timer_start_once(timer->timer, timeout_us);
}

void bktimer_stop(bktimer_t *timer) {
	esp_timer_stop(timer->timer);
}
