#pragma once

#include <stdint.h>

#include <esp_timer.h>

typedef void (*bktimer_cb_f)(void *ctx);

typedef struct bktimer {
	esp_timer_handle_t timer;
} bktimer_t;

int bktimer_init(bktimer_t *timer, bktimer_cb_f callback, void *ctx);
void bktimer_start_once(bktimer_t *timer, uint64_t timeout_us);
void bktimer_stop(bktimer_t *timer);
