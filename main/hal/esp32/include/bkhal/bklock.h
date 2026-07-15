#pragma once

#include <stdbool.h>
#include <stdint.h>

#include <freertos/FreeRTOS.h>

typedef struct bklock_mutex {
	SemaphoreHandle_t lock;
	StaticSemaphore_t lock_buffer;
} bklock_mutex_t;

void bklock_mutex_init(bklock_mutex_t *mutex);
void bklock_mutex_acquire(bklock_mutex_t *mutex);
void bklock_mutex_release(bklock_mutex_t *mutex);
