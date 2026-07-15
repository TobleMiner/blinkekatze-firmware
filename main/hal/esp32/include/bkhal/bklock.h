#pragma once

#include <stdbool.h>
#include <stdint.h>

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

typedef struct bklock_mutex {
	SemaphoreHandle_t lock;
	StaticSemaphore_t lock_buffer;
} bklock_mutex_t;

void bklock_mutex_init(bklock_mutex_t *mutex);
void bklock_mutex_acquire(bklock_mutex_t *mutex);
bool bklock_mutex_acquire_timeout(bklock_mutex_t *mutex, uint32_t timeout_ms);
void bklock_mutex_release(bklock_mutex_t *mutex);


typedef portMUX_TYPE bklock_spin_t;

#define BKLOCK_SPIN_INIT_UNLOCKED(_lock) (_lock = (portMUX_TYPE)portMUX_INITIALIZER_UNLOCKED)
#define bklock_spin_lock taskENTER_CRITICAL
#define bklock_spin_unlock taskEXIT_CRITICAL
