#include "bkhal/bklock.h"

void bklock_mutex_init(bklock_mutex_t *mutex) {
	mutex->lock = xSemaphoreCreateMutexStatic(&mutex->lock_buffer);
}

void bklock_mutex_acquire(bklock_mutex_t *mutex) {
	xSemaphoreTake(mutex->lock, portMAX_DELAY);
}

void bklock_mutex_release(bklock_mutex_t *mutex) {
	xSemaphoreGive(mutex->lock);
}
