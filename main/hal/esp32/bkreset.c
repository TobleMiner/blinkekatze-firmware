#include "bkhal/bkreset.h"

#include <esp_system.h>

void bkreset_reboot(void) {
	esp_restart();
}

