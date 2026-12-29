#ifndef DEVICE_H
#define DEVICE_H

#include "esp_err.h"

esp_err_t init_device(void);
esp_err_t open_device(int *fd);

#endif
