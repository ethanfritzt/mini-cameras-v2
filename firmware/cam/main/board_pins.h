#pragma once

#include "driver/gpio.h"

// NOTE: these may eventually change when we build out the new board
// but these are the values for the dev board (esp32p4nano)

#define CAM_I2C_PORT 0
#define CAM_I2C_SCL GPIO_NUM_8
#define CAM_I2C_SDA GPIO_NUM_7
#define CAM_I2C_FREQ 100000
#define CAM_RESET_PIN GPIO_NUM_NC
#define CAM_PWDN_PIN GPIO_NUM_NC