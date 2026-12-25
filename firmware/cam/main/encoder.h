#ifndef ENCODER_H
#define ENCODER_H

#include "esp_err.h"

esp_err_t open_encoder(int, int *, uint8_t **);
esp_err_t encode_frame(int, uint8_t *, uint32_t, uint8_t *, uint32_t *);

#endif
