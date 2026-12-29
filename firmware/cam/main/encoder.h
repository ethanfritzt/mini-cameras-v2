#ifndef ENCODER_H
#define ENCODER_H

#include "esp_err.h"

esp_err_t open_encoder(int cam_fd, int *enc_fd, uint8_t **h264, uint32_t *h264_cap);
esp_err_t encode_frame(int enc_fd, uint8_t *yuv, uint32_t yuv_size, uint8_t *h264,
                       uint32_t *h264_size);

#endif
