#include "device.h"

#include "board_pins.h"
#include "esp_log.h"
#include "esp_video_device.h"
#include "esp_video_init.h"

#include <errno.h>
#include <fcntl.h>

static const char *TAG = "CSI";

esp_err_t init_device(void) {
  // camera serial interface config
  // this is the MIPI camera port on the dev board (esp32p4nano)
  // and other RaspberryPi devices
  const esp_video_init_csi_config_t csi = {
      .sccb_config =
          {
              .init_sccb = true,
              .i2c_config =
                  {
                      .port    = CAM_I2C_PORT,
                      .scl_pin = CAM_I2C_SCL,
                      .sda_pin = CAM_I2C_SDA,
                  },
              .freq = CAM_I2C_FREQ,
          },
      .reset_pin = CAM_RESET_PIN,
      .pwdn_pin  = CAM_PWDN_PIN,
  };

  const esp_video_init_config_t cfg = {.csi = &csi};

  // start the camera
  // will register /dev/video0 for the MIPI camera
  esp_err_t err = esp_video_init(&cfg);
  return err;
}

esp_err_t open_device(int *fd) {
  *fd = open(ESP_VIDEO_MIPI_CSI_DEVICE_NAME, O_RDONLY);
  if (*fd < 0) {
    ESP_LOGE(TAG, "failed to open device: %s (%d)", strerror(errno), errno);
    return ESP_FAIL;
  }
  return ESP_OK;
}
