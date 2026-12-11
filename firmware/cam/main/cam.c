#include <errno.h>
#include <fcntl.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include "esp_err.h"
#include "esp_log.h"
#include "esp_video_device.h"
#include "esp_video_init.h"

#include "board_pins.h"
#include "linux/videodev2.h"

#define BUFFER_COUNT 2

static const char *TAG = "CAM";

static esp_err_t init_device(void) {
    // camera serial interface config
    // this is the MIPI camera port on the dev board (esp32p4nano)
    // and other RaspberryPi devices
    const esp_video_init_csi_config_t csi = {
        .sccb_config =
            {
                .init_sccb = true,
                .i2c_config =
                    {
                        .port = CAM_I2C_PORT,
                        .scl_pin = CAM_I2C_SCL,
                        .sda_pin = CAM_I2C_SDA,
                    },
                .freq = 100000,
            },
        .reset_pin = CAM_RESET_PIN,
        .pwdn_pin = CAM_PWDN_PIN,
    };

    const esp_video_init_config_t cfg = {.csi = &csi};

    // start the camera
    // will register /dev/video0 for the MIPI camera
    esp_err_t err = esp_video_init(&cfg);
    return err;
}

static esp_err_t open_device(int *fd) {
    *fd = open(ESP_VIDEO_MIPI_CSI_DEVICE_NAME, O_RDONLY);
    if (*fd < 0) {
      ESP_LOGE(TAG, "failed to open device: %s (%d)", strerror(errno), errno);
      return ESP_FAIL;
    }
    return ESP_OK;
}

static esp_err_t set_fmt(int fd) {
    // sensor size comes from menuconfig. the ISP defaults to RGB565,
    // so ask it for the YUV420 layout the h.264 encoder expects
    struct v4l2_format fmt = {
        .type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
    };
    if (ioctl(fd, VIDIOC_G_FMT, &fmt) != 0) {
      ESP_LOGE(TAG, "failed to get format: %s (%d)", strerror(errno), errno);
      return ESP_FAIL;
    }

    // attempt to set the format
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_YUV420;
    if (ioctl(fd, VIDIOC_S_FMT, &fmt) != 0) {
      ESP_LOGE(TAG, "failed to set format: %s (%d)", strerror(errno), errno);
      return ESP_FAIL;
    }

    // if the change didn't take
    if (fmt.fmt.pix.pixelformat != V4L2_PIX_FMT_YUV420) {
      uint32_t pix = fmt.fmt.pix.pixelformat;
      ESP_LOGE(TAG, "driver kept format %c%c%c%c",
               (char)(pix & 0xff), (char)((pix >> 8) & 0xff),
               (char)((pix >> 16) & 0xff), (char)((pix >> 24) & 0xff));
      return ESP_FAIL;
    }

    return ESP_OK;
}

void app_main(void) {
  int fd;

  ESP_ERROR_CHECK(init_device());
  // so next step would be to open /dev/video0
  // and see if we can read frame data from there
  ESP_ERROR_CHECK(open_device(&fd));

  // set the format from raw8 or raw10 to yuv420
  // so h.264 can ingest
  ESP_ERROR_CHECK(set_fmt(fd));

  uint8_t *buffer[BUFFER_COUNT];
  struct v4l2_requestbuffers req;

  // request buffers
  // request empty memory to fill frames with
  memset(&req, 0, sizeof(req));
  req.count = BUFFER_COUNT;
  req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  req.memory = V4L2_MEMORY_MMAP;

  if (ioctl(fd, VIDIOC_REQBUFS, &req) != 0) {
    ESP_LOGE(TAG, "failed to request buffers: %s (%d)", strerror(errno), errno);
    close(fd);
    return;
  }

  // driver may adjust the count; we only have room for BUFFER_COUNT pointers
  if (req.count > BUFFER_COUNT) {
    ESP_LOGE(TAG, "driver gave %lu buffers, expected at most %d",
             (unsigned long)req.count, BUFFER_COUNT);
    close(fd);
    return;
  }

  // query each buffer
  for (int i = 0; i < req.count; i++) {
    struct v4l2_buffer buf;

    memset(&buf, 0, sizeof(buf));

    buf.index = i;
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buf.memory = V4L2_MEMORY_MMAP;
    if (ioctl(fd, VIDIOC_QUERYBUF, &buf) != 0) {
      ESP_LOGE(TAG, "failed to query buffers: %s (%d)", strerror(errno), errno);
      close(fd);
      return;
    }

    // map this buffer's driver memory into our address space
    buffer[i] = (uint8_t *)mmap(NULL, buf.length, PROT_READ | PROT_WRITE,
                                MAP_SHARED, fd, buf.m.offset);
    if (buffer[i] == MAP_FAILED) {
      ESP_LOGE(TAG, "failed to mmap buffer %d: %s (%d)", i, strerror(errno), errno);
      close(fd);
      return;
    }

    // hand the empty buffer to the driver so the camera can fill it
    if (ioctl(fd, VIDIOC_QBUF, &buf) != 0) {
      ESP_LOGE(TAG, "failed to queue buffer %d: %s (%d)", i, strerror(errno), errno);
      close(fd);
      return;
    }
  }

  // start streaming
  // tell the camera to start filling the buffers we queued
  int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (ioctl(fd, VIDIOC_STREAMON, &type) != 0) {
    ESP_LOGE(TAG, "failed to start stream: %s (%d)", strerror(errno), errno);
    close(fd);
    return;
  }

  // capture loop
  // grab a filled buffer, look at it, then give it back to be filled again
  uint32_t frames = 0;
  while (1) {
    struct v4l2_buffer buf;

    memset(&buf, 0, sizeof(buf));

    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buf.memory = V4L2_MEMORY_MMAP;

    // dequeue a frame
    // waits here until the camera has a full frame for us
    if (ioctl(fd, VIDIOC_DQBUF, &buf) != 0) {
      ESP_LOGE(TAG, "failed to dequeue frame: %s (%d)", strerror(errno), errno);
      break;
    }

    if (buf.index >= BUFFER_COUNT) {
      ESP_LOGE(TAG, "unexpected buffer index %lu", (unsigned long)buf.index);
      break;
    }

    // an error frame still has to be requeued below
    if ((buf.flags & V4L2_BUF_FLAG_DONE) && buf.bytesused > 0) {
      frames++;
      // only every 50th so we don't flood the serial monitor
      if (frames % 50 == 0) {
        ESP_LOGI(TAG, "frame %lu: buf %lu, %lu bytes, first byte %u",
                 (unsigned long)frames, (unsigned long)buf.index,
                 (unsigned long)buf.bytesused, buffer[buf.index][0]);
      }
    } else if (buf.flags & V4L2_BUF_FLAG_ERROR) {
      ESP_LOGW(TAG, "frame error on buf %lu, skipping",
               (unsigned long)buf.index);
    }

    // requeue the buffer
    // hand it back to the driver so the camera can reuse it
    if (ioctl(fd, VIDIOC_QBUF, &buf) != 0) {
      ESP_LOGE(TAG, "failed to requeue frame: %s (%d)", strerror(errno), errno);
      break;
    }
  }

  // close() does not stop the sensor or the CSI controller
  if (ioctl(fd, VIDIOC_STREAMOFF, &type) != 0) {
    ESP_LOGE(TAG, "failed to stop stream: %s (%d)", strerror(errno), errno);
  }

  close(fd);
}
