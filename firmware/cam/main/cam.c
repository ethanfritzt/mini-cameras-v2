#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

#include "esp_err.h"
#include "esp_log.h"

#include "esp_video_init.h"

#include "board_pins.h"
#include "linux/videodev2.h"
#include "sys/ioctl.h"

void app_main(void) {
  int fd;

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
  ESP_ERROR_CHECK(esp_video_init(&cfg));
  ESP_LOGI("CAM", "video init ok");

  // so next step would be to open /dev/video0
  // and see if we can read frame data from there
  fd = open("/dev/video0", O_RDONLY);
  if (fd < 0) {
    ESP_LOGE("CAM", "failed to open device");
    return;
    // return ESP_FAIL;
  }

  // set the format
  // my camera can output yuv420 and that is what the
  // h.264 hardware encoder expects as input
  struct v4l2_format fmt;
  memset(&fmt, 0, sizeof(fmt));
  fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  fmt.fmt.pix.height = 800;
  fmt.fmt.pix.width = 800;
  fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_YUV420;
  if (ioctl(fd, VIDIOC_S_FMT, &fmt) != 0) {
    ESP_LOGE("CAM", "failed to set format");
    return;
    // return ESP_FAIL;
  }

  uint8_t *buffer[2];
  struct v4l2_requestbuffers req;

  // request buffers
  // request empty memory to fill frames with
  memset(&req, 0, sizeof(req));
  req.count = 2;
  req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  req.memory = V4L2_MEMORY_MMAP;

  if (ioctl(fd, VIDIOC_REQBUFS, &req) != 0) {
    ESP_LOGE("CAM", "failed to request buffers");
    return;
    // return ESP_FAIL;
  }

  // driver may adjust the count; we only have room for 2 pointers
  if (req.count > 2) {
    ESP_LOGE("CAM", "driver gave %lu buffers, expected at most 2",
             (unsigned long)req.count);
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
      ESP_LOGE("CAM", "failed to query buffers");
      return;
      // return ESP_FAIL;
    }

    // map this buffer's driver memory into our address space
    buffer[i] = (uint8_t *)mmap(NULL, buf.length, PROT_READ | PROT_WRITE,
                                MAP_SHARED, fd, buf.m.offset);
    if (buffer[i] == MAP_FAILED) {
      ESP_LOGE("CAM", "failed to mmap buffer %d", i);
      close(fd);
      return;
    }

    // hand the empty buffer to the driver so the camera can fill it
    if (ioctl(fd, VIDIOC_QBUF, &buf) != 0) {
      ESP_LOGE("CAM", "failed to queue buffer %d", i);
      close(fd);
      return;
    }
  }

  // start streaming
  // tell the camera to start filling the buffers we queued
  int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (ioctl(fd, VIDIOC_STREAMON, &type) != 0) {
    ESP_LOGE("CAM", "failed to start stream");
    close(fd);
    return;
    // return ESP_FAIL;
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
      ESP_LOGE("CAM", "failed to dequeue frame");
      break;
    }

    // log the frame
    // only every 50th so we don't flood the serial monitor
    frames++;
    if (frames % 50 == 0) {
      ESP_LOGI("CAM", "frame %lu: buf %lu, %lu bytes, first byte %u",
               (unsigned long)frames, (unsigned long)buf.index,
               (unsigned long)buf.bytesused, buffer[buf.index][0]);
    }

    // requeue the buffer
    // hand it back to the driver so the camera can reuse it
    if (ioctl(fd, VIDIOC_QBUF, &buf) != 0) {
      ESP_LOGE("CAM", "failed to requeue frame");
      break;
    }
  }

  // done with the device
  close(fd);
}
