#include "cc.h"
#include "device.h"
#include "encoder.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_video_ioctl.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "linux/videodev2.h"
#include "lwip/sockets.h"
#include "rtp.h"
#include "wifi_sta.h"

#include <fcntl.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/time.h>
#include <unistd.h>

#define BUFFER_COUNT 2

static const char *TAG = "CAM";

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
    ESP_LOGE(TAG, "driver kept format %c%c%c%c", (char)(pix & 0xff), (char)((pix >> 8) & 0xff),
             (char)((pix >> 16) & 0xff), (char)((pix >> 24) & 0xff));
    return ESP_FAIL;
  }

  return ESP_OK;
}

static esp_err_t setup_capture_buffers(int fd, uint8_t *buffer[BUFFER_COUNT]) {
  // don't sit forever if the sensor stops handing us frames
  struct timeval dq_timeout;
  memset(&dq_timeout, 0, sizeof(dq_timeout));
  dq_timeout.tv_sec = 2;
  if (ioctl(fd, VIDIOC_S_DQBUF_TIMEOUT, &dq_timeout) != 0) {
    ESP_LOGE(TAG, "failed to set dequeue timeout: %s (%d)", strerror(errno), errno);
    return ESP_FAIL;
  }

  struct v4l2_requestbuffers req;

  // request buffers
  // request empty memory to fill frames with
  memset(&req, 0, sizeof(req));
  req.count  = BUFFER_COUNT;
  req.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  req.memory = V4L2_MEMORY_MMAP;

  if (ioctl(fd, VIDIOC_REQBUFS, &req) != 0) {
    ESP_LOGE(TAG, "failed to request buffers: %s (%d)", strerror(errno), errno);
    return ESP_FAIL;
  }

  // driver may adjust the count; we only have room for BUFFER_COUNT pointers
  if (req.count > BUFFER_COUNT) {
    ESP_LOGE(TAG, "driver gave %lu buffers, expected at most %d", (unsigned long)req.count,
             BUFFER_COUNT);
    return ESP_FAIL;
  }

  // query each buffer
  for (int i = 0; i < req.count; i++) {
    struct v4l2_buffer buf;

    memset(&buf, 0, sizeof(buf));

    buf.index  = i;
    buf.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buf.memory = V4L2_MEMORY_MMAP;
    if (ioctl(fd, VIDIOC_QUERYBUF, &buf) != 0) {
      ESP_LOGE(TAG, "failed to query buffers: %s (%d)", strerror(errno), errno);
      return ESP_FAIL;
    }

    // map this buffer's driver memory into our address space
    buffer[i] =
        (uint8_t *)mmap(NULL, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, buf.m.offset);
    if (buffer[i] == MAP_FAILED) {
      ESP_LOGE(TAG, "failed to mmap buffer %d: %s (%d)", i, strerror(errno), errno);
      return ESP_FAIL;
    }

    // hand the empty buffer to the driver so the camera can fill it
    if (ioctl(fd, VIDIOC_QBUF, &buf) != 0) {
      ESP_LOGE(TAG, "failed to queue buffer %d: %s (%d)", i, strerror(errno), errno);
      return ESP_FAIL;
    }
  }

  return ESP_OK;
}

static esp_err_t capture_stream(int fd, uint8_t *buffer[BUFFER_COUNT]) {
  static uint16_t seq;
  static uint32_t timestamp;
  static uint32_t ssrc = 0x12345678;

  // open socket to send video data
  int sockfd = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);

  // connect to server through socket
  // for now we are just sending to my local machine for testing
  struct sockaddr_in s;
  inet_pton(AF_INET, "192.168.1.167", &s.sin_addr);
  s.sin_family = AF_INET;
  s.sin_port   = htons(5002);
  int err      = connect(sockfd, (struct sockaddr *)&s, sizeof(s));

  if (err < 0) {
    ESP_LOGE("SOCK", "failed to connect to sta through socket, with error code %d", err);
  }

  // start streaming
  // tell the camera to start filling the buffers we queued
  int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (ioctl(fd, VIDIOC_STREAMON, &type) != 0) {
    ESP_LOGE(TAG, "failed to start stream: %s (%d)", strerror(errno), errno);
    return ESP_FAIL;
  }

  // now open the h.264 encoder and point it at this same frame size
  int      enc_fd;
  uint8_t *h264 = NULL;
  if (open_encoder(fd, &enc_fd, &h264) != ESP_OK) {
    ioctl(fd, VIDIOC_STREAMOFF, &type);
    return ESP_FAIL;
  }

  // start the side that writes h.264, then the side we feed yuv into
  int enc_cap = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (ioctl(enc_fd, VIDIOC_STREAMON, &enc_cap) != 0) {
    ESP_LOGE(TAG, "failed to start h.264 side: %s (%d)", strerror(errno), errno);
    ioctl(fd, VIDIOC_STREAMOFF, &type);
    close(enc_fd);
    return ESP_FAIL;
  }

  int enc_out = V4L2_BUF_TYPE_VIDEO_OUTPUT;
  if (ioctl(enc_fd, VIDIOC_STREAMON, &enc_out) != 0) {
    ESP_LOGE(TAG, "failed to start encoder input: %s (%d)", strerror(errno), errno);
    ioctl(enc_fd, VIDIOC_STREAMOFF, &enc_cap);
    ioctl(fd, VIDIOC_STREAMOFF, &type);
    close(enc_fd);
    return ESP_FAIL;
  }
  // capture loop
  // grab a filled buffer, encode it, then give it back to be filled again
  uint32_t frames      = 0;
  uint32_t bad_encodes = 0;
  while (1) {
    struct v4l2_buffer buf;

    memset(&buf, 0, sizeof(buf));

    buf.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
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
    int       have_frame = (buf.flags & V4L2_BUF_FLAG_DONE) && buf.bytesused > 0;
    esp_err_t enc_err    = ESP_OK;
    uint32_t  h264_size  = 0;
    if (have_frame) {
      frames++;
      // a bad bitstream comes back and we try the next frame.
      // if the encoder kept this one, stop and reboot below
      enc_err = encode_frame(enc_fd, buffer[buf.index], buf.bytesused, h264, &h264_size);
    } else if (buf.flags & V4L2_BUF_FLAG_ERROR) {
      ESP_LOGW(TAG, "frame error on buf %lu, skipping", (unsigned long)buf.index);
    }

    // hand the sensor its buffer back before the udp burst.
    // holding it across the send stalls the camera and the picture stutters.
    if (ioctl(fd, VIDIOC_QBUF, &buf) != 0) {
      ESP_LOGE(TAG, "failed to requeue frame: %s (%d)", strerror(errno), errno);
      break;
    }

    if (!have_frame) {
      continue;
    }

    if (enc_err == ESP_OK) {
      bad_encodes = 0;

      send_h264(sockfd, h264, h264_size, &seq, &timestamp, &ssrc);

      // first frame, then only every 50th so we don't flood the serial monitor
      if (frames == 1 || frames % 50 == 0) {
        uint8_t b[5];
        memset(b, 0, sizeof(b));
        memcpy(b, h264, h264_size < sizeof(b) ? h264_size : sizeof(b));
        ESP_LOGI(TAG, "frame %lu: yuv %lu bytes -> h264 %lu bytes, %02x %02x %02x %02x %02x",
                 (unsigned long)frames, (unsigned long)buf.bytesused, (unsigned long)h264_size,
                 b[0], b[1], b[2], b[3], b[4]);
      }
    } else if (enc_err == ESP_FAIL) {
      bad_encodes++;
      if (bad_encodes >= 5) {
        ESP_LOGE(TAG, "encoder failed 5 frames in a row");
        break;
      }
    } else {
      break;
    }
  }

  // close() does not stop the sensor or the CSI controller
  if (ioctl(fd, VIDIOC_STREAMOFF, &type) != 0) {
    ESP_LOGE(TAG, "failed to stop stream: %s (%d)", strerror(errno), errno);
  }
  if (ioctl(enc_fd, VIDIOC_STREAMOFF, &enc_out) != 0) {
    ESP_LOGE(TAG, "failed to stop encoder input: %s (%d)", strerror(errno), errno);
  }
  if (ioctl(enc_fd, VIDIOC_STREAMOFF, &enc_cap) != 0) {
    ESP_LOGE(TAG, "failed to stop h.264 side: %s (%d)", strerror(errno), errno);
  }

  close(enc_fd);

  return ESP_OK;
}

void app_main(void) {
  wifi_init_sta();

  int      fd;
  uint8_t *buffer[BUFFER_COUNT];

  ESP_ERROR_CHECK(init_device());
  // so next step would be to open /dev/video0
  // and see if we can read frame data from there
  ESP_ERROR_CHECK(open_device(&fd));

  // set the format from raw8 or raw10 to yuv420
  // so h.264 can ingest
  ESP_ERROR_CHECK(set_fmt(fd));

  ESP_ERROR_CHECK(setup_capture_buffers(fd, buffer));

  ESP_ERROR_CHECK(capture_stream(fd, buffer));

  close(fd);
  // a failed stream doesn't come back from here, so reboot and try again
  ESP_LOGE(TAG, "video failed, restarting");
  vTaskDelay(pdMS_TO_TICKS(1000));
  esp_restart();
}
