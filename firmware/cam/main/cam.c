#include "cc.h"
#include "device.h"
#include "driver/temperature_sensor.h"
#include "encoder.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_video_ioctl.h"
#include "freertos/idf_additions.h"
#include "freertos/projdefs.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "linux/videodev2.h"
#include "lwip/sockets.h"
#include "portmacro.h"
#include "rtp.h"
#include "wifi_sta.h"

#include <fcntl.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/time.h>
#include <unistd.h>

#define BUFFER_COUNT 4

static const char *TAG = "CAM";

typedef struct {
  int      slot;
  int      len;
  uint8_t *data;
  uint32_t ts;
} h264_data;

static QueueHandle_t h264_queue;
static QueueHandle_t freeq;
static uint8_t      *tx_buf[3];

static volatile uint32_t stat_cap;
static volatile uint32_t stat_enc;
static volatile uint32_t stat_sent;
static volatile uint32_t stat_skip;
static volatile uint32_t stat_qdrop;
static volatile uint32_t stat_wifi_drop;
static volatile uint32_t stat_rtp_fail;
static volatile uint32_t stat_idr;
static volatile uint32_t stat_bytes;
static volatile uint32_t stat_enc_us_sum;
static volatile uint32_t stat_enc_us_max;
static volatile uint32_t stat_enc_n;
static volatile uint32_t stat_send_us_sum;
static volatile uint32_t stat_send_us_max;
static volatile uint32_t stat_send_n;
static volatile uint32_t stat_frame_err;

static temperature_sensor_handle_t tsens;
static int64_t                     last_skip_log_us;
static int64_t                     last_qdrop_log_us;
static int64_t                     last_wifi_drop_log_us;
static int64_t                     last_rtp_fail_log_us;

static int log_once_per_sec(int64_t *last_us) {
  int64_t now = esp_timer_get_time();
  if (now - *last_us < 1000000) {
    return 0;
  }
  *last_us = now;
  return 1;
}

static int h264_has_idr(const uint8_t *data, int len) {
  int counter = 0;
  for (int i = 0; i < len; i++) {
    if (data[i] == 0) {
      counter++;
      continue;
    }
    if (data[i] == 1 && counter >= 2 && i + 1 < len && (data[i + 1] & 0x1f) == 5) {
      return 1;
    }
    counter = 0;
  }
  return 0;
}

static void stats_task(void *arg) {
  (void)arg;
  uint32_t seconds = 0;

  while (1) {
    vTaskDelay(pdMS_TO_TICKS(1000));
    seconds++;

    uint32_t cap       = stat_cap;
    uint32_t enc       = stat_enc;
    uint32_t sent      = stat_sent;
    uint32_t skip      = stat_skip;
    uint32_t qdrop     = stat_qdrop;
    uint32_t wifi_drop = stat_wifi_drop;
    uint32_t rtp_fail  = stat_rtp_fail;
    uint32_t idr       = stat_idr;
    uint32_t bytes     = stat_bytes;
    uint32_t enc_n     = stat_enc_n;
    uint32_t send_n    = stat_send_n;
    uint32_t enc_avg   = enc_n ? stat_enc_us_sum / enc_n : 0;
    uint32_t send_avg  = send_n ? stat_send_us_sum / send_n : 0;
    uint32_t enc_max   = stat_enc_us_max;
    uint32_t send_max  = stat_send_us_max;
    uint32_t enobufs   = 0;
    uint32_t rtp_pkt   = 0;
    rtp_interval_stats(&enobufs, &rtp_pkt);

    stat_cap         = 0;
    stat_enc         = 0;
    stat_sent        = 0;
    stat_skip        = 0;
    stat_qdrop       = 0;
    stat_wifi_drop   = 0;
    stat_rtp_fail    = 0;
    stat_idr         = 0;
    stat_bytes       = 0;
    stat_enc_us_sum  = 0;
    stat_enc_us_max  = 0;
    stat_enc_n       = 0;
    stat_send_us_sum = 0;
    stat_send_us_max = 0;
    stat_send_n      = 0;

    float temp = -1.0f;
    if (tsens != NULL) {
      temperature_sensor_get_celsius(tsens, &temp);
    }

    unsigned qdepth = h264_queue ? (unsigned)uxQueueMessagesWaiting(h264_queue) : 0;
    ESP_LOGI("STAT",
             "t=%lus cap=%lu enc=%lu sent=%lu skip=%lu qdrop=%lu wifi_drop=%lu rtp_fail=%lu "
             "enobufs=%lu rtp_pkt=%lu",
             (unsigned long)seconds, (unsigned long)cap, (unsigned long)enc, (unsigned long)sent,
             (unsigned long)skip, (unsigned long)qdrop, (unsigned long)wifi_drop,
             (unsigned long)rtp_fail, (unsigned long)enobufs, (unsigned long)rtp_pkt);
    ESP_LOGI("STAT", "enc_us=%lu/%lu send_us=%lu/%lu kbps=%lu idr=%lu q=%u/3 rssi=%d",
             (unsigned long)enc_avg, (unsigned long)enc_max, (unsigned long)send_avg,
             (unsigned long)send_max, (unsigned long)(bytes * 8 / 1000), (unsigned long)idr, qdepth,
             wifi_get_rssi());
    ESP_LOGI("STAT", "heap_int=%u/%u heap_psram=%u/%u temp=%.1f wifi=%d frame_err=%lu",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
             (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_SPIRAM), temp, is_wifi_connected(),
             (unsigned long)stat_frame_err);
  }
}

static void send_tx(void *arg) {
  int      sockfd = (int)(intptr_t)arg;
  uint16_t seq    = esp_random();
  uint32_t ssrc   = esp_random();

  while (1) {
    h264_data h264;
    xQueueReceive(h264_queue, &h264, portMAX_DELAY);
    if (is_wifi_connected()) {
      int64_t send_start = esp_timer_get_time();
      int     send_err   = send_h264(sockfd, h264.data, h264.len, &seq, &h264.ts, &ssrc);
      uint32_t send_us   = (uint32_t)(esp_timer_get_time() - send_start);
      stat_send_us_sum += send_us;
      stat_send_n++;
      if (send_us > stat_send_us_max) {
        stat_send_us_max = send_us;
      }
      if (send_err == 0) {
        stat_sent++;
        stat_bytes += (uint32_t)h264.len;
        if (h264_has_idr(h264.data, h264.len)) {
          stat_idr++;
        }
      } else {
        stat_rtp_fail++;
        if (log_once_per_sec(&last_rtp_fail_log_us)) {
          ESP_LOGE("RTP", "send_h264 failed len=%d", h264.len);
        }
      }
    } else {
      stat_wifi_drop++;
      if (log_once_per_sec(&last_wifi_drop_log_us)) {
        ESP_LOGW(TAG, "wifi down, drop encoded frame len=%d", h264.len);
      }
    }

    if (xQueueSend(freeq, &h264.slot, 0) != pdTRUE) {
      ESP_LOGE(TAG, "failed to return tx slot %d", h264.slot);
    }
  }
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
  // create queue that will send h.264 over the wire
  h264_queue = xQueueCreate(3, sizeof(h264_data));
  freeq      = xQueueCreate(3, sizeof(int));

  uint16_t seq       = esp_random();
  uint32_t ssrc      = esp_random();
  uint32_t ts_offset = (uint16_t)esp_random();

  // open socket to send video data
  int sockfd = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);

  // if our socket failed
  if (sockfd < 0) {
    ESP_LOGE("SOCK", "failed to open socket");
    return ESP_FAIL;
  }

  // connect to server through socket
  // for now we are just sending to my local machine for testing
  struct sockaddr_in s;
  inet_pton(AF_INET, "192.168.1.167", &s.sin_addr);
  s.sin_family = AF_INET;
  s.sin_port   = htons(5002);
  int err      = connect(sockfd, (struct sockaddr *)&s, sizeof(s));

  if (err < 0) {
    ESP_LOGE("SOCK", "failed to connect to sta through socket, with error code %d", strerror(err));
    close(sockfd);
    return ESP_FAIL;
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

  struct v4l2_buffer enc_out_buf;
  memset(&enc_out_buf, 0, sizeof(enc_out_buf));
  enc_out_buf.index  = 0;
  enc_out_buf.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  enc_out_buf.memory = V4L2_MEMORY_MMAP;
  if (ioctl(enc_fd, VIDIOC_QUERYBUF, &enc_out_buf) != 0) {
    ESP_LOGE(TAG, "failed to query encoder output buffer: %s (%d)", strerror(errno), errno);
    return ESP_FAIL;
  }

  for (int slot = 0; slot < 3; slot++) {
    tx_buf[slot] = malloc(enc_out_buf.length);
    if (tx_buf[slot] == NULL) {
      ESP_LOGE(TAG, "failed to allocate tx buffer %d", slot);
      return ESP_FAIL;
    }
    xQueueSend(freeq, &slot, 0);
  }

  xTaskCreatePinnedToCore(send_tx, "send_tx", 8196, (void *)(intptr_t)sockfd, 5, NULL, 1);
  xTaskCreate(stats_task, "stats", 4096, NULL, 3, NULL);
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
    int64_t capture_us = 0;
    if (ioctl(fd, VIDIOC_DQBUF, &buf) != 0) {
      ESP_LOGE(TAG, "failed to dequeue frame: %s (%d)", strerror(errno), errno);
      break;
    }
    capture_us = esp_timer_get_time();
    stat_cap++;

    if (buf.index >= BUFFER_COUNT) {
      ESP_LOGE(TAG, "unexpected buffer index %lu", (unsigned long)buf.index);
      break;
    }

    // an error frame still has to be requeued below
    int       have_frame = (buf.flags & V4L2_BUF_FLAG_DONE) && buf.bytesused > 0;
    int       slot       = -1;
    esp_err_t enc_err    = ESP_OK;
    uint32_t  h264_size  = 0;
    if (have_frame) {
      if (xQueueReceive(freeq, &slot, 0) != pdTRUE) {
        // send side is full. skip this capture before the encoder sees it.
        have_frame = 0;
        stat_skip++;
        if (log_once_per_sec(&last_skip_log_us)) {
          ESP_LOGW(TAG, "skip capture, send queue full");
        }
      } else {
        frames++;
        int64_t enc_start = esp_timer_get_time();
        enc_err           = encode_frame(enc_fd, buffer[buf.index], buf.bytesused, h264, &h264_size);
        uint32_t enc_us   = (uint32_t)(esp_timer_get_time() - enc_start);
        stat_enc_us_sum += enc_us;
        stat_enc_n++;
        if (enc_us > stat_enc_us_max) {
          stat_enc_us_max = enc_us;
        }
        if (enc_err == ESP_OK) {
          stat_enc++;
        }
      }
    } else if (buf.flags & V4L2_BUF_FLAG_ERROR) {
      stat_frame_err++;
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

      // get the timestamp
      uint32_t frame_ts = (uint32_t)(capture_us * 90000LL / 1000000LL) + ts_offset;

      // start sending frames
      memcpy(tx_buf[slot], h264, h264_size);

      h264_data h264_payload = {
          .slot = slot,
          .data = tx_buf[slot],
          .len  = h264_size,
          .ts   = frame_ts,
      };
      if (xQueueSend(h264_queue, &h264_payload, 0) != pdTRUE) {
        stat_qdrop++;
        if (log_once_per_sec(&last_qdrop_log_us)) {
          ESP_LOGW(TAG, "drop encoded frame, h264_queue full len=%lu", (unsigned long)h264_size);
        }
        xQueueSend(freeq, &slot, 0);
      }
    } else if (enc_err == ESP_FAIL) {
      xQueueSend(freeq, &slot, 0);
      bad_encodes++;
      if (bad_encodes >= 5) {
        ESP_LOGE(TAG, "encoder failed 5 frames in a row");
        break;
      }
    } else {
      xQueueSend(freeq, &slot, 0);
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
  temperature_sensor_config_t tsens_cfg = TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10, 80);
  if (temperature_sensor_install(&tsens_cfg, &tsens) == ESP_OK &&
      temperature_sensor_enable(tsens) == ESP_OK) {
    ESP_LOGI(TAG, "temperature sensor ready");
  } else {
    tsens = NULL;
    ESP_LOGW(TAG, "temperature sensor unavailable");
  }

  esp_err_t ret = wifi_init_sta();

  if (ret != ESP_OK) {
    // we couldn't connect to wifi, restart and retry
    ESP_LOGI(TAG, "Could not connect to network, restarting and retrying");
    vTaskDelay(pdMS_TO_TICKS(1000));
    esp_restart();
  }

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

  esp_err_t err = capture_stream(fd, buffer);
  ESP_LOGE(TAG, "stream stopped: %s", esp_err_to_name(err));

  close(fd);
  // a failed stream doesn't come back from here, so reboot and try again
  ESP_LOGE(TAG, "video failed, restarting");
  vTaskDelay(pdMS_TO_TICKS(1000));
  esp_restart();
}
