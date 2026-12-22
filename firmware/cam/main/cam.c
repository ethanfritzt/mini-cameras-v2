#include "board_pins.h"
#include "cc.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_video_device.h"
#include "esp_video_init.h"
#include "esp_video_ioctl.h"
#include "esp_wifi.h"
#include "esp_wifi_default.h"
#include "esp_wifi_types_generic.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "linux/videodev2.h"
#include "lwip/netdb.h"
#include "lwip/sockets.h"
#include "nvs_flash.h"

#include <errno.h>
#include <fcntl.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/time.h>
#include <unistd.h>

#define BUFFER_COUNT 2

static const char *TAG = "CAM";

static uint16_t rtp_seq;
static uint32_t rtp_ts;
static uint32_t rtp_ssrc = 0x12345678;

// event group
// used to signal when we are connected to wifi
static EventGroupHandle_t s_wifi_event_group;

#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT BIT1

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
    ESP_LOGE(TAG, "driver kept format %c%c%c%c", (char)(pix & 0xff), (char)((pix >> 8) & 0xff),
             (char)((pix >> 16) & 0xff), (char)((pix >> 24) & 0xff));
    return ESP_FAIL;
  }

  return ESP_OK;
}

static esp_err_t open_encoder(int cam_fd, int *enc_fd, uint8_t **h264) {
  struct v4l2_format     cam_fmt;
  struct v4l2_streamparm cam_parm;

  // the encoder has to be told the size and interval the sensor settled on
  memset(&cam_fmt, 0, sizeof(cam_fmt));
  cam_fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (ioctl(cam_fd, VIDIOC_G_FMT, &cam_fmt) != 0) {
    ESP_LOGE(TAG, "failed to get format: %s (%d)", strerror(errno), errno);
    return ESP_FAIL;
  }

  memset(&cam_parm, 0, sizeof(cam_parm));
  cam_parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (ioctl(cam_fd, VIDIOC_G_PARM, &cam_parm) != 0) {
    ESP_LOGE(TAG, "failed to get frame interval: %s (%d)", strerror(errno), errno);
    return ESP_FAIL;
  }

  // hardware h.264 encoder, a second device from the camera
  *enc_fd = open(ESP_VIDEO_H264_DEVICE_NAME, O_RDWR);
  if (*enc_fd < 0) {
    ESP_LOGE(TAG, "failed to open encoder: %s (%d)", strerror(errno), errno);
    return ESP_FAIL;
  }

  // don't sit forever if the encoder stops handing buffers back
  struct timeval dq_timeout;
  memset(&dq_timeout, 0, sizeof(dq_timeout));
  dq_timeout.tv_sec = 2;
  if (ioctl(*enc_fd, VIDIOC_S_DQBUF_TIMEOUT, &dq_timeout) != 0) {
    ESP_LOGE(TAG, "failed to set encoder dequeue timeout: %s (%d)", strerror(errno), errno);
    close(*enc_fd);
    return ESP_FAIL;
  }

  // one keyframe a second at 30fps, about 1 Mbit, qp held in a usable range
  struct v4l2_ext_control ext_ctrls[4];
  memset(ext_ctrls, 0, sizeof(ext_ctrls));
  ext_ctrls[0].id    = V4L2_CID_MPEG_VIDEO_H264_I_PERIOD;
  ext_ctrls[0].value = 30;
  ext_ctrls[1].id    = V4L2_CID_MPEG_VIDEO_BITRATE;
  ext_ctrls[1].value = 1000000;
  ext_ctrls[2].id    = V4L2_CID_MPEG_VIDEO_H264_MIN_QP;
  ext_ctrls[2].value = 28;
  ext_ctrls[3].id    = V4L2_CID_MPEG_VIDEO_H264_MAX_QP;
  ext_ctrls[3].value = 45;

  struct v4l2_ext_controls controls;
  memset(&controls, 0, sizeof(controls));
  controls.ctrl_class = V4L2_CID_CODEC_CLASS;
  controls.count      = 4;
  controls.controls   = ext_ctrls;
  if (ioctl(*enc_fd, VIDIOC_S_EXT_CTRLS, &controls) != 0) {
    ESP_LOGE(TAG, "failed to set encoder controls: %s (%d)", strerror(errno), errno);
    close(*enc_fd);
    return ESP_FAIL;
  }

  // match the sensor's frame interval
  struct v4l2_streamparm sparm;
  memset(&sparm, 0, sizeof(sparm));
  sparm.type                      = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  sparm.parm.capture.capability   = V4L2_CAP_TIMEPERFRAME;
  sparm.parm.capture.timeperframe = cam_parm.parm.capture.timeperframe;
  if (ioctl(*enc_fd, VIDIOC_S_PARM, &sparm) != 0) {
    ESP_LOGE(TAG, "failed to set encoder frame interval: %s (%d)", strerror(errno), errno);
    close(*enc_fd);
    return ESP_FAIL;
  }

  // yuv420 in, same size the camera is producing
  struct v4l2_format fmt;
  memset(&fmt, 0, sizeof(fmt));
  fmt.type                = V4L2_BUF_TYPE_VIDEO_OUTPUT;
  fmt.fmt.pix.width       = cam_fmt.fmt.pix.width;
  fmt.fmt.pix.height      = cam_fmt.fmt.pix.height;
  fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_YUV420;
  if (ioctl(*enc_fd, VIDIOC_S_FMT, &fmt) != 0) {
    ESP_LOGE(TAG, "failed to set encoder input format: %s (%d)", strerror(errno), errno);
    close(*enc_fd);
    return ESP_FAIL;
  }
  if (fmt.fmt.pix.pixelformat != V4L2_PIX_FMT_YUV420) {
    uint32_t pix = fmt.fmt.pix.pixelformat;
    ESP_LOGE(TAG, "encoder kept input format %c%c%c%c", (char)(pix & 0xff),
             (char)((pix >> 8) & 0xff), (char)((pix >> 16) & 0xff), (char)((pix >> 24) & 0xff));
    close(*enc_fd);
    return ESP_FAIL;
  }

  // we pass the camera's mmap buffer in directly
  struct v4l2_requestbuffers req;
  memset(&req, 0, sizeof(req));
  req.count  = 1;
  req.type   = V4L2_BUF_TYPE_VIDEO_OUTPUT;
  req.memory = V4L2_MEMORY_USERPTR;
  if (ioctl(*enc_fd, VIDIOC_REQBUFS, &req) != 0) {
    ESP_LOGE(TAG, "failed to request encoder input buffer: %s (%d)", strerror(errno), errno);
    close(*enc_fd);
    return ESP_FAIL;
  }

  // h.264 comes back in one mmap buffer
  memset(&fmt, 0, sizeof(fmt));
  fmt.type                = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  fmt.fmt.pix.width       = cam_fmt.fmt.pix.width;
  fmt.fmt.pix.height      = cam_fmt.fmt.pix.height;
  fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_H264;
  if (ioctl(*enc_fd, VIDIOC_S_FMT, &fmt) != 0) {
    ESP_LOGE(TAG, "failed to set encoder output format: %s (%d)", strerror(errno), errno);
    close(*enc_fd);
    return ESP_FAIL;
  }
  if (fmt.fmt.pix.pixelformat != V4L2_PIX_FMT_H264) {
    uint32_t pix = fmt.fmt.pix.pixelformat;
    ESP_LOGE(TAG, "encoder kept output format %c%c%c%c", (char)(pix & 0xff),
             (char)((pix >> 8) & 0xff), (char)((pix >> 16) & 0xff), (char)((pix >> 24) & 0xff));
    close(*enc_fd);
    return ESP_FAIL;
  }

  memset(&req, 0, sizeof(req));
  req.count  = 1;
  req.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  req.memory = V4L2_MEMORY_MMAP;
  if (ioctl(*enc_fd, VIDIOC_REQBUFS, &req) != 0) {
    ESP_LOGE(TAG, "failed to request encoder output buffer: %s (%d)", strerror(errno), errno);
    close(*enc_fd);
    return ESP_FAIL;
  }

  struct v4l2_buffer buf;
  memset(&buf, 0, sizeof(buf));
  buf.index  = 0;
  buf.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  buf.memory = V4L2_MEMORY_MMAP;
  if (ioctl(*enc_fd, VIDIOC_QUERYBUF, &buf) != 0) {
    ESP_LOGE(TAG, "failed to query encoder output buffer: %s (%d)", strerror(errno), errno);
    close(*enc_fd);
    return ESP_FAIL;
  }

  // map the bitstream buffer into our address space
  *h264 =
      (uint8_t *)mmap(NULL, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED, *enc_fd, buf.m.offset);
  if (*h264 == MAP_FAILED) {
    ESP_LOGE(TAG, "failed to mmap encoder output: %s (%d)", strerror(errno), errno);
    close(*enc_fd);
    return ESP_FAIL;
  }

  // hand the empty bitstream buffer over so the encoder has somewhere to write
  if (ioctl(*enc_fd, VIDIOC_QBUF, &buf) != 0) {
    ESP_LOGE(TAG, "failed to queue encoder output buffer: %s (%d)", strerror(errno), errno);
    close(*enc_fd);
    return ESP_FAIL;
  }

  return ESP_OK;
}

static esp_err_t encode_frame(int enc_fd, uint8_t *yuv, uint32_t yuv_size, uint8_t *h264,
                              uint32_t *h264_size) {
  struct v4l2_buffer in;

  // queue the yuv frame. the encoder writes h.264 into the buffer we mapped
  memset(&in, 0, sizeof(in));
  in.type      = V4L2_BUF_TYPE_VIDEO_OUTPUT;
  in.memory    = V4L2_MEMORY_USERPTR;
  in.m.userptr = (unsigned long)yuv;
  in.length    = yuv_size;
  in.bytesused = yuv_size;
  if (ioctl(enc_fd, VIDIOC_QBUF, &in) != 0) {
    ESP_LOGE(TAG, "failed to queue encoder input: %s (%d)", strerror(errno), errno);
    return ESP_ERR_INVALID_STATE;
  }

  struct v4l2_buffer out;
  memset(&out, 0, sizeof(out));
  out.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  out.memory = V4L2_MEMORY_MMAP;
  if (ioctl(enc_fd, VIDIOC_DQBUF, &out) != 0) {
    ESP_LOGE(TAG, "failed to dequeue encoded frame: %s (%d)", strerror(errno), errno);
    return ESP_ERR_INVALID_STATE;
  }

  // annex-b start code, otherwise this isn't a bitstream we can use
  // annex-b lets a decoder know where an h.264 NAL unit begins for its parser
  int start = 0;
  if (out.bytesused >= 4 && h264[0] == 0 && h264[1] == 0 && h264[2] == 0 && h264[3] == 1) {
    start = 1;
  } else if (out.bytesused >= 3 && h264[0] == 0 && h264[1] == 0 && h264[2] == 1) {
    start = 1;
  }

  esp_err_t ret = ESP_OK;
  if ((out.flags & V4L2_BUF_FLAG_DONE) && start) {
    *h264_size = out.bytesused;
  } else {
    ESP_LOGE(TAG, "bad encoded frame: flags 0x%lx, %lu bytes", (unsigned long)out.flags,
             (unsigned long)out.bytesused);
    ret = ESP_FAIL;
  }

  // give the bitstream buffer back, then take our yuv pointer back
  if (ioctl(enc_fd, VIDIOC_QBUF, &out) != 0) {
    ESP_LOGE(TAG, "failed to requeue encoded frame: %s (%d)", strerror(errno), errno);
    return ESP_ERR_INVALID_STATE;
  }
  if (ioctl(enc_fd, VIDIOC_DQBUF, &in) != 0) {
    ESP_LOGE(TAG, "failed to reclaim encoder input: %s (%d)", strerror(errno), errno);
    return ESP_ERR_INVALID_STATE;
  }

  return ret;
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

void write_rtp_header(uint8_t *payload, int marker) {
  // verison 2
  payload[0] = 0x80;
  payload[1] = (marker ? 0x80 : 0) | 0x60;

  uint16_t seq = htons(rtp_seq++);
  memcpy(payload + 2, &seq, 2);

  uint32_t ts = htonl(rtp_ts);
  memcpy(payload + 4, &ts, 4);

  uint32_t ssrc = htonl(rtp_ssrc);
  memcpy(payload + 8, &ssrc, 4);
}

// sends h264 data
// over RTP
void send_h264(int sockfd, uint8_t *data, int len) {
  int MAX_PAYLOAD = 1400;

  // skip annex-b start code so data[0] is the nal header
  if (len >= 4 && data[0] == 0 && data[1] == 0 && data[2] == 0 && data[3] == 1) {
    data += 4;
    len -= 4;
  } else if (len >= 3 && data[0] == 0 && data[1] == 0 && data[2] == 1) {
    data += 3;
    len -= 3;
  }
  uint8_t nal_header = data[0]; // first byte after annex-b start code

  // the body is everything after the nal header
  uint8_t *body = data + 1;

  // if the data is less than 1400 bytes then
  // we can just send the data
  if (len <= 1400) {
    uint8_t packet[len + 12];
    write_rtp_header(packet, 1);
    memcpy(packet + 12, data, len + 12);
    send(sockfd, packet, len + 12, 0);
    return;
  }

  // first bit is the header and we skip it to get the body
  // this will align the length with the body by substracting the header bit
  len -= 1;

  // otherwise start fragmenting into FU-A
  int offset = 0;
  while (offset < len) {
    // length of the fragmented payload
    int payload_size = len - offset;

    // cap the size if we try to send something bigger
    if (payload_size > MAX_PAYLOAD - 2) {
      payload_size = MAX_PAYLOAD - 2;
    }

    int start = offset == 0;
    int end   = (offset + payload_size) == len;

    uint8_t payload[MAX_PAYLOAD];
    payload[0] = (nal_header & 0xE0) | 28;
    payload[1] = (start ? 0x80 : 0) | (end ? 0x40 : 0) | (nal_header & 0x1F);
    memcpy(payload + 2, body + offset, payload_size);

    // prepend rtp header
    int     RTP_HEADER = 12;
    uint8_t packet[RTP_HEADER + 2 + payload_size];

    write_rtp_header(packet, (offset + payload_size == len) ? 1 : 0);

    memcpy(packet + 12, payload, 2 + payload_size);
    // send data
    send(sockfd, packet, RTP_HEADER + 2 + payload_size, 0);

    offset += payload_size;
  }
}

static esp_err_t capture_stream(int fd, uint8_t *buffer[BUFFER_COUNT]) {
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

      send_h264(sockfd, h264, h264_size);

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

static void event_handler(void *arg, esp_event_base_t event_base, int32_t event_id,
                          void *event_data) {
  if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
    esp_wifi_connect();
  } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
    ESP_LOGI(TAG, "connect to the AP fail");
  } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
    ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
    ESP_LOGI(TAG, "got ip:" IPSTR, IP2STR(&event->ip_info.ip));
    xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
  }
}

void wifi_init_sta() {
  s_wifi_event_group = xEventGroupCreate();

  // init tcp/ip stack
  ESP_ERROR_CHECK(esp_netif_init());

  // create event loop
  ESP_ERROR_CHECK(esp_event_loop_create_default());

  // creates default wifi sta
  // returns pointer to netif instance
  esp_netif_create_default_wifi_sta();

  wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&cfg));

  // once the stream is set up connect to wifi
  wifi_config_t wifi_config = {
      .sta = {.ssid = CONFIG_ESP_WIFI_SSID, .password = CONFIG_ESP_WIFI_PASS}};

  // register the event handler
  esp_event_handler_instance_t instance_any_id;
  esp_event_handler_instance_t instance_got_ip;
  ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &event_handler,
                                                      NULL, &instance_any_id));
  ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &event_handler,
                                                      NULL, &instance_got_ip));
  // set the mode to station
  esp_wifi_set_mode(WIFI_MODE_STA);

  // set wifi config
  esp_wifi_set_config(WIFI_IF_STA, &wifi_config);

  // start wifi
  ESP_ERROR_CHECK(esp_wifi_start());

  /* Waiting until either the connection is established (WIFI_CONNECTED_BIT) or connection failed
   * for the maximum number of re-tries (WIFI_FAIL_BIT). The bits are set by event_handler() (see
   * above) */
  EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group, WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
                                         pdFALSE, pdFALSE, portMAX_DELAY);

  /* xEventGroupWaitBits() returns the bits before the call returned, hence we can test which event
   * actually happened. */
  if (bits & WIFI_CONNECTED_BIT) {
    ESP_LOGI(TAG, "connected to ap");
  } else if (bits & WIFI_FAIL_BIT) {
    ESP_LOGI(TAG, "Failed to connect to ap");
  } else {
    ESP_LOGE(TAG, "UNEXPECTED EVENT");
  }
}

void app_main(void) {
  // Initialize NVS
  esp_err_t ret = nvs_flash_init();
  if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    ESP_ERROR_CHECK(nvs_flash_erase());
    ret = nvs_flash_init();
  }
  ESP_ERROR_CHECK(ret);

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
