#include "encoder.h"

#include "esp_log.h"
#include "esp_video_device.h"
#include "esp_video_ioctl.h"

#include <sys/mman.h>

static const char *TAG = "ENC";

esp_err_t open_encoder(int cam_fd, int *enc_fd, uint8_t **h264) {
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
  ext_ctrls[0].value = 45;
  ext_ctrls[1].id    = V4L2_CID_MPEG_VIDEO_BITRATE;
  ext_ctrls[1].value = 3000000;
  ext_ctrls[2].id    = V4L2_CID_MPEG_VIDEO_H264_MIN_QP;
  ext_ctrls[2].value = 25;
  ext_ctrls[3].id    = V4L2_CID_MPEG_VIDEO_H264_MAX_QP;
  ext_ctrls[3].value = 40;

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

esp_err_t encode_frame(int enc_fd, uint8_t *yuv, uint32_t yuv_size, uint8_t *h264,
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
