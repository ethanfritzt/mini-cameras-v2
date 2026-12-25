#include "rtp.h"

#include "esp_log.h"
#include "freertos/idf_additions.h"
#include "freertos/projdefs.h"
#include "lwip/sockets.h"

#include <errno.h>
#include <stdint.h>
#include <string.h>
#include <sys/param.h>

static uint32_t rtp_enobufs;
static uint32_t rtp_fails;

void rtp_interval_stats(uint32_t *enobufs, uint32_t *fails) {
  *enobufs    = rtp_enobufs;
  *fails      = rtp_fails;
  rtp_enobufs = 0;
  rtp_fails   = 0;
}

static void write_rtp_header(uint8_t *payload, int marker, uint16_t *seq, uint32_t ts,
                             uint32_t ssrc) {
  // verison 2
  payload[0] = 0x80;

  // marker and payload type
  payload[1] = (marker ? 0x80 : 0) | 0x60;

  // sequence number
  uint16_t s = htons(*seq);
  memcpy(payload + 2, &s, 2);
  (*seq)++;

  // timestamp
  uint32_t t = htonl(ts);
  memcpy(payload + 4, &t, 4);

  // ssrc - synchronization source identifier
  uint32_t ss = htonl(ssrc);
  memcpy(payload + 8, &ss, 4);
}

static int send_packet(int sockfd, uint8_t *packet, int len, int flags) {
  for (int i = 0; i < 3; i++) {
    int s = send(sockfd, packet, len, 0);
    if (s == len) {
      return 0;
    }

    int err = errno;
    if (s < 0 && i < 2) {
      if (err == ENOMEM || err == ENOBUFS) {
        rtp_enobufs++;
        vTaskDelay(1);
        continue;
      }
    }
    rtp_fails++;
    ESP_LOGE("RTP", "send failed errno=%d %s retries=%d", err, strerror(err), i + 1);
    return -1;
  }
  rtp_fails++;
  ESP_LOGE("RTP", "send failed after 3 ENOBUFS retries");
  return -1;
}

static int send_nal(uint8_t *data, int len, int sockfd, uint16_t *seq, uint32_t *timestamp,
                    uint32_t *ssrc, int last_nal) {
  if (len <= 0) {
    return -1;
  }

  int     MAX_PAYLOAD = 1400;
  int     RTP_HEADER  = 12;
  uint8_t nal_header  = data[0]; // first byte after annex-b start code

  // the body is everything after the nal header
  uint8_t *body = data + 1;

  // if the data is less than 1400 bytes then
  // we can just send the data
  if (len <= MAX_PAYLOAD) {
    uint8_t packet[len + RTP_HEADER];
    write_rtp_header(packet, last_nal, seq, *timestamp, *ssrc);
    memcpy(packet + RTP_HEADER, data, len);
    int s = send_packet(sockfd, packet, RTP_HEADER + len, 0);
    if (s < 0) {
      return -1;
    }
    return 0;
  }

  // first bit is the header and we skip it to get the body
  // this will align the length with the body by substracting the header bit
  len -= 1;

  // otherwise start fragmenting into FU-A
  int offset = 0;
  while (offset < len) {
    // length of the fragmented payload
    int payload_size = len - offset;

    // our payload size is the size of the data after the indicator and header
    // hence the +2 and -2
    // the total size of our entire payload should be RTP_HEADER + payload_size + 2
    // cap the size if we try to send something bigger
    if (payload_size > MAX_PAYLOAD - 2) {
      payload_size = MAX_PAYLOAD - 2;
    }

    int start = offset == 0;
    int end   = (offset + payload_size) == len;

    uint8_t payload[MAX_PAYLOAD];
    payload[0] = (nal_header & 0xE0) | 28;                                    // FU-A indicator
    payload[1] = (start ? 0x80 : 0) | (end ? 0x40 : 0) | (nal_header & 0x1F); // header
    memcpy(payload + 2, body + offset, payload_size);

    // prepend rtp header
    uint8_t packet[RTP_HEADER + 2 + payload_size];

    write_rtp_header(packet, (last_nal && end ? 1 : 0), seq, *timestamp, *ssrc);

    memcpy(packet + RTP_HEADER, payload, 2 + payload_size);
    // send data
    int s = send_packet(sockfd, packet, RTP_HEADER + 2 + payload_size, 0);
    if (s < 0) {
      return -1;
    }

    offset += payload_size;
  }
  return 0;
}

// sends h264 data
// over RTP
int send_h264(int sockfd, uint8_t *data, int len, uint16_t *seq, uint32_t *timestamp,
              uint32_t *ssrc) {

  int counter   = 0;
  int nal_start = -1;
  for (int i = 0; i < len; i++) {
    if (data[i] == 0) {
      counter++;
      continue;
    }

    if (data[i] == 1 && counter >= 2) {
      if (nal_start >= 0) {
        int nal_end = i - counter;
        int nal_len = nal_end - nal_start;
        int s       = send_nal(data + nal_start, nal_len, sockfd, seq, timestamp, ssrc, 0);
        if (s < 0) {
          return -1;
        }
      }

      // we have found annex-b
      // this would be the NAL immediatley after
      // and reset the counter
      nal_start = i + 1;
      counter   = 0;
      continue;
    }

    counter = 0;
  }
  if (nal_start >= 0 && nal_start < len) {
    int s = send_nal(data + nal_start, len - nal_start, sockfd, seq, timestamp, ssrc, 1);
    if (s < 0)
      return -1;
  }

  return 0;
}
