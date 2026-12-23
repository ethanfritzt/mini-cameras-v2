#include "rtp.h"

#include "lwip/sockets.h"

#include <string.h>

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

// sends h264 data
// over RTP
void send_h264(int sockfd, uint8_t *data, int len, uint16_t *seq, uint32_t *timestamp,
               uint32_t *ssrc) {
  int MAX_PAYLOAD = 1400;
  int RTP_HEADER  = 12;

  // skip annex-b start code so data[0] is the nal header
  // annex-b has either a 3 or 4 byte sequence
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
  if (len <= MAX_PAYLOAD) {
    uint8_t packet[len + RTP_HEADER];
    write_rtp_header(packet, 1, seq, *timestamp, *ssrc);
    memcpy(packet + RTP_HEADER, data, len);
    send(sockfd, packet, len + RTP_HEADER, 0);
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

    write_rtp_header(packet, (offset + payload_size == len) ? 1 : 0, seq, *timestamp, *ssrc);

    memcpy(packet + RTP_HEADER, payload, 2 + payload_size);
    // send data
    send(sockfd, packet, RTP_HEADER + 2 + payload_size, 0);

    offset += payload_size;
  }
  *timestamp +=
      (90000 / 30); // RFC 6184 requires 90 kHz timestamp clock and we have output set at 30 FPS
}
