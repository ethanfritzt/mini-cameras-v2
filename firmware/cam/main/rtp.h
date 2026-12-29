#ifndef RTP_H
#define RTP_H

#include <stdint.h>

int send_h264(int sockfd, const uint8_t *data, int len, uint16_t *seq, uint32_t timestamp,
              uint32_t ssrc);

#endif
