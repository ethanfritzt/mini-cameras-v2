#ifndef RTP_H
#define RTP_H

#include <stdint.h>

int  send_h264(int, uint8_t *, int, uint16_t *, uint32_t *, uint32_t *);
void rtp_interval_stats(uint32_t *enobufs, uint32_t *fails);

#endif
