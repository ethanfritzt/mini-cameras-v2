#ifndef WIFI_STA_H
#define WIFI_STA_H

#include "esp_err.h"

esp_err_t wifi_init_sta(void);
int       is_wifi_connected(void);
int       wifi_get_rssi(void);

#endif
