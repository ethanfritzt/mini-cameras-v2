#include "wifi_sta.h"

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_wifi_default.h"
#include "esp_wifi_types_generic.h"
#include "freertos/idf_additions.h"
#include "freertos/projdefs.h"
#include "nvs_flash.h"

#include <stdbool.h>

static const char *TAG = "WIFI";

// event group
// used to signal when we are connected to wifi
static EventGroupHandle_t s_wifi_event_group;

#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT BIT1

static const int MAX_NUM_RETRY = 3;

static esp_timer_handle_t s_reconnect_timer;

static void reconnect_timer_cb(void *arg) {
  esp_err_t err = esp_wifi_connect();
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "reconnect failed: %s", esp_err_to_name(err));
    esp_timer_start_once(s_reconnect_timer, 1000000);
  }
}

static void create_reconnect_timer() {
  const esp_timer_create_args_t args = {.callback = reconnect_timer_cb, .name = "wifi_reconnect"};

  ESP_ERROR_CHECK(esp_timer_create(&args, &s_reconnect_timer));
}

static int wifi_get_rssi(void) {
  wifi_ap_record_t ap;
  if (esp_wifi_sta_get_ap_info(&ap) != ESP_OK) {
    return 0;
  }
  return ap.rssi;
}

static void event_handler(void *arg, esp_event_base_t event_base, int32_t event_id,
                          void *event_data) {
  static int  retry_count   = 0;
  static bool has_connected = false;
  if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
    esp_wifi_connect();
  } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
    wifi_event_sta_disconnected_t *disc = (wifi_event_sta_disconnected_t *)event_data;
    ESP_LOGW(TAG, "disconnected reason=%d rssi=%d", disc->reason, disc->rssi);
    xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    // keep retrying forever if we were connected before
    // otherwise give up after MAX_NUM_RETRY
    if (has_connected || retry_count < MAX_NUM_RETRY) {
      retry_count++;

      ESP_LOGI(TAG, "retrying wifi connection, attempt number: %d", retry_count);
      // reconnect delay
      esp_err_t err = esp_timer_start_once(s_reconnect_timer, 1000000);
      if (err == ESP_ERR_INVALID_STATE) {
        // a reconnect is already scheduled
      } else if (err != ESP_OK) {
        ESP_LOGE(TAG, "reconnect timer failed: %s", esp_err_to_name(err));
        esp_wifi_connect();
      }
    } else {
      // we have exhausted retries
      // and something is seriously wrong with the wifi
      xEventGroupSetBits(s_wifi_event_group, WIFI_FAIL_BIT);
    }

  } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
    // we are connected
    // make sure to reset retry counter
    bool reconnect           = has_connected;
    has_connected            = true;
    retry_count              = 0;
    ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
    ESP_LOGI(TAG, "got ip:" IPSTR, IP2STR(&event->ip_info.ip));
    if (reconnect) {
      ESP_LOGI(TAG, "reconnected rssi=%d", wifi_get_rssi());
    }
    xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
  }
}

int is_wifi_connected() {
  return xEventGroupGetBits(s_wifi_event_group) & WIFI_CONNECTED_BIT;
}

static esp_err_t init_nvs() {
  esp_err_t ret = nvs_flash_init();
  if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    ESP_ERROR_CHECK(nvs_flash_erase());
    ret = nvs_flash_init();
  }

  return ret;
}

esp_err_t wifi_init_sta() {
  // required to init nvs to use wifi
  ESP_ERROR_CHECK(init_nvs());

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

  // credentials come from menuconfig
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
  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));

  // set wifi config
  ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));

  // start wifi
  create_reconnect_timer();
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

    // set wifi power save mode
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    return ESP_OK;
  } else if (bits & WIFI_FAIL_BIT) {
    ESP_LOGI(TAG, "Failed to connect to ap");
    return ESP_FAIL;
  } else {
    ESP_LOGE(TAG, "UNEXPECTED EVENT");
  }

  return ESP_FAIL;
}
