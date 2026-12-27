#include "net.h"

#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/message_buffer.h"
#include "freertos/task.h"
#include "mqtt_client.h"
#include "nvs.h"
#include "sdkconfig.h"

static const char *TAG = "net";
#define TOPIC_BASE "zvezda/" ZV_HW_NODE_ID
static const char *const TOPICS[] = {TOPIC_BASE "/tm", TOPIC_BASE "/tc_ack", TOPIC_BASE "/sync"};
#define TOPIC_TC TOPIC_BASE "/tc"

static char s_ssid[33], s_wpass[65], s_uri[128], s_user[64], s_mpass[65];
static esp_mqtt_client_handle_t s_mqtt;
static volatile bool s_connected;
static MessageBufferHandle_t s_tx;
static net_tc_cb_t s_on_tc;

/* value from NVS namespace "zvezda", else the Kconfig fallback */
static void load(nvs_handle_t h, bool have_nvs, const char *key, char *dst, size_t cap,
                 const char *fallback) {
  size_t len = cap;
  if (have_nvs && nvs_get_str(h, key, dst, &len) == ESP_OK) return;
  strlcpy(dst, fallback, cap);
}

static void load_credentials(void) {
  nvs_handle_t h = 0;
  bool ok = nvs_open("zvezda", NVS_READONLY, &h) == ESP_OK;
  load(h, ok, "wifi_ssid", s_ssid, sizeof s_ssid, CONFIG_ZV_WIFI_SSID);
  load(h, ok, "wifi_pass", s_wpass, sizeof s_wpass, CONFIG_ZV_WIFI_PASSWORD);
  load(h, ok, "mqtt_uri", s_uri, sizeof s_uri, CONFIG_ZV_MQTT_URI);
  load(h, ok, "mqtt_user", s_user, sizeof s_user, CONFIG_ZV_MQTT_USERNAME);
  load(h, ok, "mqtt_pass", s_mpass, sizeof s_mpass, CONFIG_ZV_MQTT_PASSWORD);
  if (ok) nvs_close(h);
}

static void on_wifi(void *arg, esp_event_base_t base, int32_t id, void *data) {
  (void)arg;
  (void)data;
  if (base == WIFI_EVENT && (id == WIFI_EVENT_STA_START || id == WIFI_EVENT_STA_DISCONNECTED))
    esp_wifi_connect();
}

static void on_mqtt(void *arg, esp_event_base_t base, int32_t id, void *data) {
  (void)arg;
  (void)base;
  esp_mqtt_event_handle_t ev = data;
  if (id == MQTT_EVENT_CONNECTED) {
    s_connected = true;
    esp_mqtt_client_subscribe(s_mqtt, TOPIC_TC, 1);
  } else if (id == MQTT_EVENT_DISCONNECTED) {
    s_connected = false;
  } else if (id == MQTT_EVENT_DATA) {
    uint64_t t_rx = (uint64_t)esp_timer_get_time();
    /* retained telecommands are stale by definition; fragments never happen for valid ones */
    if (ev->retain || ev->current_data_offset != 0 || ev->data_len != ev->total_data_len) return;
    if (ev->topic_len != (int)strlen(TOPIC_TC) || memcmp(ev->topic, TOPIC_TC, ev->topic_len)) return;
    s_on_tc((const uint8_t *)ev->data, (size_t)ev->data_len, t_rx);
  }
}

static void tx_task(void *arg) {
  (void)arg;
  static uint8_t msg[ZV_APP_TX_MAX + 2];
  for (;;) {
    size_t n = xMessageBufferReceive(s_tx, msg, sizeof msg, portMAX_DELAY);
    if (n < 2 || !s_mqtt) continue;
    bool reliable = msg[1];
    if (!s_connected && !reliable) continue; /* stale telemetry is not worth queueing */
    esp_mqtt_client_publish(s_mqtt, TOPICS[msg[0]], (const char *)msg + 2, (int)(n - 2),
                            reliable ? 1 : 0, 0);
  }
}

void net_publish(zv_topic_t topic, const uint8_t *data, size_t len, bool reliable) {
  static uint8_t msg[ZV_APP_TX_MAX + 2];
  if (!s_tx || len > ZV_APP_TX_MAX) return;
  msg[0] = (uint8_t)topic;
  msg[1] = reliable;
  memcpy(msg + 2, data, len);
  xMessageBufferSend(s_tx, msg, len + 2, 0); /* full = dropped, never block the supervisor */
}

bool net_connected(void) { return s_connected; }

int8_t net_rssi(void) {
  wifi_ap_record_t ap;
  return esp_wifi_sta_get_ap_info(&ap) == ESP_OK ? ap.rssi : 0;
}

void net_start(net_tc_cb_t on_tc) {
  s_on_tc = on_tc;
  s_tx = xMessageBufferCreate(16 * 1024);
  load_credentials();
  ESP_ERROR_CHECK(esp_netif_init());
  ESP_ERROR_CHECK(esp_event_loop_create_default());
  esp_netif_create_default_wifi_sta();
  wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&init));
  if (!s_ssid[0] || !s_uri[0]) {
    ESP_LOGE(TAG, "no Wi-Fi SSID / MQTT URI provisioned: running offline");
    return;
  }
  ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_wifi, NULL));
  wifi_config_t wifi = {0};
  memcpy(wifi.sta.ssid, s_ssid, strnlen(s_ssid, sizeof wifi.sta.ssid));
  memcpy(wifi.sta.password, s_wpass, strnlen(s_wpass, sizeof wifi.sta.password));
  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
  ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi));
  ESP_ERROR_CHECK(esp_wifi_start());
  ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE)); /* keeps time-sync round trips short */

  esp_mqtt_client_config_t cfg = {
      .broker.address.uri = s_uri,
      .credentials.username = s_user,
      .credentials.authentication.password = s_mpass,
      .credentials.client_id = ZV_HW_NODE_ID,
      .session.keepalive = 10,
      .outbox.limit = 16 * 1024,
  };
  s_mqtt = esp_mqtt_client_init(&cfg);
  if (!s_mqtt) return;
  esp_mqtt_client_register_event(s_mqtt, ESP_EVENT_ANY_ID, on_mqtt, NULL);
  esp_mqtt_client_start(s_mqtt);
  xTaskCreate(tx_task, "tx", 4096, NULL, 6, NULL);
}
