/*
 * ZVEZDA thermal node. Tasks:
 *   supervisor : owns zv_app (and so zv_supervisor) and the heater PWM; fed by one queue
 *   ds18b20    : 1 Hz probe readings
 *   ina226     : 2 Hz power readings
 *   tx         : MQTT publishing (net.c)
 */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "drivers.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "net.h"
#include "nvs_flash.h"
#include "zv_app.h"

static const char *TAG = "node";
#define TICK_US 100000u
#define START_TIMEOUT_US 30000000u /* start the supervisor even if MQTT never connects */

typedef enum { MSG_PROBE, MSG_POWER, MSG_TC } msg_kind_t;
typedef struct {
  msg_kind_t kind;
  uint8_t index;
  uint8_t errors; /* MSG_PROBE: failed read attempts in this cycle */
  float a, b;
  uint64_t t_us;
  uint8_t *data; /* MSG_TC: heap copy, freed by the supervisor task */
  size_t len;
} msg_t;

static QueueHandle_t s_queue;
static zv_app_t s_app;
/* self-test inputs, written once by the sensor tasks */
static volatile bool s_ow_checked, s_ow_ok, s_ina_checked, s_ina_ok;

static uint64_t now_us(void) { return (uint64_t)esp_timer_get_time(); }

static void io_publish(void *ctx, zv_topic_t topic, const uint8_t *data, size_t len, bool rel) {
  (void)ctx;
  net_publish(topic, data, len, rel);
}

static uint64_t io_now(void *ctx) {
  (void)ctx;
  return now_us();
}

static void on_tc(const uint8_t *data, size_t len, uint64_t t_rx) {
  if (len == 0 || len > ZV_APP_TC_MAX) return;
  msg_t m = {.kind = MSG_TC, .t_us = t_rx, .len = len, .data = malloc(len)};
  if (!m.data) return;
  memcpy(m.data, data, len);
  if (xQueueSend(s_queue, &m, 0) != pdTRUE) free(m.data);
}

static void supervisor_task(void *arg) {
  (void)arg;
  ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
  bool arm = false, arm_prev = false, started = false;
  uint64_t next_tick = now_us();
  zv_app_health_t health = {0};
  for (;;) {
    msg_t m;
    int64_t wait_us = (int64_t)next_tick - (int64_t)now_us();
    if (xQueueReceive(s_queue, &m, wait_us > 0 ? pdMS_TO_TICKS(wait_us / 1000) : 0) == pdTRUE) {
      switch (m.kind) {
        case MSG_PROBE:
          zv_app_count_probe_errors(&s_app, m.errors);
          zv_app_on_probe(&s_app, m.index, m.a, m.t_us);
          break;
        case MSG_POWER: zv_app_on_power(&s_app, m.index, m.a, m.b, m.t_us); break;
        case MSG_TC:
          zv_app_on_tc(&s_app, m.data, m.len, m.t_us);
          free(m.data);
          break;
      }
    }
    uint64_t t = now_us();
    /* ARM: off takes effect at once, on needs two consecutive reads */
    bool raw = gpio_get_level((gpio_num_t)ZV_HW_GPIO_ARM) != 0;
    arm = raw && arm_prev;
    arm_prev = raw;
    zv_app_set_arm(&s_app, arm, t);

    if (!started && ((net_connected() && s_ow_checked && s_ina_checked) || t > START_TIMEOUT_US)) {
      bool ok = s_ow_ok && s_ina_ok;
      started = zv_app_start(&s_app, t, ok) == 0;
      if (started) ESP_LOGI(TAG, "supervisor started, self-test %s", ok ? "ok" : "FAILED");
      else ESP_LOGE(TAG, "supervisor failed to start: heater stays off");
    }
    if (t >= next_tick) {
      health.wifi_rssi = net_rssi();
      health.free_heap = esp_get_free_heap_size();
      zv_app_tick(&s_app, t, &health);
      next_tick = t + TICK_US;
    }
    heater_set_w(zv_app_heater_w(&s_app, now_us()));
    esp_task_wdt_reset();
  }
}

static void ds_command(const zv_onewire_t *ow, const uint8_t *rom, uint8_t cmd) {
  if (rom) {
    zv_ow_write_byte(ow, 0x55); /* Match ROM */
    for (int i = 0; i < 8; i++) zv_ow_write_byte(ow, rom[i]);
  } else {
    zv_ow_write_byte(ow, 0xCC); /* Skip ROM */
  }
  zv_ow_write_byte(ow, cmd);
}

static void ds_set_12bit(const zv_onewire_t *ow) {
  if (!ow->reset(ow->ctx)) return;
  ds_command(ow, NULL, 0x4E); /* Write Scratchpad: TH, TL, config */
  zv_ow_write_byte(ow, 0x4B);
  zv_ow_write_byte(ow, 0x46);
  zv_ow_write_byte(ow, 0x7F);
}

typedef struct {
  const zv_onewire_t *ow;
  const uint8_t *rom;
  float last; /* previous good value */
  bool converted;
} probe_read_t;

static float ds_read_once(void *ctx) {
  const probe_read_t *p = ctx;
  if (!p->converted || !p->ow->reset(p->ow->ctx)) return NAN;
  uint8_t s[9];
  ds_command(p->ow, p->rom, 0xBE); /* Read Scratchpad */
  for (int k = 0; k < 9; k++) s[k] = zv_ow_read_byte(p->ow);
  float temp = zv_ds18b20_temp(s);
  if (isfinite(temp) && s[4] != 0x7F) { /* sensor was power-cycled or misconfigured */
    ds_set_12bit(p->ow);
    return NAN;
  }
  /* 85.0 is the power-on value: real only if we were already close to it */
  if (temp == 85.0f && !(fabsf(p->last - 85.0f) < 5.0f)) return NAN;
  return temp;
}

static void ds18b20_task(void *arg) {
  (void)arg;
  static uint8_t roms[ZV_MAX_NODES][8];
  static float last[ZV_HW_N_PROBES];
  zv_onewire_t ow;
  onewire_gpio_init(&ow);
  int n = zv_ow_search(&ow, roms, ZV_MAX_NODES);
  ESP_LOGI(TAG, "1-Wire: %d device(s)", n);
  for (int i = 0; i < n; i++)
    ESP_LOGI(TAG, "  rom: \"%02x%02x%02x%02x%02x%02x%02x%02x\"", roms[i][0], roms[i][1], roms[i][2],
             roms[i][3], roms[i][4], roms[i][5], roms[i][6], roms[i][7]);
  ds_set_12bit(&ow);
  for (int i = 0; i < ZV_HW_N_PROBES; i++) last[i] = NAN;
  s_ow_ok = n > 0;
  s_ow_checked = true;

  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    bool converting = ow.reset(ow.ctx) || ow.reset(ow.ctx);
    if (converting) ds_command(&ow, NULL, 0x44);
    uint64_t t_sample = now_us();
    vTaskDelay(pdMS_TO_TICKS(750));
    for (int i = 0; i < ZV_HW_N_PROBES; i++) {
      probe_read_t p = {&ow, zv_hw_probes[i].rom, last[i], converting};
      unsigned errors = 0;
      /* all-zero ROM = not assigned: failed, but not a bus error */
      float temp = p.rom[0] ? zv_probe_read(ds_read_once, &p, &errors) : NAN;
      if (isfinite(temp)) last[i] = temp;
      msg_t m = {.kind = MSG_PROBE, .index = (uint8_t)i, .errors = (uint8_t)errors, .a = temp,
                 .t_us = t_sample};
      xQueueSend(s_queue, &m, pdMS_TO_TICKS(20));
    }
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(1000));
  }
}

static void ina226_task(void *arg) {
  (void)arg;
  bool ok = ina226_bus_init();
  for (int i = 0; i < ZV_HW_N_INA; i++) ok = ina226_setup(zv_hw_ina[i].address) && ok;
  s_ina_ok = ok;
  s_ina_checked = true;
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(500));
    for (int i = 0; i < ZV_HW_N_INA; i++) {
      const zv_hw_ina_t *c = &zv_hw_ina[i];
      float v = NAN, a = NAN;
      if (!ina226_read(c->address, c->shunt_ohm, c->cal_gain, &v, &a)) ina226_setup(c->address);
      msg_t m = {.kind = MSG_POWER, .index = (uint8_t)i, .a = v, .b = a, .t_us = now_us()};
      xQueueSend(s_queue, &m, pdMS_TO_TICKS(20));
    }
  }
}

static void heater_off_on_shutdown(void) { heater_set_w(0.0f); }

void app_main(void) {
  /* first of all: heater gate low (an external pull-down covers the time before this) */
  gpio_set_level((gpio_num_t)ZV_HW_GPIO_HEATER_PWM, 0);
  gpio_set_direction((gpio_num_t)ZV_HW_GPIO_HEATER_PWM, GPIO_MODE_OUTPUT);
  heater_init();
  ESP_ERROR_CHECK(esp_register_shutdown_handler(heater_off_on_shutdown));

  gpio_config_t in = {
      .pin_bit_mask = (1ULL << ZV_HW_GPIO_ARM) | (1ULL << ZV_HW_GPIO_SYNC),
      .mode = GPIO_MODE_INPUT,
      .pull_down_en = GPIO_PULLDOWN_ENABLE, /* open switch / broken wire reads "not armed" */
  };
  ESP_ERROR_CHECK(gpio_config(&in));

  esp_err_t err = nvs_flash_init();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    ESP_ERROR_CHECK(nvs_flash_erase());
    err = nvs_flash_init();
  }
  ESP_ERROR_CHECK(err);

  s_queue = xQueueCreate(48, sizeof(msg_t));
  configASSERT(s_queue);
  const zv_app_io_t io = {.publish = io_publish, .now_us = io_now};
  zv_app_init(&s_app, &io);

  net_start(on_tc);
  xTaskCreatePinnedToCore(supervisor_task, "supervisor", 12288, NULL, 10, NULL, 1);
  xTaskCreatePinnedToCore(ds18b20_task, "ds18b20", 4096, NULL, 5, NULL, 1);
  xTaskCreatePinnedToCore(ina226_task, "ina226", 4096, NULL, 5, NULL, 1);
}
