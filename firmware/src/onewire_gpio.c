/* Bit-banged 1-Wire on one open-drain GPIO (external 4.7 kOhm pull-up, powered sensors). */
#include "driver/gpio.h"
#include "drivers.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "zv_hw_config.h"

#define PIN ((gpio_num_t)ZV_HW_GPIO_ONEWIRE)
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static bool ow_reset(void *ctx) {
  (void)ctx;
  gpio_set_level(PIN, 0);
  esp_rom_delay_us(480);
  portENTER_CRITICAL(&s_mux);
  gpio_set_level(PIN, 1);
  esp_rom_delay_us(70);
  bool presence = gpio_get_level(PIN) == 0;
  portEXIT_CRITICAL(&s_mux);
  esp_rom_delay_us(410);
  return presence && gpio_get_level(PIN) == 1; /* still low = shorted bus */
}

static void ow_write_bit(void *ctx, int bit) {
  (void)ctx;
  portENTER_CRITICAL(&s_mux);
  gpio_set_level(PIN, 0);
  esp_rom_delay_us(bit ? 6 : 60);
  gpio_set_level(PIN, 1);
  esp_rom_delay_us(bit ? 64 : 10);
  portEXIT_CRITICAL(&s_mux);
}

static int ow_read_bit(void *ctx) {
  (void)ctx;
  portENTER_CRITICAL(&s_mux);
  gpio_set_level(PIN, 0);
  esp_rom_delay_us(6);
  gpio_set_level(PIN, 1);
  esp_rom_delay_us(9);
  int v = gpio_get_level(PIN);
  esp_rom_delay_us(55);
  portEXIT_CRITICAL(&s_mux);
  return v;
}

void onewire_gpio_init(zv_onewire_t *ow) {
  gpio_config_t io = {
      .pin_bit_mask = 1ULL << PIN,
      .mode = GPIO_MODE_INPUT_OUTPUT_OD,
      .pull_up_en = GPIO_PULLUP_DISABLE,
  };
  gpio_set_level(PIN, 1);
  gpio_config(&io);
  *ow = (zv_onewire_t){.reset = ow_reset, .write_bit = ow_write_bit, .read_bit = ow_read_bit};
}
