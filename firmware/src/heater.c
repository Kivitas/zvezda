#include "driver/gpio.h"
#include "driver/ledc.h"
#include "drivers.h"
#include "esp_err.h"
#include "zv_hw_config.h"

#define DUTY_BITS LEDC_TIMER_10_BIT
#define DUTY_FULL (1u << 10)

void heater_init(void) {
  ledc_timer_config_t timer = {
      .speed_mode = LEDC_LOW_SPEED_MODE,
      .duty_resolution = DUTY_BITS,
      .timer_num = LEDC_TIMER_0,
      .freq_hz = ZV_HW_HEATER_PWM_HZ,
      .clk_cfg = LEDC_AUTO_CLK,
  };
  ledc_channel_config_t channel = {
      .gpio_num = ZV_HW_GPIO_HEATER_PWM,
      .speed_mode = LEDC_LOW_SPEED_MODE,
      .channel = LEDC_CHANNEL_0,
      .timer_sel = LEDC_TIMER_0,
      .duty = 0,
  };
  ESP_ERROR_CHECK(ledc_timer_config(&timer));
  ESP_ERROR_CHECK(ledc_channel_config(&channel));
}

void heater_set_w(float power_w) {
  static uint32_t last = 0;
  uint32_t duty = zv_heater_duty(power_w, ZV_HW_HEATER_FULL_W, ZV_HW_HEATER_MAX_W, DUTY_FULL);
  if (duty == last) return;
  ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
  ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
  last = duty;
}
