#include "driver/i2c_master.h"
#include "drivers.h"
#include "zv_hw_config.h"

#define REG_CONFIG 0x00
#define REG_SHUNT 0x01
#define REG_BUS 0x02
#define REG_MFR_ID 0xFE
/* 64 averages, 1.1 ms bus + shunt conversion, continuous: one result per ~140 ms,
 * which averages over ~140 periods of the 1 kHz heater PWM. */
#define CONFIG_VALUE 0x4727
#define TIMEOUT_MS 50

static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_dev[128];

bool ina226_bus_init(void) {
  i2c_master_bus_config_t cfg = {
      .i2c_port = -1,
      .sda_io_num = ZV_HW_GPIO_I2C_SDA,
      .scl_io_num = ZV_HW_GPIO_I2C_SCL,
      .clk_source = I2C_CLK_SRC_DEFAULT,
      .glitch_ignore_cnt = 7,
      .flags.enable_internal_pullup = true,
  };
  return i2c_new_master_bus(&cfg, &s_bus) == ESP_OK;
}

static bool read_reg(uint8_t address, uint8_t reg, uint16_t *value) {
  uint8_t buf[2];
  if (i2c_master_transmit_receive(s_dev[address], &reg, 1, buf, 2, TIMEOUT_MS) != ESP_OK)
    return false;
  *value = (uint16_t)((buf[0] << 8) | buf[1]);
  return true;
}

bool ina226_setup(uint8_t address) {
  if (!s_bus || address > 127) return false;
  if (!s_dev[address]) {
    i2c_device_config_t dev = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = address, .scl_speed_hz = 400000};
    if (i2c_master_bus_add_device(s_bus, &dev, &s_dev[address]) != ESP_OK) return false;
  }
  uint16_t id;
  const uint8_t cfg[3] = {REG_CONFIG, CONFIG_VALUE >> 8, CONFIG_VALUE & 0xFF};
  return read_reg(address, REG_MFR_ID, &id) && id == 0x5449 &&
         i2c_master_transmit(s_dev[address], cfg, sizeof cfg, TIMEOUT_MS) == ESP_OK;
}

bool ina226_read(uint8_t address, float shunt_ohm, float cal_gain, float *volts, float *amps) {
  uint16_t cfg, bus, shunt;
  if (address > 127 || !s_dev[address]) return false;
  /* a sensor that browned out is back at its reset config: treat as failed, then set up */
  if (!read_reg(address, REG_CONFIG, &cfg) || cfg != CONFIG_VALUE) return false;
  if (!read_reg(address, REG_BUS, &bus) || !read_reg(address, REG_SHUNT, &shunt)) return false;
  *volts = zv_ina226_bus_v(bus);
  *amps = zv_ina226_current_a((int16_t)shunt, shunt_ohm, cal_gain);
  return true;
}
