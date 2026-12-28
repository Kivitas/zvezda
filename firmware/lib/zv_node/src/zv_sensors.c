#include "zv_sensors.h"

#include <math.h>
#include <string.h>

uint8_t zv_crc8(const uint8_t *data, size_t len) {
  uint8_t crc = 0;
  for (size_t i = 0; i < len; i++) {
    uint8_t b = data[i];
    for (int k = 0; k < 8; k++) {
      uint8_t mix = (crc ^ b) & 1;
      crc >>= 1;
      if (mix) crc ^= 0x8C;
      b >>= 1;
    }
  }
  return crc;
}

float zv_ds18b20_temp(const uint8_t s[9]) {
  /* A bus stuck low reads all zeros, which has a valid CRC: byte 4 (config) is never 0. */
  if (s[4] == 0x00 || s[4] == 0xFF || zv_crc8(s, 8) != s[8]) return NAN;
  int16_t raw = (int16_t)(uint16_t)(s[0] | (s[1] << 8));
  float t = (float)raw / 16.0f;
  return (t < -55.0f || t > 125.0f) ? NAN : t;
}

float zv_probe_read(float (*read_once)(void *ctx), void *ctx, unsigned *failed) {
  float t = NAN;
  for (int attempt = 0; attempt < 2 && !isfinite(t); attempt++) {
    t = read_once(ctx);
    if (!isfinite(t)) (*failed)++;
  }
  return t;
}

void zv_ow_write_byte(const zv_onewire_t *ow, uint8_t byte) {
  for (int i = 0; i < 8; i++) ow->write_bit(ow->ctx, (byte >> i) & 1);
}

uint8_t zv_ow_read_byte(const zv_onewire_t *ow) {
  uint8_t v = 0;
  for (int i = 0; i < 8; i++) v |= (uint8_t)((ow->read_bit(ow->ctx) & 1) << i);
  return v;
}

int zv_ow_search(const zv_onewire_t *ow, uint8_t roms[][8], int max) {
  uint8_t rom[8] = {0};
  int found = 0, last_discrepancy = -1;
  for (int pass = 0; pass < 2 * max && found < max; pass++) {
    if (!ow->reset(ow->ctx)) break;
    zv_ow_write_byte(ow, 0xF0);
    int discrepancy = -1;
    for (int bit = 0; bit < 64; bit++) {
      int id = ow->read_bit(ow->ctx), cmp = ow->read_bit(ow->ctx);
      int dir;
      if (id && cmp) return found; /* no device answered */
      if (id != cmp) {
        dir = id;
      } else {
        dir = bit < last_discrepancy ? (rom[bit / 8] >> (bit % 8)) & 1 : bit == last_discrepancy;
        if (!dir) discrepancy = bit;
      }
      if (dir) rom[bit / 8] |= (uint8_t)(1 << (bit % 8));
      else rom[bit / 8] &= (uint8_t)~(1 << (bit % 8));
      ow->write_bit(ow->ctx, dir);
    }
    if (rom[0] != 0 && zv_crc8(rom, 7) == rom[7]) memcpy(roms[found++], rom, 8);
    last_discrepancy = discrepancy;
    if (discrepancy < 0) break;
  }
  return found;
}

float zv_ina226_bus_v(uint16_t raw) { return (float)raw * 1.25e-3f; }

float zv_ina226_current_a(int16_t shunt_raw, float shunt_ohm, float cal_gain) {
  return (float)shunt_raw * 2.5e-6f / shunt_ohm * cal_gain;
}

uint32_t zv_heater_duty(float power_w, float full_w, float max_w, uint32_t duty_full) {
  if (!isfinite(power_w) || power_w <= 0.0f || !isfinite(full_w) || full_w <= 0.0f) return 0;
  if (!isfinite(max_w) || max_w <= 0.0f) return 0;
  if (power_w > max_w) power_w = max_w;
  float frac = power_w / full_w;
  if (frac > 1.0f) frac = 1.0f;
  return (uint32_t)(frac * (float)duty_full); /* round down: never above the command */
}
