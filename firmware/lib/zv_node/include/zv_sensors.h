/* Portable sensor/actuator arithmetic (no hardware access): DS18B20, 1-Wire, INA226, PWM. */
#ifndef ZV_SENSORS_H
#define ZV_SENSORS_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Dallas/Maxim CRC-8 (x^8+x^5+x^4+1, reflected). */
uint8_t zv_crc8(const uint8_t *data, size_t len);

/* Temperature from a 9-byte DS18B20 scratchpad at 12-bit resolution.
 * Returns NaN on CRC error, floating/shorted bus, or a value outside -55..125 degC. */
float zv_ds18b20_temp(const uint8_t scratch[9]);

/* One probe read with a single retry. read_once returns NaN on failure; every failed
 * attempt is added to *failed. */
float zv_probe_read(float (*read_once)(void *ctx), void *ctx, unsigned *failed);

/* 1-Wire bus primitives, supplied by the driver (or a test double). */
typedef struct {
  bool (*reset)(void *ctx); /* true if a presence pulse was seen */
  void (*write_bit)(void *ctx, int bit);
  int (*read_bit)(void *ctx);
  void *ctx;
} zv_onewire_t;

void zv_ow_write_byte(const zv_onewire_t *ow, uint8_t byte);
uint8_t zv_ow_read_byte(const zv_onewire_t *ow);
/* Search ROM: fills up to max ROM codes, returns how many valid ones were found. */
int zv_ow_search(const zv_onewire_t *ow, uint8_t roms[][8], int max);

/* INA226 raw registers to engineering units (bus LSB 1.25 mV, shunt LSB 2.5 uV). */
float zv_ina226_bus_v(uint16_t raw);
float zv_ina226_current_a(int16_t shunt_raw, float shunt_ohm, float cal_gain);

/* PWM duty for a commanded power. Non-finite or <= 0 gives 0; never exceeds max_w. */
uint32_t zv_heater_duty(float power_w, float full_w, float max_w, uint32_t duty_full);

#endif
