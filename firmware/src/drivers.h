/* Thin ESP-IDF drivers. All logic worth testing lives in lib/. */
#ifndef ZV_DRIVERS_H
#define ZV_DRIVERS_H
#include <stdbool.h>
#include <stdint.h>

#include "zv_sensors.h"

void heater_init(void);              /* PWM output, duty 0 */
void heater_set_w(float power_w);    /* clamps to the configured maximum */

void onewire_gpio_init(zv_onewire_t *ow);

bool ina226_bus_init(void);
bool ina226_setup(uint8_t address);  /* checks the manufacturer ID, writes the config */
bool ina226_read(uint8_t address, float shunt_ohm, float cal_gain, float *volts, float *amps);

#endif
