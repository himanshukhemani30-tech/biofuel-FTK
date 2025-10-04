#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "driver/gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

// Initialize single DS18B20 on given GPIO (requires external 4.7k pull-up to 3.3V).
bool ds18b20_init(gpio_num_t pin);

// One-shot read: temperature in centi-deg C (e.g., 2534 => 25.34°C).
bool ds18b20_read_centi(int32_t *out_centi);

#ifdef __cplusplus
}
#endif