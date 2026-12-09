#ifndef AH_POTENTIO_ESP32_H
#define AH_POTENTIO_ESP32_H

#include <driver/adc.h>

void init_potentio(int pin);
float read_potentio(int pin);

#endif
