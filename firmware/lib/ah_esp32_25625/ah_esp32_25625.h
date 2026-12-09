#ifndef AH_ESP32_25625_H
#define AH_ESP32_25625_H

#include <ah_dji_bus.h>
#include <ah_dji_motor.h>
#include <ah_dji_table.h>

struct mcp2515_pins {
    int cs;
    int sck;
    int miso;
    int mosi;
    int int_pin;
    int reset;
};

int init_can(int esp32_id, const struct mcp2515_pins *pins, struct dji_motor **motors);

#endif
