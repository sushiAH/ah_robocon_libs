#ifndef AH_DJI_BUS_H
#define AH_DJI_BUS_H

#include <ah_dji_motor.h>

int dji_bus_init(int tx_pin, int rx_pin);
int dji_bus_add_motor(struct dji_motor *m);

#endif
