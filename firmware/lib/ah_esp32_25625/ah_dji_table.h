#ifndef AH_DJI_TABLE_H
#define AH_DJI_TABLE_H

#include <stdint.h>

#include <ah_control_table.h>
#include <ah_dji_motor.h>

#define DJI_PC_MOTOR_COUNT 4

int dji_read_target(const uint8_t *data, int dlc, int32_t *target);
int dji_write_to_control_table(struct dji_motor *m, uint8_t table_addr, int32_t data);
int32_t dji_read_current_data(struct dji_motor *m, uint8_t table_addr);
int dji_handle_pc_frame(uint32_t can_id, const uint8_t *data, int dlc, struct dji_motor **motors,
                        uint32_t *reply_id, int32_t *reply_value);

#endif
