#ifndef BALANCECAR_CONTROL_TASK_H
#define BALANCECAR_CONTROL_TASK_H

#include <rtthread.h>
#include "control_state.h"

rt_err_t control_task_init(void);
rt_err_t control_task_start(void);
void control_task_log_status(void);

void control_task_get_status(control_status_snapshot_t *out);
void control_task_get_command(command_snapshot_t *out);
void control_task_get_battery(battery_snapshot_t *out);

/* now 必须在复制快照后取得；检查期间只读取该局部副本。 */
rt_bool_t control_command_is_valid(const command_snapshot_t *snapshot,
                                 rt_tick_t now, rt_tick_t timeout);
rt_bool_t control_battery_is_valid(const battery_snapshot_t *snapshot,
                                 rt_tick_t now, rt_tick_t timeout);

rt_err_t control_task_publish_command(rt_int8_t direction,
                                       rt_int16_t target_speed,
                                       rt_int16_t turn);
/* Bluetooth supplies the receive timestamp, so delayed queue reads cannot renew a command. */
rt_err_t control_task_publish_command_at(rt_int8_t direction, rt_int16_t target_speed,
                                         rt_int16_t turn, rt_tick_t received_tick);

rt_err_t control_task_publish_battery(rt_uint16_t voltage_cvolt);

/* Publish (0, 0, 0) for an explicit stop. Invalidation clears fields and valid. */
void control_task_invalidate_command(void);
void control_task_invalidate_battery(void);

#endif

