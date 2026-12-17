#ifndef BALANCECAR_CONTROL_SNAPSHOT_INTERNAL_H
#define BALANCECAR_CONTROL_SNAPSHOT_INTERNAL_H

#include "control_state.h"

extern struct rt_semaphore control_sem;

extern volatile rt_uint32_t mpu_irq_count;
extern rt_tick_t control_interval_time;
extern rt_tick_t control_interval_time_max;
extern rt_tick_t control_interval_time_min;
extern rt_tick_t control_interval_time_sum;
extern rt_uint32_t control_interval_count;

extern command_snapshot_t command_snapshot;
extern battery_snapshot_t battery_snapshot;
extern control_status_snapshot_t status_snapshot;

#endif
