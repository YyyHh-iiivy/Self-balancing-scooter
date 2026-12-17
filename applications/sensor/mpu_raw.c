#include <rtthread.h>
#include "../control/control_task.h"

/* Diagnostics read the published sample; only control owns the live IMU bus. */
static void mpu_raw(int argc, char **argv)
{
    control_status_snapshot_t s;
    (void)argc;
    (void)argv;
    control_task_get_status(&s);
    rt_kprintf("MPU valid=%d age_ms=%u accel=%d,%d,%d gyro=%d,%d,%d\n",
               s.mpu_valid,
               (unsigned int)((rt_tick_get() - s.mpu_tick) * 1000 / RT_TICK_PER_SECOND),
               s.mpu_accel_x, s.mpu_accel_y, s.mpu_accel_z,
               s.mpu_gyro_x, s.mpu_gyro_y, s.mpu_gyro_z);
}
MSH_CMD_EXPORT(mpu_raw, show latest control MPU sample);
