#include <rtthread.h>
#include <rtdevice.h>
#include <board.h>
#include <math.h>
#include "control_task.h"
#include "balance_config.h"

void control_task_log_status(void)
{
    control_status_snapshot_t s;
    battery_snapshot_t b;
    rt_tick_t now;
    control_task_get_status(&s);
    control_task_get_battery(&b);
    now = rt_tick_get();
    rt_kprintf("state=%u (0=INIT 1=WAIT 2=RUN 3=FAULT) fault=%u\n",
               s.state, (unsigned int)s.fault_code);
    rt_kprintf("calibrated=%d samples=%u/400 arm=%u/100 PC13=%d (HIGH=STOP)\n",
               s.calibrated, (unsigned int)s.calibration_count,
               (unsigned int)s.arm_count, rt_pin_read(GET_PIN(C, 13)));
    rt_kprintf("angle_cdeg=%d gyro_cdeg_s=%d bias_raw_x100=%d pwm=%d,%d loop_us=%u\n",
               (int)(s.angle_deg * 100), (int)(s.gyro_dps * 100),
               (int)(s.gyro_bias_raw * 100), s.pwm_left, s.pwm_right,
               (unsigned int)s.loop_us);
    rt_kprintf("PD_pwm=%d speed_PI_pwm=%d speed_filtered=%d speed_integral=%d Kd_raw_x100=%d Ki_x10000=%d speed_Kp_x100=%d\n",
               (int)s.balance_pwm, (int)s.speed_pwm,
               (int)s.speed_filtered, (int)s.speed_integral,
               (int)(BALANCE_KD_RAW * 100.0f),
               (int)(BALANCE_SPEED_KI * 10000.0f + 0.5f),
               (int)(BALANCE_SPEED_KP * 100.0f + 0.5f));
    rt_kprintf("encoder=%d,%d speed_mm_s=%d,%d notify=%u coalesced=%u\n",
               s.encoder_left_delta, s.encoder_right_delta,
               (int)s.encoder_left_speed_mm_s, (int)s.encoder_right_speed_mm_s,
               (unsigned int)s.notify_count, (unsigned int)s.coalesced_count);
    rt_kprintf("wheel_diff_filtered=%d sync_pwm=%d sync_limit=%d (left=common-sync right=common+sync)\n",
               (int)s.wheel_diff_filtered, (int)s.wheel_sync_pwm,
               BALANCE_WHEEL_SYNC_LIMIT);
    rt_kprintf("battery_cV=%u valid=%d age_ms=%u MPU_valid=%d\n",
               b.voltage_cvolt, b.valid,
               (unsigned int)((now - b.update_tick) * 1000 / RT_TICK_PER_SECOND),
               s.mpu_valid);
    rt_kprintf("remote_valid=%d age_ms=%u speed_cmd_mm_s=%d speed_target_mm_s=%d turn_cmd=%d turn_pwm=%d\n",
               s.remote_valid, (unsigned int)s.command_age_ms, s.remote_speed_mm_s,
               (int)s.target_speed_mm_s, s.remote_turn_pwm, s.turn_pwm);
    rt_kprintf("attitude_valid=%d attitude_error=%u rejected=%u dt_us=%u sample_age_ms=%u\n",
               s.attitude_valid, (unsigned int)s.attitude_error,
               (unsigned int)s.attitude_rejected_count, (unsigned int)s.sample_interval_us,
               (unsigned int)((now - s.mpu_tick) * 1000 / RT_TICK_PER_SECOND));
    rt_kprintf("raw accel=%d,%d,%d gyro=%d,%d,%d norm_mg=%d\n",
               s.mpu_accel_x, s.mpu_accel_y, s.mpu_accel_z,
               s.mpu_gyro_x, s.mpu_gyro_y, s.mpu_gyro_z,
               (int)(sqrtf((float)s.mpu_accel_x * s.mpu_accel_x +
                           (float)s.mpu_accel_y * s.mpu_accel_y +
                           (float)s.mpu_accel_z * s.mpu_accel_z) * (1000.0f / 16384.0f)));
    rt_kprintf("accel_trusted=%d gyro_only_us=%u accel_skipped=%u\n",
               s.accel_trusted, (unsigned int)s.accel_untrusted_us,
               (unsigned int)s.accel_skipped_count);
    if (s.attitude_error)
        rt_kprintf("attitude_error: 1=dt 2=accel_zero 3=accel_untrusted 4=gyro_saturated 5=nonfinite\n");
}
MSH_CMD_EXPORT(control_task_log_status, show balance state and latched fault);
