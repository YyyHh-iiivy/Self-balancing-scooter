#ifndef BALANCECAR_CONTROL_STATE_H
#define BALANCECAR_CONTROL_STATE_H
#include <rtthread.h>

#define CONTROL_FAULT_NONE             0u
#define CONTROL_FAULT_COMMAND_EXPIRED  1u /* Reserved; command timeout is neutralized, not faulted. */
#define CONTROL_FAULT_BATTERY_EXPIRED  2u
#define CONTROL_FAULT_ENCODER_READ     3u
#define CONTROL_FAULT_MPU_READ         4u
#define CONTROL_FAULT_NOTIFY_COALESCED 5u
#define CONTROL_FAULT_BATTERY_LOW      6u
#define CONTROL_FAULT_NOTIFY_TIMEOUT   7u
#define CONTROL_FAULT_TIMING           8u
#define CONTROL_FAULT_ATTITUDE         9u
#define CONTROL_FAULT_FALL             10u
#define CONTROL_FAULT_OUTPUT_TIMEOUT   11u
#define CONTROL_FAULT_RUNAWAY          12u
#define CONTROL_FAULT_MOTOR            13u

typedef enum
{
    CONTROL_STATE_INIT = 0,
    CONTROL_STATE_WAIT,
    CONTROL_STATE_RUN,
    CONTROL_STATE_FAULT
} control_state_t;

typedef struct
{
    rt_int8_t direction; /* -1=back, 0=stationary, +1=forward. */
    rt_int16_t target_speed; /* nonnegative mm/s, magnitude before direction. */
    rt_int16_t turn; /* differential PWM, right-positive, left adds/right subtracts. */
    rt_tick_t update_tick;
    rt_bool_t valid;
} command_snapshot_t;

typedef struct
{
    rt_uint16_t voltage_cvolt;
    rt_tick_t update_tick;
    rt_bool_t valid;
} battery_snapshot_t;

typedef struct
{
    control_state_t state;
    rt_uint32_t fault_code;
    rt_tick_t last_notify_tick;
    rt_uint32_t notify_count;
    rt_uint32_t coalesced_count;

    rt_int16_t encoder_left_delta;
    rt_int16_t encoder_right_delta;
    rt_tick_t encoder_tick;
    rt_bool_t encoder_valid;

    float encoder_left_speed_mm_s;
    float encoder_right_speed_mm_s;
    rt_bool_t encoder_speed_valid;

    rt_int16_t mpu_accel_x;
    rt_int16_t mpu_accel_y;
    rt_int16_t mpu_accel_z;
    rt_int16_t mpu_temperature;
    rt_int16_t mpu_gyro_x;
    rt_int16_t mpu_gyro_y;
    rt_int16_t mpu_gyro_z;
    rt_tick_t mpu_tick;
    rt_tick_t mpu_elapsed_ticks;
    rt_bool_t mpu_valid;
    float angle_deg;
    float gyro_dps;
    float gyro_bias_raw;
    float gyro_bias_y_raw, gyro_bias_z_raw; /* calibrated offsets for OLED observer */
    rt_uint32_t calibration_count;
    rt_bool_t calibrated;
    rt_uint32_t arm_count;
    rt_int16_t pwm_left;
    rt_int16_t pwm_right;
    rt_uint32_t loop_us;
    rt_uint32_t sample_interval_us;
    rt_bool_t attitude_valid;
    rt_uint32_t attitude_error; /* balance_attitude_error_t for this sample. */
    rt_uint32_t attitude_rejected_count;
    rt_bool_t accel_trusted;
    rt_uint32_t accel_untrusted_us;
    rt_uint32_t accel_skipped_count;
    float balance_pwm;
    float speed_pwm;
    float speed_filtered;
    float speed_integral;
    float wheel_diff_filtered; /* left minus right, counts per nominal 5 ms. */
    rt_int16_t wheel_sync_pwm; /* left subtracts, right adds this correction. */
    rt_bool_t remote_valid;
    rt_tick_t run_tick; /* commands received before the latest RUN entry are ignored. */
    rt_uint32_t command_age_ms;
    rt_int16_t remote_speed_mm_s; /* requested signed speed; zero on expiry. */
    rt_int16_t remote_turn_pwm; /* requested turn; zero on expiry. */
    float target_speed_mm_s; /* slewed target used by the speed integral. */
    rt_int16_t turn_pwm; /* applied differential turn after balance headroom. */
} control_status_snapshot_t;


#endif

