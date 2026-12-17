#ifndef BALANCE_CONFIG_H
#define BALANCE_CONFIG_H

/* B585 standing control; PWM counts, degrees and raw +/-2000 dps. */
#define BALANCE_PERIOD_S          0.005f
#define BALANCE_MIDDLE_DEG        2.0f
#define BALANCE_KP                270.0f
#define BALANCE_KD_RAW            1.50f
#define BALANCE_SPEED_KP          4.5f
#define BALANCE_SPEED_KI          0.012f
/* Zero wheel-speed difference; bounded differential PWM, no heading integral. */
#define BALANCE_WHEEL_SYNC_KP     2.0f
#define BALANCE_WHEEL_SYNC_TAU_S  0.05f
#define BALANCE_WHEEL_SYNC_LIMIT  250
/* HAL wheel geometry: quadrature x4, reduction 30, encoder 500, tyre 67 mm. */
#define BALANCE_COUNTS_PER_MM     (60000.0f / (3.141592654f * 67.0f))
#define BALANCE_REMOTE_SPEED_MIN  50
#define BALANCE_REMOTE_SPEED_DEFAULT 100
#define BALANCE_REMOTE_SPEED_MAX  200
#define BALANCE_REMOTE_SPEED_STEP 50
#define BALANCE_REMOTE_ACCEL_MM_S2 150.0f
#define BALANCE_REMOTE_TURN_PWM   300
#define BALANCE_REMOTE_TURN_SLEW  1500.0f
#define BALANCE_COMMAND_TIMEOUT_MS 500u
#define BALANCE_PWM_PERIOD        7200
#define BALANCE_PWM_CARRIER_HZ    10000u
#define BALANCE_PWM_LIMIT         6900
#define BALANCE_INTEGRAL_LIMIT    200000.0f
#define BALANCE_GYRO_SCALE        16.4f
/* Maximum continuous gyro-only propagation while acceleration is disturbed. */
#define BALANCE_ACCEL_GYRO_ONLY_MAX_US 100000u
#define BALANCE_CALIBRATION_COUNT 400u
#define BALANCE_ARM_COUNT         100u
#define BALANCE_ARM_ANGLE_DEG     5.0f
#define BALANCE_FALL_ANGLE_DEG    40.0f
#define BALANCE_BATTERY_MIN_CV    1000u
#define BALANCE_BATTERY_AGE_MS    1500u
#define BALANCE_OUTPUT_LEASE_MS   15u
#define BALANCE_NOTIFY_TIMEOUT_MS 15u

#endif
