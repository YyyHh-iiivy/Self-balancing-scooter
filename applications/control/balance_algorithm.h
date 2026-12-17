#ifndef BALANCE_ALGORITHM_H
#define BALANCE_ALGORITHM_H

#include "balance_config.h"

typedef enum
{
    BALANCE_ATTITUDE_OK = 0,
    BALANCE_ATTITUDE_BAD_DT,
    BALANCE_ATTITUDE_ACCEL_ZERO,
    BALANCE_ATTITUDE_ACCEL_UNTRUSTED,
    BALANCE_ATTITUDE_GYRO_SATURATED,
    BALANCE_ATTITUDE_NONFINITE
} balance_attitude_error_t;

typedef struct
{
    float angle_deg, gyro_dps, gyro_bias_raw;
    float calibration_sum, calibration_min, calibration_max;
    float calibration_sum_y, calibration_sum_z;
    float gyro_bias_y_raw, gyro_bias_z_raw; /* display attitude only */
    float speed_filtered, speed_integral;
    float balance_pwm, speed_pwm;
    float command_speed_mm_s, command_turn_pwm;
    float target_speed_mm_s, target_turn_pwm;
    int turn_pwm; /* applied right-positive differential PWM. */
    float wheel_diff_filtered;
    int wheel_sync_pwm; /* left = common - correction, right = common + correction. */
    unsigned int calibration_count;
    int calibrated;
    int attitude_valid;
    int accel_trusted;
    unsigned int accel_untrusted_us;
    unsigned int accel_skipped_count;
    balance_attitude_error_t last_error;
} balance_algorithm_t;

void balance_algorithm_init(balance_algorithm_t *self);
/* ax/ay/az: +/-2g, gx: +/-2000 dps; wheel counts use forward-positive signs.
 * Returns -1 for invalid data, 0 while calibrating, 1 for a valid attitude. */
int balance_attitude_update(balance_algorithm_t *self, int ax, int ay, int az,
                            int gx, int gy, int gz, int left, int right, float dt);
void balance_controller_reset(balance_algorithm_t *self);
/* Targets are limited here; only the control thread calls these in RUN. */
void balance_controller_set_command(balance_algorithm_t *self, int speed_mm_s, int turn_pwm);
/* Result is common PWM in the HAL reference convention. No command means zero speed. */
int balance_controller_update(balance_algorithm_t *self, int left, int right, float dt);
/* RUN only. Preserves common PWM and reserves balance output at saturation. */
int balance_wheel_sync_update(balance_algorithm_t *self, int left, int right,
                              float dt, int common_pwm);
/* Applies commanded turn or zero-difference correction, retaining common balance PWM. */
void balance_motor_mix(balance_algorithm_t *self, int left, int right, float dt,
                        int common_pwm, int *pwm_left, int *pwm_right);

#endif
