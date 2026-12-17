#include "balance_algorithm.h"
#include <math.h>
#include <string.h>

static float limit(float x, float low, float high)
{
    return x < low ? low : (x > high ? high : x);
}

void balance_algorithm_init(balance_algorithm_t *self)
{
    memset(self, 0, sizeof(*self));
}

void balance_controller_reset(balance_algorithm_t *self)
{
    self->speed_filtered = 0.0f;
    self->speed_integral = 0.0f;
    self->balance_pwm = 0.0f;
    self->speed_pwm = 0.0f;
    self->command_speed_mm_s = self->command_turn_pwm = 0.0f;
    self->target_speed_mm_s = self->target_turn_pwm = 0.0f;
    self->turn_pwm = 0;
    self->wheel_diff_filtered = 0.0f;
    self->wheel_sync_pwm = 0;
}

static int reject_attitude(balance_algorithm_t *self, balance_attitude_error_t error)
{
    self->last_error = error;
    self->attitude_valid = 0;
    if (!self->calibrated)
    {
        self->calibration_count = 0;
        self->calibration_sum = 0.0f;
    }
    return -1;
}

int balance_attitude_update(balance_algorithm_t *self, int ax, int ay, int az,
                            int gx, int gy, int gz, int left, int right, float dt)
{
    float norm2 = (float)ax * ax + (float)ay * ay + (float)az * az;
    float accel_angle, alpha, innovation;
    self->accel_trusted = 0;
    if (!isfinite(dt) || dt < 0.003f || dt > 0.007f)
        return reject_attitude(self, BALANCE_ATTITUDE_BAD_DT);
    if (norm2 < 100.0f)
        return reject_attitude(self, BALANCE_ATTITUDE_ACCEL_ZERO);
    if (gx >= 32760 || gx <= -32760 || gy >= 32760 || gy <= -32760 ||
        gz >= 32760 || gz <= -32760)
        return reject_attitude(self, BALANCE_ATTITUDE_GYRO_SATURATED);
    self->last_error = BALANCE_ATTITUDE_OK;
    self->accel_trusted = norm2 > 171798692.0f && norm2 < 386547057.0f;

    /* Same mounting/sign as Get_Angle(3) in the HAL reference, using float angles. */
    accel_angle = -atan2f((float)ay, (float)az) * 57.295779513f;
    if (!self->calibrated)
    {
        if (norm2 < 193944617.0f || norm2 > 355005891.0f ||
            gx < -82 || gx > 82 || gy < -82 || gy > 82 || gz < -82 || gz > 82 ||
            left < -2 || left > 2 || right < -2 || right > 2)
        {
            self->calibration_count = 0;
            self->calibration_sum = 0.0f;
            return 0;
        }
        if (self->calibration_count == 0)
        {
            self->calibration_min = self->calibration_max = accel_angle;
            self->calibration_sum_y = self->calibration_sum_z = 0.0f;
        }
        self->calibration_min = fminf(self->calibration_min, accel_angle);
        self->calibration_max = fmaxf(self->calibration_max, accel_angle);
        if (self->calibration_max - self->calibration_min > 1.0f)
        {
            self->calibration_count = 0;
            self->calibration_sum = 0.0f;
            return 0;
        }
        self->calibration_sum += gx;
        self->calibration_sum_y += gy;
        self->calibration_sum_z += gz;
        self->calibration_count++;
        if (self->calibration_count < BALANCE_CALIBRATION_COUNT) return 0;
        self->gyro_bias_raw = self->calibration_sum / self->calibration_count;
        self->gyro_bias_y_raw = self->calibration_sum_y / self->calibration_count;
        self->gyro_bias_z_raw = self->calibration_sum_z / self->calibration_count;
        self->angle_deg = accel_angle;
        self->calibrated = 1;
    }
    /* Acceleration magnitude is a gravity-confidence check, not a packet-validity
     * check. A short impact can exceed 2g while the gyro remains usable. */
    if (!self->accel_trusted)
    {
        self->accel_skipped_count++;
        if (self->accel_untrusted_us < BALANCE_ACCEL_GYRO_ONLY_MAX_US)
        {
            self->accel_untrusted_us += (unsigned int)(dt * 1000000.0f + 0.5f);
            if (self->accel_untrusted_us > BALANCE_ACCEL_GYRO_ONLY_MAX_US)
                self->accel_untrusted_us = BALANCE_ACCEL_GYRO_ONLY_MAX_US;
        }
        if (!self->attitude_valid ||
            self->accel_untrusted_us >= BALANCE_ACCEL_GYRO_ONLY_MAX_US)
            return reject_attitude(self, BALANCE_ATTITUDE_ACCEL_UNTRUSTED);
    }
    else self->accel_untrusted_us = 0;

    /* A rejected WAIT sample requires a trusted gravity vector before reseeding. */
    if (!self->attitude_valid) self->angle_deg = accel_angle;
    self->gyro_dps = -((float)gx - self->gyro_bias_raw) / BALANCE_GYRO_SCALE;
    self->angle_deg += self->gyro_dps * dt;
    /* 0.5 s complementary filter; avoid treating translational acceleration as gravity. */
    if (self->accel_trusted)
    {
        alpha = dt / (0.5f + dt);
        innovation = accel_angle - self->angle_deg;
        while (innovation > 180.0f) innovation -= 360.0f;
        while (innovation < -180.0f) innovation += 360.0f;
        self->angle_deg += alpha * innovation;
    }
    while (self->angle_deg > 180.0f) self->angle_deg -= 360.0f;
    while (self->angle_deg < -180.0f) self->angle_deg += 360.0f;
    if (!isfinite(self->angle_deg))
        return reject_attitude(self, BALANCE_ATTITUDE_NONFINITE);
    self->attitude_valid = 1;
    return 1;
}

void balance_controller_set_command(balance_algorithm_t *self, int speed_mm_s, int turn_pwm)
{
    self->command_speed_mm_s = limit((float)speed_mm_s,
        -BALANCE_REMOTE_SPEED_MAX, BALANCE_REMOTE_SPEED_MAX);
    self->command_turn_pwm = limit((float)turn_pwm,
        -BALANCE_REMOTE_TURN_PWM, BALANCE_REMOTE_TURN_PWM);
}

int balance_controller_update(balance_algorithm_t *self, int left, int right, float dt)
{
    float ratio = dt / BALANCE_PERIOD_S;
    float alpha = 1.0f - powf(0.84f, ratio);
    float error = -(float)(left + right) / ratio;
    float integral, pd, pwm, movement, integral_change;
    self->target_speed_mm_s += limit(self->command_speed_mm_s - self->target_speed_mm_s,
        -BALANCE_REMOTE_ACCEL_MM_S2 * dt, BALANCE_REMOTE_ACCEL_MM_S2 * dt);
    self->target_turn_pwm += limit(self->command_turn_pwm - self->target_turn_pwm,
        -BALANCE_REMOTE_TURN_SLEW * dt, BALANCE_REMOTE_TURN_SLEW * dt);
    /* HAL Velocity(): add the requested two-wheel counts to the position integral.
     * Keep measured-speed P damping intact; mm/s is normalized to the 5 ms base. */
    movement = 2.0f * self->target_speed_mm_s * BALANCE_COUNTS_PER_MM * BALANCE_PERIOD_S;
    self->speed_filtered += alpha * (error - self->speed_filtered);
    integral_change = (self->speed_filtered + movement) * ratio;
    integral = limit(self->speed_integral + integral_change,
                     -BALANCE_INTEGRAL_LIMIT, BALANCE_INTEGRAL_LIMIT);
    pd = BALANCE_KP * (self->angle_deg - BALANCE_MIDDLE_DEG) +
         BALANCE_KD_RAW * self->gyro_dps * BALANCE_GYRO_SCALE;
    pwm = pd - BALANCE_SPEED_KP * self->speed_filtered - BALANCE_SPEED_KI * integral;
    /* Conditional integration: do not wind up further into output saturation. */
    if (!((pwm > BALANCE_PWM_LIMIT && integral_change < 0.0f) ||
          (pwm < -BALANCE_PWM_LIMIT && integral_change > 0.0f)))
        self->speed_integral = integral;
    self->balance_pwm = pd;
    self->speed_pwm = -BALANCE_SPEED_KP * self->speed_filtered -
                      BALANCE_SPEED_KI * self->speed_integral;
    pwm = self->balance_pwm + self->speed_pwm;
    return (int)limit(pwm, -BALANCE_PWM_LIMIT, BALANCE_PWM_LIMIT);
}

int balance_wheel_sync_update(balance_algorithm_t *self, int left, int right,
                              float dt, int common_pwm)
{
    float ratio = dt / BALANCE_PERIOD_S;
    float difference = ((float)left - (float)right) / ratio;
    float alpha = dt / (BALANCE_WHEEL_SYNC_TAU_S + dt);
    float headroom = BALANCE_PWM_LIMIT - fabsf((float)common_pwm);
    float bound = limit(headroom, 0.0f, BALANCE_WHEEL_SYNC_LIMIT);
    self->wheel_diff_filtered += alpha * (difference - self->wheel_diff_filtered);
    /* Encoder and motor signs are both forward-positive in the HAL convention.
     * A faster left wheel needs less left PWM and more right PWM, in reverse too.
     * Symmetric headroom preserves the already-limited balance/zero-speed output. */
    self->wheel_sync_pwm = (int)limit(BALANCE_WHEEL_SYNC_KP * self->wheel_diff_filtered,
                                     -bound, bound);
    return self->wheel_sync_pwm;
}

void balance_motor_mix(balance_algorithm_t *self, int left, int right, float dt,
                        int common_pwm, int *pwm_left, int *pwm_right)
{
    if (fabsf(self->target_turn_pwm) >= 0.5f)
    {
        float headroom = limit(BALANCE_PWM_LIMIT - fabsf((float)common_pwm),
                                0.0f, BALANCE_REMOTE_TURN_PWM);
        /* Intentional rotation must not fight the zero-wheel-difference loop. */
        self->wheel_diff_filtered = 0.0f;
        self->wheel_sync_pwm = 0;
        self->turn_pwm = (int)limit(self->target_turn_pwm, -headroom, headroom);
    }
    else
    {
        self->turn_pwm = 0;
        balance_wheel_sync_update(self, left, right, dt, common_pwm);
    }
    *pwm_left = common_pwm + self->turn_pwm - self->wheel_sync_pwm;
    *pwm_right = common_pwm - self->turn_pwm + self->wheel_sync_pwm;
}
