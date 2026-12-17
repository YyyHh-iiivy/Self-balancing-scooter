#include <rtthread.h>
#include <rtdevice.h>
#include <rthw.h>
#include <board.h>
#include <math.h>
#include <stdlib.h>
#include "control_task.h"
#include "control_snapshot_internal.h"
#include "balance_algorithm.h"
#include "../safety/safety.h"
#include "../app/encoder.h"
#include "../sensor/mpu6050.h"

struct rt_semaphore control_sem;
volatile rt_uint32_t mpu_irq_count;
rt_tick_t control_interval_time, control_interval_time_max, control_interval_time_min;
rt_tick_t control_interval_time_sum;
rt_uint32_t control_interval_count;
static volatile rt_uint32_t irq_cycles;
static volatile rt_tick_t irq_tick;
static rt_thread_t control_tid;
static rt_bool_t control_initialized;
static balance_algorithm_t algorithm;

static void control_task_notify_from_isr_callback(void *args)
{
    (void)args;
    irq_cycles = DWT->CYCCNT;
    irq_tick = rt_tick_get();
    mpu_irq_count++;
    rt_sem_release(&control_sem);
}

static void publish_status(const control_status_snapshot_t *s)
{
    rt_base_t level = rt_hw_interrupt_disable();
    status_snapshot = *s;
    rt_hw_interrupt_enable(level);
}

static void enter_fault(control_status_snapshot_t *s, rt_uint32_t fault)
{
    safety_request_fault(fault);
    s->fault_code = safety_get_fault();
    s->state = CONTROL_STATE_FAULT;
    s->pwm_left = s->pwm_right = 0;
    s->arm_count = 0;
    s->balance_pwm = s->speed_pwm = s->speed_filtered = s->speed_integral = 0.0f;
    s->wheel_diff_filtered = 0.0f;
    s->wheel_sync_pwm = 0;
    s->remote_valid = RT_FALSE;
    s->run_tick = 0;
    s->command_age_ms = 0;
    s->remote_speed_mm_s = s->remote_turn_pwm = s->turn_pwm = 0;
    s->target_speed_mm_s = 0.0f;
    control_task_invalidate_command();
    balance_controller_reset(&algorithm);
    publish_status(s);
    rt_kprintf("BalanceCar2 FAULT=%u attitude_error=%u; motors OFF.\n",
               (unsigned int)s->fault_code, (unsigned int)s->attitude_error);
}

static void enter_wait(control_status_snapshot_t *s)
{
    safety_motor_disable();
    s->state = CONTROL_STATE_WAIT;
    s->pwm_left = s->pwm_right = 0;
    s->arm_count = 0;
    s->balance_pwm = s->speed_pwm = s->speed_filtered = s->speed_integral = 0.0f;
    s->wheel_diff_filtered = 0.0f;
    s->wheel_sync_pwm = 0;
    s->remote_valid = RT_FALSE;
    s->run_tick = 0;
    s->command_age_ms = 0;
    s->remote_speed_mm_s = s->remote_turn_pwm = s->turn_pwm = 0;
    s->target_speed_mm_s = 0.0f;
    control_task_invalidate_command();
    balance_controller_reset(&algorithm);
}

static void control_thread_entry(void *parameter)
{
    control_status_snapshot_t s = {0};
    rt_uint32_t previous_cycles = 0, previous_count = 0;
    unsigned int runaway_count = 0, saturated_count = 0;
    rt_bool_t have_previous = RT_FALSE;
    (void)parameter;
    s.state = CONTROL_STATE_WAIT;
    publish_status(&s);
    while (1)
    {
        rt_uint32_t cycles, count, elapsed_cycles;
        rt_tick_t notify_tick, elapsed;
        rt_base_t level;
        mpu6050_raw_data_t raw;
        encoder_delta_t delta;
        encoder_speed_t speed = {0};
        battery_snapshot_t battery;
        command_snapshot_t command;
        float dt = BALANCE_PERIOD_S;
        int attitude, pwm, pwm_left, pwm_right;
        rt_err_t err;
        if (rt_sem_take(&control_sem, rt_tick_from_millisecond(BALANCE_NOTIFY_TIMEOUT_MS)) != RT_EOK)
        {
            if (s.state != CONTROL_STATE_FAULT)
                enter_fault(&s, CONTROL_FAULT_NOTIFY_TIMEOUT);
            continue;
        }
        level = rt_hw_interrupt_disable();
        cycles = irq_cycles;
        notify_tick = irq_tick;
        count = mpu_irq_count;
        while (rt_sem_take(&control_sem, RT_WAITING_NO) == RT_EOK) { }
        rt_hw_interrupt_enable(level);
        s.notify_count++;
        s.last_notify_tick = notify_tick;
        if (s.state == CONTROL_STATE_FAULT) continue;
        if (safety_fault_active())
        {
            enter_fault(&s, safety_get_fault());
            continue;
        }
        if (count - previous_count != 1u)
        {
            s.coalesced_count += count - previous_count - 1u;
            enter_fault(&s, CONTROL_FAULT_NOTIFY_COALESCED);
            continue;
        }
        previous_count = count;
        if (have_previous)
        {
            dt = (float)(rt_uint32_t)(cycles - previous_cycles) / SystemCoreClock;
            control_interval_time = notify_tick - s.encoder_tick;
            control_interval_time_sum += control_interval_time;
            if (!control_interval_count || control_interval_time < control_interval_time_min)
                control_interval_time_min = control_interval_time;
            if (control_interval_time > control_interval_time_max)
                control_interval_time_max = control_interval_time;
            control_interval_count++;
        }
        previous_cycles = cycles;
        have_previous = RT_TRUE;
        s.sample_interval_us = (rt_uint32_t)(dt * 1000000.0f);
        if (dt < 0.003f || dt > 0.007f)
        {
            enter_fault(&s, CONTROL_FAULT_TIMING);
            continue;
        }
        err = encoder_read(&delta);
        s.encoder_valid = err == RT_EOK;
        if (err != RT_EOK)
        {
            enter_fault(&s, CONTROL_FAULT_ENCODER_READ);
            continue;
        }
        s.encoder_tick = notify_tick;
        s.encoder_left_delta = delta.left_delta;
        s.encoder_right_delta = delta.right_delta;
        s.encoder_speed_valid = encoder_calculate_speed(&delta,
            rt_tick_from_millisecond(5), &speed) == RT_EOK;
        s.encoder_left_speed_mm_s = speed.left_mm_s * BALANCE_PERIOD_S / dt;
        s.encoder_right_speed_mm_s = speed.right_mm_s * BALANCE_PERIOD_S / dt;
        err = mpu6050_read_raw(&raw, &elapsed);
        s.mpu_elapsed_ticks = elapsed;
        s.mpu_valid = err == RT_EOK;
        if (err != RT_EOK)
        {
            enter_fault(&s, CONTROL_FAULT_MPU_READ);
            continue;
        }
        s.mpu_tick = rt_tick_get();
        s.mpu_accel_x = raw.accel_x;
        s.mpu_accel_y = raw.accel_y;
        s.mpu_accel_z = raw.accel_z;
        s.mpu_temperature = raw.temperature;
        s.mpu_gyro_x = raw.gyro_x;
        s.mpu_gyro_y = raw.gyro_y;
        s.mpu_gyro_z = raw.gyro_z;
        attitude = balance_attitude_update(&algorithm, raw.accel_x, raw.accel_y,
            raw.accel_z, raw.gyro_x, raw.gyro_y, raw.gyro_z,
            delta.left_delta, delta.right_delta, dt);
        s.angle_deg = algorithm.angle_deg;
        s.gyro_dps = algorithm.gyro_dps;
        s.gyro_bias_raw = algorithm.gyro_bias_raw;
        s.gyro_bias_y_raw = algorithm.gyro_bias_y_raw;
        s.gyro_bias_z_raw = algorithm.gyro_bias_z_raw;
        s.calibration_count = algorithm.calibration_count;
        s.calibrated = algorithm.calibrated;
        s.attitude_valid = algorithm.attitude_valid;
        s.attitude_error = algorithm.last_error;
        s.accel_trusted = algorithm.accel_trusted;
        s.accel_untrusted_us = algorithm.accel_untrusted_us;
        s.accel_skipped_count = algorithm.accel_skipped_count;
        if (attitude < 0)
        {
            s.attitude_rejected_count++;
            if (s.state == CONTROL_STATE_WAIT &&
                (algorithm.last_error == BALANCE_ATTITUDE_ACCEL_UNTRUSTED ||
                 algorithm.last_error == BALANCE_ATTITUDE_GYRO_SATURATED))
            {
                /* Handling/shocks before arming must restart the upright dwell.
                 * RUN still latches every rejected attitude; zero data always faults. */
                enter_wait(&s);
                runaway_count = saturated_count = 0;
                publish_status(&s);
                continue;
            }
            enter_fault(&s, CONTROL_FAULT_ATTITUDE);
            continue;
        }
        control_task_get_battery(&battery);
        if (!control_battery_is_valid(&battery, rt_tick_get(),
                                     rt_tick_from_millisecond(BALANCE_BATTERY_AGE_MS)))
        {
            enter_fault(&s, CONTROL_FAULT_BATTERY_EXPIRED);
            continue;
        }
        if (battery.voltage_cvolt < BALANCE_BATTERY_MIN_CV)
        {
            enter_fault(&s, CONTROL_FAULT_BATTERY_LOW);
            continue;
        }
        elapsed_cycles = DWT->CYCCNT - cycles;
        s.loop_us = elapsed_cycles / (SystemCoreClock / 1000000u);
        /* Never issue output for a late or superseded sensor sample. */
        if (s.loop_us >= 4500u || count != mpu_irq_count)
        {
            enter_fault(&s, CONTROL_FAULT_TIMING);
            continue;
        }
        if (safety_fault_active())
        {
            enter_fault(&s, safety_get_fault());
            continue;
        }
        if (!attitude || !safety_motor_allowed() ||
            (s.state == CONTROL_STATE_RUN && !safety_motor_running()))
        {
            enter_wait(&s);
            runaway_count = saturated_count = 0;
            publish_status(&s);
            continue;
        }
        if (s.state == CONTROL_STATE_WAIT)
        {
            if (s.accel_trusted &&
                fabsf(s.angle_deg - BALANCE_MIDDLE_DEG) < BALANCE_ARM_ANGLE_DEG &&
                fabsf(s.gyro_dps) < 5.0f &&
                delta.left_delta >= -5 && delta.left_delta <= 5 &&
                delta.right_delta >= -5 && delta.right_delta <= 5)
                s.arm_count++;
            else s.arm_count = 0;
            if (s.arm_count < BALANCE_ARM_COUNT)
            {
                publish_status(&s);
                continue;
            }
            balance_controller_reset(&algorithm);
            /* A direction received before arming must never launch the car. */
            control_task_invalidate_command();
            s.state = CONTROL_STATE_RUN;
            s.run_tick = rt_tick_get();
        }
        if (fabsf(s.angle_deg) >= BALANCE_FALL_ANGLE_DEG)
        {
            enter_fault(&s, CONTROL_FAULT_FALL);
            continue;
        }
        if (abs(delta.left_delta) > 1500 || abs(delta.right_delta) > 1500)
            runaway_count++;
        else runaway_count = 0;
        control_task_get_command(&command);
        {
            rt_tick_t now = rt_tick_get();
            s.remote_valid = control_command_is_valid(&command, now,
                rt_tick_from_millisecond(BALANCE_COMMAND_TIMEOUT_MS)) &&
                (rt_tick_t)(now - command.update_tick) <= (rt_tick_t)(now - s.run_tick);
        }
        s.command_age_ms = command.valid ?
            (rt_uint32_t)((rt_tick_get() - command.update_tick) * 1000 / RT_TICK_PER_SECOND) : 0;
        s.remote_speed_mm_s = s.remote_valid ? command.direction * command.target_speed : 0;
        s.remote_turn_pwm = s.remote_valid ? command.turn : 0;
        balance_controller_set_command(&algorithm, s.remote_speed_mm_s, s.remote_turn_pwm);
        pwm = balance_controller_update(&algorithm, delta.left_delta, delta.right_delta, dt);
        s.balance_pwm = algorithm.balance_pwm;
        s.speed_pwm = algorithm.speed_pwm;
        s.speed_filtered = algorithm.speed_filtered;
        s.speed_integral = algorithm.speed_integral;
        balance_motor_mix(&algorithm, delta.left_delta, delta.right_delta, dt,
                            pwm, &pwm_left, &pwm_right);
        s.wheel_diff_filtered = algorithm.wheel_diff_filtered;
        s.wheel_sync_pwm = algorithm.wheel_sync_pwm;
        s.turn_pwm = algorithm.turn_pwm;
        s.target_speed_mm_s = algorithm.target_speed_mm_s;
        if (abs(pwm) >= BALANCE_PWM_LIMIT) saturated_count++;
        else saturated_count = 0;
        if (runaway_count >= 20u || saturated_count >= 200u)
        {
            enter_fault(&s, CONTROL_FAULT_RUNAWAY);
            continue;
        }
        s.loop_us = (DWT->CYCCNT - cycles) / (SystemCoreClock / 1000000u);
        if (s.loop_us >= 4500u || count != mpu_irq_count)
        {
            enter_fault(&s, CONTROL_FAULT_TIMING);
            continue;
        }
        err = safety_motor_write(pwm_left, pwm_right);
        if (err != RT_EOK)
        {
            if (safety_fault_active()) enter_fault(&s, safety_get_fault());
            else if (!safety_motor_allowed()) enter_wait(&s);
            else enter_fault(&s, CONTROL_FAULT_MOTOR);
        }
        else
        {
            s.pwm_left = pwm_left;
            s.pwm_right = pwm_right;
        }
        publish_status(&s);
    }
}

rt_err_t control_task_init(void)
{
    rt_err_t err;
    if (control_initialized) return -RT_EBUSY;
    rt_memset(&command_snapshot, 0, sizeof(command_snapshot));
    rt_memset(&battery_snapshot, 0, sizeof(battery_snapshot));
    rt_memset(&status_snapshot, 0, sizeof(status_snapshot));
    balance_algorithm_init(&algorithm);
    status_snapshot.state = CONTROL_STATE_INIT;
    err = mpu6050_init();
    if (err != RT_EOK) return err;
    err = rt_sem_init(&control_sem, "control", 0, RT_IPC_FLAG_FIFO);
    if (err != RT_EOK) return err;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    rt_pin_mode(GET_PIN(B, 9), PIN_MODE_INPUT_PULLUP);
    err = rt_pin_attach_irq(GET_PIN(B, 9), PIN_IRQ_MODE_FALLING,
                            control_task_notify_from_isr_callback, RT_NULL);
    if (err == RT_EOK) control_initialized = RT_TRUE;
    return err;
}

rt_err_t control_task_start(void)
{
    rt_err_t err;
    if (!control_initialized || control_tid != RT_NULL) return -RT_EBUSY;
    control_tid = rt_thread_create("control", control_thread_entry, RT_NULL, 2048, 5, 10);
    if (control_tid == RT_NULL) return -RT_ENOMEM;
    err = rt_pin_irq_enable(GET_PIN(B, 9), PIN_IRQ_ENABLE);
    if (err == RT_EOK) err = mpu6050_set_data_ready_interrupt(RT_TRUE);
    if (err == RT_EOK) err = rt_thread_startup(control_tid);
    if (err != RT_EOK)
    {
        safety_motor_disable();
        (void)mpu6050_set_data_ready_interrupt(RT_FALSE);
        (void)rt_pin_irq_enable(GET_PIN(B, 9), PIN_IRQ_DISABLE);
        rt_thread_delete(control_tid);
        control_tid = RT_NULL;
    }
    return err;
}
