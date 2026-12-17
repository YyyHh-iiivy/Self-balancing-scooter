/* Run the actual control thread against scheduled, synthetic sensor inputs. */
#include <setjmp.h>
#include "../applications/control/control_task.c"

static jmp_buf finish;
static unsigned int step, stop_after, mpu_reads, encoder_reads;
static unsigned int reads_at_fault;
enum { NORMAL, SWITCH_BOUNCE, FALL, MPU_ERROR, LOW_BATTERY, STALE_BATTERY,
       MISSING_IRQ, BACKLOG, LATE_I2C, WAIT_ACCEL_SPIKE, WAIT_GYRO_SPIKE,
       RUN_ACCEL_SPIKE, STOP_ZERO_DATA, RUN_ACCEL_SUSTAINED, RUN_ACCEL_FALL,
       ARM_ACCEL_SPIKE, WHEEL_DIFF, WHEEL_DIFF_STOP, WHEEL_DIFF_FALL,
       REMOTE_FORWARD, REMOTE_BACK, REMOTE_RIGHT, REMOTE_LEFT, REMOTE_EXPIRE,
       REMOTE_STOP, REMOTE_WAIT, REMOTE_REARM, REMOTE_FAULT, REMOTE_QUEUED };
static int scenario;
extern void host_write(const char *text);
extern void host_exit(int result);
extern void reset_safety(void);
#define CHECK(expr) do { if (!(expr)) { host_write("FAIL control: " #expr "\n"); host_exit(1); } } while (0)

rt_err_t rt_sem_take(struct rt_semaphore *sem, rt_tick_t timeout)
{
    unsigned int i;
    (void)sem;
    if (timeout == RT_WAITING_NO) return -RT_ETIMEOUT;
    if (++step > stop_after) longjmp(finish, 1);
    for (i = 0; i < (scenario == MISSING_IRQ && step == 520 ? 15u : 5u); i++)
    {
        test_tick++;
        if (test_tick_hook) test_tick_hook();
    }
    if (scenario == SWITCH_BOUNCE && step == 520)
    {
        test_gpio_c.IDR = GPIO_PIN_13;
        test_tick_hook();
        test_gpio_c.IDR = 0;
    }
    if ((scenario == WAIT_ACCEL_SPIKE || scenario == WAIT_GYRO_SPIKE) && step == 530)
        test_gpio_c.IDR = 0;
    if (scenario == WHEEL_DIFF_STOP && step >= 550)
        test_gpio_c.IDR = GPIO_PIN_13;
    if (scenario == REMOTE_REARM)
        test_gpio_c.IDR = (step >= 550 && step <= 560) ? GPIO_PIN_13 : 0;
    control_task_publish_battery(scenario == LOW_BATTERY && step >= 520 ? 999 : 1110);
    if (scenario == STALE_BATTERY && step >= 520)
        battery_snapshot.update_tick = test_tick - 1501;
    if (scenario == REMOTE_WAIT && step == 440)
        CHECK(control_task_publish_command(1, 100, 0) == RT_EOK);
    if ((scenario == REMOTE_FORWARD || scenario == REMOTE_BACK ||
         scenario == REMOTE_RIGHT || scenario == REMOTE_LEFT ||
         scenario == REMOTE_STOP || scenario == REMOTE_FAULT) &&
        step >= 520 && step % 20 == 0 && status_snapshot.state == CONTROL_STATE_RUN &&
        (scenario != REMOTE_STOP || step <= 560))
    {
        int turn = scenario == REMOTE_RIGHT ? 300 : scenario == REMOTE_LEFT ? -300 : 0;
        int direction = turn ? 0 : scenario == REMOTE_BACK ? -1 : 1;
        CHECK(control_task_publish_command(direction, turn ? 0 : 100, turn) == RT_EOK);
    }
    if (scenario == REMOTE_STOP && step == 561)
        CHECK(control_task_publish_command(0, 0, 0) == RT_EOK);
    if ((scenario == REMOTE_EXPIRE || scenario == REMOTE_REARM) && step == 520)
        CHECK(control_task_publish_command(1, 100, 0) == RT_EOK);
    if (scenario == REMOTE_QUEUED && step == 520)
        CHECK(control_task_publish_command_at(1, 100, 0, test_tick - 150) == RT_EOK);
    test_dwt.CYCCNT = test_tick * (SystemCoreClock / 1000u);
    if (scenario == MISSING_IRQ && step == 520) return -RT_ETIMEOUT;
    irq_cycles = test_dwt.CYCCNT;
    irq_tick = test_tick;
    mpu_irq_count += scenario == BACKLOG && step == 520 ? 2 : 1;
    if (status_snapshot.state == CONTROL_STATE_FAULT && !reads_at_fault)
        reads_at_fault = mpu_reads;
    return RT_EOK;
}

rt_err_t encoder_read(encoder_delta_t *delta)
{
    encoder_reads++;
    delta->left_delta = delta->right_delta = 0;
    if ((scenario == WHEEL_DIFF || scenario == WHEEL_DIFF_STOP ||
         scenario == WHEEL_DIFF_FALL) && step >= 520)
    {
        delta->left_delta = 30;
        delta->right_delta = -30;
    }
    return RT_EOK;
}
rt_err_t encoder_calculate_speed(const encoder_delta_t *d, rt_tick_t t, encoder_speed_t *v)
{
    (void)d; (void)t;
    v->left_mm_s = v->right_mm_s = 0;
    return RT_EOK;
}
rt_err_t mpu6050_read_raw(mpu6050_raw_data_t *out, rt_tick_t *elapsed)
{
    mpu_reads++;
    memset(out, 0, sizeof(*out));
    *elapsed = 0;
    if (scenario == MPU_ERROR && step >= 520) return -RT_EIO;
    out->accel_y = -569;
    out->accel_z = 16374;
    if ((scenario == FALL || scenario == RUN_ACCEL_FALL) && step >= 520)
        out->gyro_x = -20000;
    if (scenario == WHEEL_DIFF_FALL && step >= 550)
        out->gyro_x = -20000;
    if (scenario == REMOTE_FAULT && step >= 550)
        out->gyro_x = -20000;
    if (((scenario == WAIT_ACCEL_SPIKE && step >= 520 && step <= 521) ||
         (scenario == RUN_ACCEL_SPIKE && step == 520) ||
         ((scenario == RUN_ACCEL_SUSTAINED || scenario == RUN_ACCEL_FALL) && step >= 520) ||
         (scenario == ARM_ACCEL_SPIKE && step >= 450 && step <= 451)))
    {
        out->accel_x = out->accel_y = 30000;
        out->accel_z = 0;
    }
    if (scenario == WAIT_GYRO_SPIKE && step >= 520 && step <= 521)
        out->gyro_z = 32767;
    if (scenario == STOP_ZERO_DATA && step == 520)
        out->accel_y = out->accel_z = 0;
    if (scenario == LATE_I2C && step == 520)
        test_dwt.CYCCNT += 4600u * (SystemCoreClock / 1000000u);
    return RT_EOK;
}
rt_err_t mpu6050_init(void) { return RT_EOK; }
rt_err_t mpu6050_set_data_ready_interrupt(rt_bool_t enable) { (void)enable; return RT_EOK; }

static void run(int input, unsigned int steps)
{
    reset_safety();
    CHECK(safety_init() == RT_EOK);
    test_gpio_c.IDR = (input == WAIT_ACCEL_SPIKE || input == WAIT_GYRO_SPIKE ||
                      input == STOP_ZERO_DATA) ? GPIO_PIN_13 : 0;
    mpu_irq_count = 0;
    memset(&status_snapshot, 0, sizeof(status_snapshot));
    control_task_invalidate_command();
    balance_algorithm_init(&algorithm);
    scenario = input;
    step = mpu_reads = encoder_reads = reads_at_fault = 0;
    stop_after = steps;
    if (setjmp(finish) == 0) control_thread_entry(RT_NULL);
}

void test_control_flow(void)
{
    run(NORMAL, 398);
    CHECK(status_snapshot.state == CONTROL_STATE_WAIT && !safety_motor_running());
    CHECK(!status_snapshot.calibrated);
    run(NORMAL, 498);
    CHECK(status_snapshot.state == CONTROL_STATE_WAIT && status_snapshot.calibrated);
    CHECK(status_snapshot.arm_count == 99 && !safety_motor_running());
    run(NORMAL, 550);
    CHECK(status_snapshot.state == CONTROL_STATE_RUN && safety_motor_running());
    CHECK(status_snapshot.fault_code == 0 && mpu_reads == 550);
    CHECK(fabsf(status_snapshot.balance_pwm + status_snapshot.speed_pwm -
                status_snapshot.pwm_left) < 1.0f);
    run(WHEEL_DIFF, 545);
    CHECK(status_snapshot.state == CONTROL_STATE_RUN && safety_motor_running());
    CHECK(status_snapshot.wheel_diff_filtered > 0 && status_snapshot.wheel_sync_pwm > 0);
    CHECK(status_snapshot.pwm_left < status_snapshot.pwm_right);
    CHECK(abs(status_snapshot.pwm_left) <= BALANCE_PWM_LIMIT &&
          abs(status_snapshot.pwm_right) <= BALANCE_PWM_LIMIT);
    CHECK(fabsf((status_snapshot.pwm_left + status_snapshot.pwm_right) * .5f -
                status_snapshot.balance_pwm - status_snapshot.speed_pwm) < 1.0f);
    run(WHEEL_DIFF_STOP, 560);
    CHECK(status_snapshot.state == CONTROL_STATE_WAIT && !safety_motor_running());
    CHECK(status_snapshot.wheel_diff_filtered == 0 && status_snapshot.wheel_sync_pwm == 0);
    CHECK(status_snapshot.pwm_left == 0 && status_snapshot.pwm_right == 0);
    run(WHEEL_DIFF_FALL, 600);
    CHECK(status_snapshot.fault_code == CONTROL_FAULT_FALL && !safety_motor_running());
    CHECK(status_snapshot.wheel_diff_filtered == 0 && status_snapshot.wheel_sync_pwm == 0);
    CHECK(status_snapshot.pwm_left == 0 && status_snapshot.pwm_right == 0);
    run(SWITCH_BOUNCE, 550);
    CHECK(status_snapshot.state == CONTROL_STATE_WAIT && !safety_motor_running());
    CHECK(status_snapshot.arm_count == 30);
    run(SWITCH_BOUNCE, 650);
    CHECK(status_snapshot.state == CONTROL_STATE_RUN && safety_motor_running());
    run(FALL, 550);
    CHECK(status_snapshot.fault_code == CONTROL_FAULT_FALL && !safety_motor_running());
    CHECK(status_snapshot.balance_pwm == 0 && status_snapshot.speed_pwm == 0);
    CHECK(reads_at_fault == mpu_reads && mpu_reads == encoder_reads);
    run(MPU_ERROR, 550);
    CHECK(status_snapshot.fault_code == CONTROL_FAULT_MPU_READ && !safety_motor_running());
    CHECK(mpu_reads == 520 && encoder_reads == 520);
    run(REMOTE_FORWARD, 650);
    CHECK(status_snapshot.state == CONTROL_STATE_RUN && status_snapshot.remote_valid);
    CHECK(status_snapshot.remote_speed_mm_s == 100 && status_snapshot.target_speed_mm_s > 90);
    CHECK(status_snapshot.speed_pwm < 0 && status_snapshot.turn_pwm == 0);
    run(REMOTE_BACK, 650);
    CHECK(status_snapshot.remote_speed_mm_s == -100 && status_snapshot.target_speed_mm_s < -90);
    CHECK(status_snapshot.speed_pwm > 0);
    run(REMOTE_RIGHT, 600);
    CHECK(status_snapshot.turn_pwm == 300 && status_snapshot.pwm_left > status_snapshot.pwm_right);
    CHECK(status_snapshot.wheel_sync_pwm == 0);
    run(REMOTE_LEFT, 600);
    CHECK(status_snapshot.turn_pwm == -300 && status_snapshot.pwm_left < status_snapshot.pwm_right);
    run(REMOTE_EXPIRE, 760);
    CHECK(status_snapshot.state == CONTROL_STATE_RUN && !status_snapshot.remote_valid);
    CHECK(status_snapshot.remote_speed_mm_s == 0 && status_snapshot.target_speed_mm_s == 0);
    CHECK(status_snapshot.fault_code == 0 && safety_motor_running());
    run(REMOTE_STOP, 700);
    CHECK(status_snapshot.state == CONTROL_STATE_RUN && status_snapshot.remote_speed_mm_s == 0);
    CHECK(status_snapshot.target_speed_mm_s == 0 && safety_motor_running());
    run(REMOTE_WAIT, 550);
    CHECK(status_snapshot.state == CONTROL_STATE_RUN && !status_snapshot.remote_valid);
    CHECK(status_snapshot.target_speed_mm_s == 0);
    run(REMOTE_REARM, 700);
    CHECK(status_snapshot.state == CONTROL_STATE_RUN && !status_snapshot.remote_valid);
    CHECK(status_snapshot.target_speed_mm_s == 0 && !command_snapshot.valid);
    run(REMOTE_QUEUED, 550);
    CHECK(status_snapshot.state == CONTROL_STATE_RUN && !status_snapshot.remote_valid);
    CHECK(status_snapshot.target_speed_mm_s == 0);
    run(REMOTE_FAULT, 650);
    CHECK(status_snapshot.state == CONTROL_STATE_FAULT && !safety_motor_running());
    CHECK(status_snapshot.target_speed_mm_s == 0 && status_snapshot.turn_pwm == 0);
    CHECK(!command_snapshot.valid && !status_snapshot.remote_valid);
    host_write("PASS: Bluetooth target signs, stop/expiry keeps balancing, pre-arm/rearm clears commands, FAULT cancels motion\n");
    run(LOW_BATTERY, 550);
    CHECK(status_snapshot.fault_code == CONTROL_FAULT_BATTERY_LOW && !safety_motor_running());
    run(STALE_BATTERY, 550);
    CHECK(status_snapshot.fault_code == CONTROL_FAULT_BATTERY_EXPIRED && !safety_motor_running());
    run(MISSING_IRQ, 550);
    CHECK(status_snapshot.fault_code == CONTROL_FAULT_OUTPUT_TIMEOUT && !safety_motor_running());
    CHECK(mpu_reads == 519 && encoder_reads == 519);
    run(BACKLOG, 550);
    CHECK(status_snapshot.fault_code == CONTROL_FAULT_NOTIFY_COALESCED && !safety_motor_running());
    CHECK(mpu_reads == 519 && encoder_reads == 519);
    run(LATE_I2C, 550);
    CHECK(status_snapshot.fault_code == CONTROL_FAULT_TIMING && !safety_motor_running());
    run(WAIT_ACCEL_SPIKE, 550);
    CHECK(status_snapshot.state == CONTROL_STATE_WAIT && !safety_motor_running());
    CHECK(status_snapshot.arm_count == 21 && status_snapshot.attitude_rejected_count == 0);
    CHECK(status_snapshot.accel_skipped_count == 2);
    CHECK(status_snapshot.attitude_valid && status_snapshot.attitude_error == BALANCE_ATTITUDE_OK);
    run(WAIT_ACCEL_SPIKE, 650);
    CHECK(status_snapshot.state == CONTROL_STATE_RUN && safety_motor_running());
    run(WAIT_GYRO_SPIKE, 550);
    CHECK(status_snapshot.state == CONTROL_STATE_WAIT && !safety_motor_running());
    CHECK(status_snapshot.arm_count == 21 && status_snapshot.attitude_rejected_count == 2);
    run(WAIT_GYRO_SPIKE, 650);
    CHECK(status_snapshot.state == CONTROL_STATE_RUN && safety_motor_running());
    run(RUN_ACCEL_SPIKE, 550);
    CHECK(status_snapshot.state == CONTROL_STATE_RUN && safety_motor_running());
    CHECK(status_snapshot.fault_code == 0 && status_snapshot.accel_skipped_count == 1);
    CHECK(status_snapshot.attitude_valid && status_snapshot.accel_trusted && mpu_reads == 550);
    run(ARM_ACCEL_SPIKE, 550);
    CHECK(status_snapshot.state == CONTROL_STATE_WAIT && !safety_motor_running());
    CHECK(status_snapshot.arm_count == 99 && status_snapshot.accel_skipped_count == 2);
    run(ARM_ACCEL_SPIKE, 560);
    CHECK(status_snapshot.state == CONTROL_STATE_RUN && safety_motor_running());
    run(RUN_ACCEL_SUSTAINED, 550);
    CHECK(status_snapshot.fault_code == CONTROL_FAULT_ATTITUDE && !safety_motor_running());
    CHECK(status_snapshot.attitude_error == BALANCE_ATTITUDE_ACCEL_UNTRUSTED && !status_snapshot.attitude_valid);
    CHECK(status_snapshot.accel_untrusted_us == BALANCE_ACCEL_GYRO_ONLY_MAX_US);
    CHECK(status_snapshot.mpu_accel_x == 30000 && status_snapshot.mpu_accel_y == 30000);
    CHECK(mpu_reads == 539 && encoder_reads == 539);
    run(RUN_ACCEL_FALL, 550);
    CHECK(status_snapshot.fault_code == CONTROL_FAULT_FALL && !safety_motor_running());
    CHECK(status_snapshot.accel_untrusted_us < BALANCE_ACCEL_GYRO_ONLY_MAX_US);
    run(STOP_ZERO_DATA, 550);
    CHECK(status_snapshot.fault_code == CONTROL_FAULT_ATTITUDE && !safety_motor_running());
    CHECK(status_snapshot.attitude_error == BALANCE_ATTITUDE_ACCEL_ZERO);
    CHECK(mpu_reads == 520 && encoder_reads == 520);
    host_write("PASS: RUN impact recovery, persistent-acceleration/fall cutoff and trusted-gravity arming\n");
    host_write("PASS: actual control WAIT/RUN gating, switch rearm, fall, MPU/battery faults, missing/backlogged IRQ, late I2C and FAULT short circuit\n");
}
