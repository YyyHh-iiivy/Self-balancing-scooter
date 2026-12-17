/* Cortex-M3/QEMU tests: real control math and Safety code with simulated registers.
 * This does not simulate the physical car or verify real GPIO/timer wiring. */
#include <math.h>
#include <string.h>
#include "stubs/board.h"
#include "../applications/control/balance_algorithm.h"

rt_tick_t test_tick;
void (*test_tick_hook)(void);
TestTimer test_timer;
TestGPIO test_gpio_a, test_gpio_b, test_gpio_c;
TestRCC test_rcc;
TestDWT test_dwt;
TestCoreDebug test_core_debug;
int test_hal_result;
uint32_t test_pclk1_hz;
#include "../applications/safety/safety.c"

void host_write(const char *text)
{
    register unsigned int op __asm("r0") = 4;
    register const char *arg __asm("r1") = text;
    __asm volatile("bkpt 0xab" : "+r"(op) : "r"(arg) : "memory");
}

void host_exit(int result)
{
    unsigned int args[2] = {0x20026, (unsigned int)result};
    register unsigned int op __asm("r0") = 0x20;
    register unsigned int *arg __asm("r1") = args;
    __asm volatile("bkpt 0xab" : "+r"(op) : "r"(arg) : "memory");
    while (1) { }
}
#define CHECK(expr) do { if (!(expr)) { host_write("FAIL: " #expr "\n"); host_exit(1); } } while (0)

void reset_safety(void)
{
    motor_ready = output_active = 0;
    safety_fault_code = output_tick = test_tick = 0;
    test_hal_result = 0;
    test_pclk1_hz = 36000000u;
    test_tick_hook = 0;
    memset(&test_timer, 0, sizeof(test_timer));
    test_gpio_c.IDR = GPIO_PIN_13;
    test_rcc.CFGR = 4u << 8;
}

static void test_math(void)
{
    balance_algorithm_t a;
    unsigned int i;
    int result = 0;
    balance_algorithm_init(&a);
    for (i = 0; i < 399; i++)
        CHECK(balance_attitude_update(&a, 0, 0, 16384, 16, 0, 0, 0, 0, .005f) == 0);
    CHECK(!a.calibrated);
    CHECK(balance_attitude_update(&a, 0, 0, 16384, 16, 0, 0, 0, 0, .005f) == 1);
    CHECK(a.calibrated && fabsf(a.gyro_bias_raw - 16) < .001f);
    CHECK(fabsf(a.gyro_dps) < .001f);
    CHECK(balance_attitude_update(&a, 0, 0, 0, 0, 0, 0, 0, 0, .005f) == -1);
    CHECK(a.last_error == BALANCE_ATTITUDE_ACCEL_ZERO && !a.attitude_valid);
    CHECK(balance_attitude_update(&a, 0, 0, 16384, 0, 0, 0, 0, 0, .020f) == -1);
    CHECK(a.last_error == BALANCE_ATTITUDE_BAD_DT);
    CHECK(balance_attitude_update(&a, 0, 0, 16384, 32767, 0, 0, 0, 0, .005f) == -1);
    CHECK(a.last_error == BALANCE_ATTITUDE_GYRO_SATURATED);
    CHECK(balance_attitude_update(&a, 30000, 30000, 0, 0, 0, 0, 0, 0, .005f) == -1);
    CHECK(a.last_error == BALANCE_ATTITUDE_ACCEL_UNTRUSTED);
    CHECK(balance_attitude_update(&a, 0, 0, 16384, 0, 0, 0, 0, 0, NAN) == -1);

    balance_algorithm_init(&a);
    for (i = 0; i < 200; i++)
        balance_attitude_update(&a, 0, 0, 16384, 0, 0, 0, 0, 0, .005f);
    CHECK(balance_attitude_update(&a, 0, 0, 16384, 0, 0, 0, 3, 0, .005f) == 0);
    CHECK(a.calibration_count == 0);
    for (i = 0; i < 400; i++)
        result = balance_attitude_update(&a, 0, -569, 16374, 0, 0, 0, 0, 0, .005f);
    CHECK(result == 1 && fabsf(a.angle_deg - 2.0f) < .02f);
    /* Positive forward angle and forward angular rate use the HAL PD signs. */
    a.angle_deg = 7; a.gyro_dps = 0;
    CHECK(balance_controller_update(&a, 0, 0, .005f) == 1350);
    balance_controller_reset(&a);
    a.angle_deg = -3;
    CHECK(balance_controller_update(&a, 0, 0, .005f) == -1350);
    a.angle_deg = 2; a.gyro_dps = 10;
    CHECK(balance_controller_update(&a, 0, 0, .005f) >= 210);
    CHECK(a.balance_pwm > 245 && a.balance_pwm < 248 && a.speed_pwm == 0);
    a.gyro_dps = -10;
    CHECK(balance_controller_update(&a, 0, 0, .005f) <= -210);
    a.gyro_dps = 0;
    balance_controller_reset(&a);
    CHECK(balance_controller_update(&a, 100, 100, .005f) > 0);
    CHECK(a.balance_pwm == 0 && a.speed_pwm > 0);
    balance_controller_reset(&a);
    CHECK(balance_controller_update(&a, -100, -100, .005f) < 0);
    CHECK(a.balance_pwm == 0 && a.speed_pwm < 0);
    a.angle_deg = 100;
    balance_controller_reset(&a);
    for (i = 0; i < 1000; i++)
        CHECK(balance_controller_update(&a, 100, 100, .005f) == BALANCE_PWM_LIMIT);
    CHECK(a.speed_integral == 0);
    a.angle_deg = -100;
    balance_controller_reset(&a);
    for (i = 0; i < 1000; i++)
        CHECK(balance_controller_update(&a, -100, -100, .005f) == -BALANCE_PWM_LIMIT);
    CHECK(a.speed_integral == 0);
    balance_controller_reset(&a);
    CHECK(a.speed_filtered == 0 && a.speed_integral == 0);
    CHECK(a.balance_pwm == 0 && a.speed_pwm == 0);
    /* Static known tilt converges to the correct sign without quantization. */
    for (i = 0; i < 1000; i++)
        CHECK(balance_attitude_update(&a, 0, -2845, 16135, 0, 0, 0, 0, 0, .005f) == 1);
    CHECK(fabsf(a.angle_deg - 10) < .1f);
    CHECK(balance_attitude_update(&a, 0, -2845, 16135, -1640, 0, 0, 0, 0, .005f) == 1);
    CHECK(a.gyro_dps > 99 && a.angle_deg > 10);
    a.angle_deg = NAN;
    CHECK(balance_attitude_update(&a, 0, 0, 16384, 0, 0, 0, 0, 0, .005f) == -1);
    CHECK(a.last_error == BALANCE_ATTITUDE_NONFINITE);
    CHECK(balance_attitude_update(&a, 0, -569, 16374, 0, 0, 0, 0, 0, .005f) == 1);
    CHECK(a.attitude_valid && a.last_error == BALANCE_ATTITUDE_OK);
    CHECK(fabsf(a.angle_deg - 2) < .02f);
    host_write("PASS: calibration, attitude signs, data validation, PD/PI, anti-windup\n");
}

static void test_wheel_sync(void)
{
    balance_algorithm_t a, b;
    unsigned int i;
    int trim;
    balance_algorithm_init(&a);
    for (i = 0; i < 200; i++)
        CHECK(balance_wheel_sync_update(&a, 80, 80, .005f, 300) == 0);
    for (i = 0; i < 200; i++)
        trim = balance_wheel_sync_update(&a, 60, 20, .005f, 300);
    CHECK(trim > 0 && trim <= BALANCE_WHEEL_SYNC_LIMIT);
    CHECK(300 - trim < 300 + trim); /* Faster left: reduce left, raise right. */
    CHECK((300 - trim) + (300 + trim) == 600);
    balance_controller_reset(&a);
    /* In reverse, left is more negative/faster backward: raise its signed PWM. */
    for (i = 0; i < 200; i++)
        trim = balance_wheel_sync_update(&a, -60, -20, .005f, -300);
    CHECK(trim < 0 && -300 - trim > -300 + trim);
    balance_controller_reset(&a);
    for (i = 0; i < 200; i++)
        trim = balance_wheel_sync_update(&a, 1000, -1000, .005f, 0);
    CHECK(trim == BALANCE_WHEEL_SYNC_LIMIT);
    CHECK(balance_wheel_sync_update(&a, 1000, -1000, .005f,
                                    BALANCE_PWM_LIMIT - 7) == 7);
    CHECK(balance_wheel_sync_update(&a, 1000, -1000, .005f,
                                    -BALANCE_PWM_LIMIT + 7) == 7);
    CHECK(balance_wheel_sync_update(&a, 1000, -1000, .005f, BALANCE_PWM_LIMIT) == 0);
    balance_controller_reset(&a);
    for (i = 0; i < 200; i++)
        balance_wheel_sync_update(&a, -1000, 1000, .005f, 0);
    CHECK(a.wheel_sync_pwm == -BALANCE_WHEEL_SYNC_LIMIT);
    CHECK(balance_wheel_sync_update(&a, -1000, 1000, .005f,
                                    -BALANCE_PWM_LIMIT + 7) == -7);
    CHECK(balance_wheel_sync_update(&a, -1000, 1000, .005f, -BALANCE_PWM_LIMIT) == 0);
    /* No integral: equal wheel rates allow a previous correction to decay. */
    for (i = 0; i < 300; i++)
        trim = balance_wheel_sync_update(&a, 0, 0, .005f, 0);
    CHECK(trim == 0 && fabsf(a.wheel_diff_filtered) < .001f);
    balance_controller_reset(&a);
    balance_algorithm_init(&b);
    for (i = 0; i < 300; i++)
    {
        balance_wheel_sync_update(&a, 40, 0, .005f, 0);
        balance_wheel_sync_update(&b, 32, 0, .004f, 0);
    }
    CHECK(fabsf(a.wheel_diff_filtered - b.wheel_diff_filtered) < .01f);
    balance_controller_reset(&a);
    CHECK(a.wheel_diff_filtered == 0 && a.wheel_sync_pwm == 0);
    host_write("PASS: wheel synchronization forward/reverse signs, decay, reset, dt normalization and balance headroom\n");
}

static void test_accel_disturbance(void)
{
    balance_algorithm_t a;
    unsigned int i;
    float before;
    balance_algorithm_init(&a);
    for (i = 0; i < 400; i++)
        balance_attitude_update(&a, 0, -569, 16374, 0, 0, 0, 0, 0, .005f);
    CHECK(a.calibrated && a.attitude_valid);
    before = a.angle_deg;
    /* A >2g pulse must integrate the valid gyro, without pulling toward -90deg. */
    CHECK(balance_attitude_update(&a, 30000, 30000, 0, -164, 0, 0, 0, 0, .005f) == 1);
    CHECK(fabsf(a.angle_deg - before - .05f) < .001f);
    CHECK(!a.accel_trusted && a.accel_untrusted_us == 5000 && a.accel_skipped_count == 1);
    CHECK(a.last_error == BALANCE_ATTITUDE_OK);
    CHECK(balance_attitude_update(&a, 0, -569, 16374, 0, 0, 0, 0, 0, .005f) == 1);
    CHECK(a.accel_trusted && a.accel_untrusted_us == 0);
    for (i = 0; i < 19; i++)
        CHECK(balance_attitude_update(&a, 30000, 30000, 0, 0, 0, 0, 0, 0, .005f) == 1);
    CHECK(a.accel_untrusted_us == 95000);
    CHECK(balance_attitude_update(&a, 30000, 30000, 0, 0, 0, 0, 0, 0, .005f) == -1);
    CHECK(a.last_error == BALANCE_ATTITUDE_ACCEL_UNTRUSTED && !a.attitude_valid);
    CHECK(a.accel_untrusted_us == BALANCE_ACCEL_GYRO_ONLY_MAX_US);
    for (i = 0; i < 50; i++)
        CHECK(balance_attitude_update(&a, 30000, 30000, 0, 0, 0, 0, 0, 0, .005f) == -1);
    CHECK(a.accel_untrusted_us == BALANCE_ACCEL_GYRO_ONLY_MAX_US);
    CHECK(balance_attitude_update(&a, 0, -569, 16374, 0, 0, 0, 0, 0, .005f) == 1);
    CHECK(a.attitude_valid && a.accel_trusted && fabsf(a.angle_deg - 2) < .02f);
    CHECK(balance_attitude_update(&a, 30000, 30000, 0, 0, 32767, 0, 0, 0, .005f) == -1);
    CHECK(a.last_error == BALANCE_ATTITUDE_GYRO_SATURATED);
    host_write("PASS: short acceleration pulse gyro propagation, recovery, bounded fallback and gyro validation\n");
}

static void test_pwm_clocks(void)
{
    reset_safety();
    /* The actual BSP uses HSI/2 x16: APB1=32 MHz, TIM3=64 MHz. */
    test_pclk1_hz = 32000000u;
    CHECK(safety_init() == RT_EOK);
    CHECK(motor_timer.Init.Period == 6399 && motor_timer.Init.Prescaler == 0);
    CHECK(test_timer.CCER == 0 && !safety_motor_allowed());
    test_gpio_c.IDR = 0;
    CHECK(safety_motor_write(3600, -1800) == RT_EOK);
    CHECK(test_timer.CCR1 == 6400 && test_timer.CCR2 == 3200);
    CHECK(test_timer.CCR3 == 6400 && test_timer.CCR4 == 4800);
    CHECK(safety_motor_write(-3600, 1800) == RT_EOK);
    CHECK(test_timer.CCR1 == 3200 && test_timer.CCR2 == 6400);
    CHECK(test_timer.CCR3 == 4800 && test_timer.CCR4 == 6400);
    safety_motor_disable();
    CHECK(test_timer.CCER == 0);
    reset_safety();
    test_pclk1_hz = 72000000u;
    test_rcc.CFGR = 0; /* APB1 undivided: timer clock must not be doubled. */
    CHECK(safety_init() == RT_EOK && motor_timer.Init.Period == 7199);
    reset_safety();
    test_pclk1_hz = 0;
    CHECK(safety_init() != RT_EOK && !safety_motor_allowed());
    CHECK(test_timer.CCER == 0);
    host_write("PASS: 64/72 MHz PWM clocks, APB prescaler and normalized duty\n");
}

static void test_safety(void)
{
    reset_safety();
    test_hal_result = 1;
    CHECK(safety_init() != RT_EOK);
    CHECK(!safety_motor_allowed() && test_timer.CCER == 0);
    test_hal_result = 0;
    CHECK(safety_init() == RT_EOK);
    CHECK(test_timer.CCER == 0 && test_tick_hook != 0);
    CHECK(motor_timer.Init.Period == 7199 && motor_timer.Init.Prescaler == 0);
    CHECK(!safety_motor_allowed());
    CHECK(safety_motor_write(1000, 1000) != RT_EOK && test_timer.CCER == 0);
    test_gpio_c.IDR = 0;
    CHECK(safety_motor_allowed());
    CHECK(safety_motor_write(1000, 2000) == RT_EOK);
    CHECK(test_timer.CCR1 == 7200 && test_timer.CCR2 == 6200);
    CHECK(test_timer.CCR3 == 5200 && test_timer.CCR4 == 7200);
    CHECK(safety_motor_write(-1000, -2000) == RT_EOK);
    CHECK(test_timer.CCR1 == 6200 && test_timer.CCR2 == 7200);
    CHECK(test_timer.CCR3 == 7200 && test_timer.CCR4 == 5200);
    CHECK(safety_motor_write(7000, 0) != RT_EOK && test_timer.CCER == 0);
    CHECK(safety_motor_write(0, 0) == RT_EOK);
    test_gpio_c.IDR = GPIO_PIN_13;
    test_tick_hook();
    CHECK(test_timer.CCER == 0 && !safety_fault_active() && !safety_motor_running());
    test_gpio_c.IDR = 0;
    CHECK(safety_motor_write(1000, 1000) == RT_EOK);
    test_tick = 14; test_tick_hook();
    CHECK(test_timer.CCER != 0);
    test_tick = 15; test_tick_hook();
    CHECK(test_timer.CCER == 0 && safety_get_fault() == CONTROL_FAULT_OUTPUT_TIMEOUT);
    CHECK(safety_motor_write(1000, 1000) != RT_EOK);
    CHECK(safety_init() != RT_EOK && safety_fault_active());
    safety_request_fault(CONTROL_FAULT_MPU_READ);
    CHECK(safety_get_fault() == CONTROL_FAULT_OUTPUT_TIMEOUT);
    reset_safety();
    CHECK(safety_init() == RT_EOK);
    test_gpio_c.IDR = 0;
    test_tick = 0xfffffff8u;
    CHECK(safety_motor_write(100, 100) == RT_EOK);
    test_tick = 6; test_tick_hook();
    CHECK(test_timer.CCER != 0);
    test_tick = 7; test_tick_hook();
    CHECK(test_timer.CCER == 0 && safety_fault_active());
    reset_safety();
    CHECK(safety_init() == RT_EOK);
    test_gpio_c.IDR = 0;
    CHECK(safety_motor_write(100, 100) == RT_EOK);
    safety_request_fault(CONTROL_FAULT_FALL);
    CHECK(test_timer.CCER == 0 && !safety_motor_allowed());
    CHECK(test_timer.CCR1 == 0 && test_timer.CCR2 == 0 &&
          test_timer.CCR3 == 0 && test_timer.CCR4 == 0);
    host_write("PASS: PWM polarity, STOP switch, init failure, fault latch, output lease and tick wrap\n");
}

extern unsigned int _sidata, _sdata, _edata, _sbss, _ebss;
void test_control_flow(void);
void test_remote(void);
void test_oled(void);
void Reset_Handler(void)
{
    unsigned int *src = &_sidata, *dst;
    for (dst = &_sdata; dst < &_edata;) *dst++ = *src++;
    for (dst = &_sbss; dst < &_ebss;) *dst++ = 0;
    test_math();
    test_wheel_sync();
    test_accel_disturbance();
    test_pwm_clocks();
    test_safety();
    test_remote();
    test_oled();
    test_control_flow();
    host_write("ALL TESTS PASSED (simulated, not hardware validation)\n");
    host_exit(0);
}
__attribute__((section(".vectors"), used))
const unsigned int vectors[] = {0x20010000, (unsigned int)Reset_Handler};
