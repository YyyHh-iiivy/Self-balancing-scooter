#include <rtthread.h>
#include "app_main.h"
#include "../control/control_task.h"
#include "../sensor/battery_task.h"
#include "../safety/safety.h"
#include "../comm/uart3_task.h"
#include "encoder.h"
#include "oled_task.h"

static rt_err_t start_stage(const char *name, rt_err_t (*initialize)(void))
{
    rt_err_t err = initialize();
    if (err != RT_EOK)
        rt_kprintf("BalanceCar2 init %s FAILED (%d)\n", name, err);
    else
        rt_kprintf("BalanceCar2 init %s OK\n", name);
    return err;
}

int balancecar_app_start(void)
{
    rt_err_t err = start_stage("safety/PWM", safety_init);
    /* Display failure is reported but must never own motor permissions. */
    rt_err_t display_err = oled_task_start();
    rt_kprintf("BalanceCar2 OLED start %s (%d)\n", display_err==RT_EOK?"OK":"FAILED",display_err);
    if (err == RT_EOK) err = start_stage("encoder", encoder_init);
    if (err == RT_EOK) err = start_stage("control/MPU", control_task_init);
    if (err == RT_EOK) err = start_stage("battery/ADC", battery_task_init);
    if (err == RT_EOK) err = start_stage("Bluetooth UART3", uart3_task_init);
    if (err == RT_EOK) err = start_stage("Bluetooth start", uart3_task_start);
    if (err == RT_EOK) err = start_stage("control start", control_task_start);
    if (err != RT_EOK)
    {
        safety_motor_disable();
        oled_show_startup_error(err);
    }
    return err;
}

int main(void)
{
    rt_err_t err = balancecar_app_start();
    if (err != RT_EOK)
        rt_kprintf("BalanceCar2 startup failed (%d); motors OFF. Reset to retry.\n", err);
    else
        rt_kprintf("BalanceCar2: keep still for 2 s calibration, then hold upright.\n"
                   "PC13 HIGH=STOP, LOW=RUN; upright dwell 0.5 s before balancing.\n"
                   "Bluetooth: A=forward E=back B/C/D=right F/G/H=left Z=balance in place.\n"
                   "Repeat motion commands every 100 ms; 500 ms without commands returns to balance.\n"
                   "Use control_task_log_status for state; FAULT requires reset.\n");
    while (1) rt_thread_mdelay(1000);
}
