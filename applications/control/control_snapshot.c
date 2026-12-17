#include <rtthread.h>
#include <rthw.h>
#include "control_task.h"
#include "control_snapshot_internal.h"
#include "balance_config.h"

command_snapshot_t command_snapshot;
battery_snapshot_t battery_snapshot;
control_status_snapshot_t status_snapshot;

//状态快照读取接口
void control_task_get_status(control_status_snapshot_t *out)
{
    rt_base_t level;

    if (out == RT_NULL)
    {
        return;
    }

    level = rt_hw_interrupt_disable();
    *out = status_snapshot;
    rt_hw_interrupt_enable(level);
}

//指令读取接口
void control_task_get_command(command_snapshot_t *out)
{
    rt_base_t level;

    if (out == RT_NULL)
    {
        return;
    }

    level = rt_hw_interrupt_disable();
    *out = command_snapshot;
    rt_hw_interrupt_enable(level);
}

//电池状态读取接口
void control_task_get_battery(battery_snapshot_t *out)
{
    rt_base_t level;

    if (out == RT_NULL)
    {
        return;
    }

    level = rt_hw_interrupt_disable();
    *out = battery_snapshot;
    rt_hw_interrupt_enable(level);
}

//检查指令是否还可用
rt_bool_t control_command_is_valid(const command_snapshot_t *snapshot,
                                 rt_tick_t now, rt_tick_t timeout)
{
    if ((snapshot == RT_NULL) || !snapshot->valid)
    {
        return RT_FALSE;
    }

    return (rt_tick_t)(now - snapshot->update_tick) <= timeout;
}

//检查电池数据是否还可用
rt_bool_t control_battery_is_valid(const battery_snapshot_t *snapshot,
                                 rt_tick_t now, rt_tick_t timeout)
{
    if ((snapshot == RT_NULL) || !snapshot->valid)
    {
        return RT_FALSE;
    }

    return (rt_tick_t)(now - snapshot->update_tick) <= timeout;
}

rt_err_t control_task_publish_command(rt_int8_t direction,
                                       rt_int16_t target_speed,
                                       rt_int16_t turn)
{
    return control_task_publish_command_at(direction, target_speed, turn, rt_tick_get());
}

rt_err_t control_task_publish_command_at(rt_int8_t direction, rt_int16_t target_speed,
                                         rt_int16_t turn, rt_tick_t received_tick)
{
    rt_base_t level;
    if (direction < -1 || direction > 1 || target_speed < 0 ||
        target_speed > BALANCE_REMOTE_SPEED_MAX || (direction == 0 && target_speed != 0) ||
        turn < -BALANCE_REMOTE_TURN_PWM || turn > BALANCE_REMOTE_TURN_PWM ||
        (rt_tick_t)(rt_tick_get() - received_tick) >
            rt_tick_from_millisecond(BALANCE_COMMAND_TIMEOUT_MS))
        return -RT_EINVAL;
    level = rt_hw_interrupt_disable();

    command_snapshot.direction = direction;
    command_snapshot.target_speed = target_speed;
    command_snapshot.turn = turn;
    command_snapshot.update_tick = received_tick;
    command_snapshot.valid = RT_TRUE;

    rt_hw_interrupt_enable(level);


    return RT_EOK;
}

rt_err_t control_task_publish_battery(rt_uint16_t voltage_cvolt)
{
    rt_base_t level;
    level = rt_hw_interrupt_disable();

    battery_snapshot.voltage_cvolt = voltage_cvolt;
    battery_snapshot.update_tick = rt_tick_get();
    battery_snapshot.valid = RT_TRUE;

    rt_hw_interrupt_enable(level);


    return RT_EOK;

}

void control_task_invalidate_command(void)
{
    rt_base_t level;
    level = rt_hw_interrupt_disable();
    command_snapshot.direction = 0;
    command_snapshot.target_speed = 0;
    command_snapshot.turn = 0;
    command_snapshot.valid = RT_FALSE;
    rt_hw_interrupt_enable(level);

}
void control_task_invalidate_battery(void)
{
    rt_base_t level;
    level = rt_hw_interrupt_disable();
    battery_snapshot.valid = RT_FALSE;
    rt_hw_interrupt_enable(level);

}
