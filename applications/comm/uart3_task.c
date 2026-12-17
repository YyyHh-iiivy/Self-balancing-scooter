#include <rtthread.h>
#include <rtdevice.h>
#include <rthw.h>
#include "uart3_task.h"
#include "bluetooth_protocol.h"
#include "../control/control_task.h"
#include "../control/balance_config.h"

#define BLUETOOTH_RX_SIZE 64u
static rt_device_t uart3_dev;
static struct rt_semaphore uart3_rx_sem;
static rt_thread_t uart3_tid;
static rt_bool_t uart3_ready;
static volatile rt_bool_t rx_pending, rx_overflow;
static volatile rt_tick_t first_rx_tick, last_rx_tick;
static volatile rt_uint32_t rx_events;
static rt_uint32_t parsed_bytes, published_commands, discarded_batches;
static rt_uint8_t last_byte;

static rt_err_t uart3_rx_indicate(rt_device_t dev, rt_size_t size)
{
    rt_err_t err = RT_EOK;
    rt_base_t level = rt_hw_interrupt_disable();
    (void)dev;
    rx_events++;
    last_rx_tick = rt_tick_get();
    /* Serial V1 overwrites old bytes on overflow. Drop a full batch rather than
     * interpreting a truncated parameter frame as movement commands. */
    if (size >= BLUETOOTH_RX_SIZE - 1u) rx_overflow = RT_TRUE;
    if (!rx_pending)
    {
        first_rx_tick = last_rx_tick;
        rx_pending = RT_TRUE;
        err = rt_sem_release(&uart3_rx_sem);
        if (err != RT_EOK) rx_pending = RT_FALSE;
    }
    rt_hw_interrupt_enable(level);
    return err;
}

static void uart3_receive_thread_entry(void *parameter)
{
    bluetooth_parser_t parser;
    (void)parameter;
    bluetooth_parser_init(&parser);
    while (1)
    {
        rt_uint8_t bytes[BLUETOOTH_RX_SIZE];
        rt_size_t n, i, total = 0;
        rt_tick_t received_tick, now;
        rt_bool_t drop;
        int have_command = 0;
        bluetooth_command_t candidate = {0}, decoded;
        control_status_snapshot_t status;
        rt_base_t level;
        if (rt_sem_take(&uart3_rx_sem, RT_WAITING_FOREVER) != RT_EOK)
        {
            control_task_invalidate_command();
            rt_thread_mdelay(10);
            continue;
        }
        level = rt_hw_interrupt_disable();
        received_tick = first_rx_tick;
        drop = rx_overflow;
        rx_pending = rx_overflow = RT_FALSE;
        rt_hw_interrupt_enable(level);
        if ((rt_tick_t)(rt_tick_get() - received_tick) >
            rt_tick_from_millisecond(BALANCE_COMMAND_TIMEOUT_MS)) drop = RT_TRUE;
        /* Coalesce a burst to its final command; a queued A...Z cannot replay A. */
        while ((n = rt_device_read(uart3_dev, 0, bytes, sizeof(bytes))) != 0)
        {
            if (n > sizeof(bytes) || total + n > 2u * BLUETOOTH_RX_SIZE)
            {
                drop = RT_TRUE;
                break;
            }
            total += n;
            for (i = 0; i < n; i++)
            {
                parsed_bytes++;
                last_byte = bytes[i];
                if (!drop && bluetooth_parse_byte(&parser, bytes[i], received_tick, &decoded))
                {
                    candidate = decoded;
                    have_command = 1;
                }
            }
        }
        level = rt_hw_interrupt_disable();
        if (rx_overflow) drop = RT_TRUE;
        rt_hw_interrupt_enable(level);
        if (drop)
        {
            discarded_batches++;
            parser.in_frame = 1;
            parser.last_tick = rt_tick_get();
            control_task_invalidate_command();
            continue;
        }
        if (!have_command) continue;
        control_task_get_status(&status);
        now = rt_tick_get();
        if (status.state != CONTROL_STATE_RUN ||
            (rt_tick_t)(now - received_tick) > (rt_tick_t)(now - status.run_tick))
        {
            control_task_invalidate_command();
            continue;
        }
        if (control_task_publish_command_at(candidate.direction, candidate.speed_mm_s,
                                             candidate.turn_pwm, received_tick) == RT_EOK)
            published_commands++;
        else control_task_invalidate_command();
    }
}

static void uart3_cleanup(void)
{
    if (uart3_dev)
    {
        (void)rt_device_set_rx_indicate(uart3_dev, RT_NULL);
        if (uart3_ready) (void)rt_device_close(uart3_dev);
    }
    uart3_ready = RT_FALSE;
    uart3_dev = RT_NULL;
    (void)rt_sem_detach(&uart3_rx_sem);
    control_task_invalidate_command();
}

rt_err_t uart3_task_init(void)
{
    struct serial_configure config = RT_SERIAL_CONFIG_DEFAULT;
    rt_err_t err;
    if (uart3_ready || uart3_tid) return -RT_EBUSY;
    control_task_invalidate_command();
    rx_pending = rx_overflow = RT_FALSE;
    first_rx_tick = last_rx_tick = 0;
    rx_events = parsed_bytes = published_commands = discarded_batches = 0;
    last_byte = 0;
    err = rt_sem_init(&uart3_rx_sem, "u3rx", 0, RT_IPC_FLAG_FIFO);
    if (err != RT_EOK) return err;
    uart3_dev = rt_device_find("uart3");
    if (!uart3_dev)
    {
        uart3_cleanup();
        return -RT_ENOSYS;
    }
    config.baud_rate = BAUD_RATE_9600;
    config.bufsz = BLUETOOTH_RX_SIZE;
    err = rt_device_control(uart3_dev, RT_DEVICE_CTRL_CONFIG, &config);
    if (err == RT_EOK)
        err = rt_device_set_rx_indicate(uart3_dev, uart3_rx_indicate);
    if (err == RT_EOK)
        err = rt_device_open(uart3_dev, RT_DEVICE_OFLAG_RDWR | RT_DEVICE_FLAG_INT_RX);
    if (err != RT_EOK)
    {
        uart3_cleanup();
        return err;
    }
    uart3_ready = RT_TRUE;
    rt_kprintf("Bluetooth ready: uart3 PB10/PB11 9600 8N1, command timeout=%u ms\n",
               BALANCE_COMMAND_TIMEOUT_MS);
    return RT_EOK;
}

rt_err_t uart3_task_start(void)
{
    rt_err_t err;
    if (!uart3_ready || uart3_tid) return -RT_EBUSY;
    uart3_tid = rt_thread_create("bluetooth", uart3_receive_thread_entry,
                                 RT_NULL, 1536, 18, 10);
    if (!uart3_tid)
    {
        uart3_cleanup();
        return -RT_ENOMEM;
    }
    err = rt_thread_startup(uart3_tid);
    if (err != RT_EOK)
    {
        (void)rt_thread_delete(uart3_tid);
        uart3_tid = RT_NULL;
        uart3_cleanup();
    }
    return err;
}

static void bluetooth_log_status(void)
{
    rt_uint32_t events, bytes, commands, dropped;
    rt_tick_t tick;
    rt_uint8_t byte;
    rt_base_t level = rt_hw_interrupt_disable();
    events = rx_events;
    bytes = parsed_bytes;
    commands = published_commands;
    dropped = discarded_batches;
    tick = last_rx_tick;
    byte = last_byte;
    rt_hw_interrupt_enable(level);
    rt_kprintf("Bluetooth ready=%d rx_events=%u bytes=%u commands=%u dropped=%u last=0x%02X\n",
               uart3_ready, events, bytes, commands, dropped, byte);
    rt_kprintf("last_rx_tick=%u; use control_task_log_status for applied targets\n", tick);
}
MSH_CMD_EXPORT(bluetooth_log_status, show MiniBalance Bluetooth receiver);
