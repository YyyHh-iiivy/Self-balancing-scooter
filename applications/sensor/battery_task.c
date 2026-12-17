#include <rtthread.h>
#include <rtdevice.h>
#include <drivers/adc.h>
#include <board.h>

#include "battery_task.h"
#include "../control/control_task.h"

#define DBG_TAG "battery"
#define DBG_LVL DBG_INFO
#include <rtdbg.h>

#define BATTERY_ADC_NAME          "adc2"
#define BATTERY_ADC_CHANNEL       11u
#define BATTERY_SAMPLE_COUNT      100u
#define BATTERY_SAMPLE_INTERVAL   10u
#define BATTERY_FIRST_WAIT_MS     3000u

static rt_adc_device_t battery_adc;
static struct rt_semaphore battery_ready_sem;
static rt_err_t battery_first_result = -RT_ERROR;
static rt_bool_t battery_first_published;

static rt_err_t battery_read_average(rt_uint16_t *voltage_cvolt,
                                    rt_uint32_t *raw_average)
{
    rt_uint32_t raw;
    rt_uint32_t raw_sum = 0;
    rt_uint32_t sample;
    rt_size_t read_size;

    for (sample = 0; sample < BATTERY_SAMPLE_COUNT; sample++)
    {
        read_size = rt_device_read((rt_device_t)battery_adc,
                                   BATTERY_ADC_CHANNEL,
                                   &raw,
                                   sizeof(raw));
        if (read_size != sizeof(raw))
        {
            return -RT_ERROR;
        }

        raw_sum += raw;
        if (sample + 1u < BATTERY_SAMPLE_COUNT)
        {
            rt_thread_mdelay(BATTERY_SAMPLE_INTERVAL);
        }
    }

    *raw_average = raw_sum / BATTERY_SAMPLE_COUNT;

    /* Keep cV precision until after averaging the 12-bit conversion results. */
    *voltage_cvolt = (rt_uint16_t)(((rt_uint64_t)raw_sum * 330u * 11u) /
                                   (BATTERY_SAMPLE_COUNT * 4096u));
    return RT_EOK;
}

static void battery_thread_entry(void *parameter)
{
    rt_uint16_t voltage_cvolt;
    rt_uint32_t raw_average;
    rt_err_t result;

    (void)parameter;
    while (1)
    {
        result = battery_read_average(&voltage_cvolt, &raw_average);
        if (result != RT_EOK)
        {
            control_task_invalidate_battery();
            LOG_E("ADC2 channel %u read failed", BATTERY_ADC_CHANNEL);
            if (!battery_first_published)
            {
                battery_first_result = result;
                rt_sem_release(&battery_ready_sem);
            }
            return;
        }

        result = control_task_publish_battery(voltage_cvolt);
        if (result != RT_EOK)
        {
            control_task_invalidate_battery();
            LOG_E("battery snapshot publish failed: %d", result);
            if (!battery_first_published)
            {
                battery_first_result = result;
                rt_sem_release(&battery_ready_sem);
            }
            return;
        }

        if (!battery_first_published)
        {
            battery_first_result = RT_EOK;
            battery_first_published = RT_TRUE;
            rt_sem_release(&battery_ready_sem);
        }
        LOG_D("adc2 ch=%u raw_avg=%u battery average=%u cV",
              (unsigned int)BATTERY_ADC_CHANNEL,
              (unsigned int)raw_average,
              (unsigned int)voltage_cvolt);
    }
}

rt_err_t battery_task_init(void)
{
    rt_err_t result;
    rt_thread_t thread;

    battery_adc = (rt_adc_device_t)rt_device_find(BATTERY_ADC_NAME);
    if (battery_adc == RT_NULL)
    {
        LOG_E("ADC device %s not found", BATTERY_ADC_NAME);
        return -RT_ENOSYS;
    }

    result = board_adc2_prepare();
    if (result != RT_EOK)
    {
        return result;
    }

    result = rt_device_open((rt_device_t)battery_adc, RT_DEVICE_OFLAG_RDWR);
    if (result != RT_EOK)
    {
        LOG_E("ADC device open failed: %d", result);
        return result;
    }

    result = rt_adc_enable(battery_adc, BATTERY_ADC_CHANNEL);
    if (result != RT_EOK)
    {
        LOG_E("ADC channel enable failed: %d", result);
        (void)rt_device_close((rt_device_t)battery_adc);
        return result;
    }

    result = rt_sem_init(&battery_ready_sem, "batt_rdy", 0, RT_IPC_FLAG_FIFO);
    if (result != RT_EOK)
    {
        (void)rt_adc_disable(battery_adc, BATTERY_ADC_CHANNEL);
        (void)rt_device_close((rt_device_t)battery_adc);
        return result;
    }

    thread = rt_thread_create("battery",
                              battery_thread_entry,
                              RT_NULL,
                              768,
                              18,
                              10);
    if (thread == RT_NULL)
    {
        (void)rt_sem_detach(&battery_ready_sem);
        (void)rt_adc_disable(battery_adc, BATTERY_ADC_CHANNEL);
        (void)rt_device_close((rt_device_t)battery_adc);
        return -RT_ENOMEM;
    }

    result = rt_thread_startup(thread);
    if (result != RT_EOK)
    {
        (void)rt_thread_delete(thread);
        (void)rt_sem_detach(&battery_ready_sem);
        (void)rt_adc_disable(battery_adc, BATTERY_ADC_CHANNEL);
        (void)rt_device_close((rt_device_t)battery_adc);
        return result;
    }

    result = rt_sem_take(&battery_ready_sem,
                         rt_tick_from_millisecond(BATTERY_FIRST_WAIT_MS));
    if (result != RT_EOK)
    {
        LOG_E("first battery average timed out");
        return result;
    }

    return battery_first_result;
}
