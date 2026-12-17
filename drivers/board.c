/*
 * Copyright (c) 2006-2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2026-10-15     RealThread   first version
 */

#include <rtthread.h>
#include <board.h>
#include <drv_common.h>

#ifdef BSP_USING_ADC2
/* Borrow the BSP driver's persistent handle; do not create a second ADC owner. */
static ADC_HandleTypeDef *board_adc2_handle;

void HAL_ADC_MspInit(ADC_HandleTypeDef *hadc)
{
    GPIO_InitTypeDef gpio = {0};
    RCC_PeriphCLKInitTypeDef clock = {0};

    if (hadc->Instance != ADC2)
    {
        return;
    }

    board_adc2_handle = RT_NULL;
    clock.PeriphClockSelection = RCC_PERIPHCLK_ADC;
    clock.AdcClockSelection = RCC_ADCPCLK2_DIV8;
    if (HAL_RCCEx_PeriphCLKConfig(&clock) != HAL_OK)
    {
        return;
    }

    __HAL_RCC_ADC2_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_1;
    gpio.Mode = GPIO_MODE_ANALOG;
    HAL_GPIO_Init(GPIOC, &gpio);
    board_adc2_handle = hadc;
}

rt_err_t board_adc2_prepare(void)
{
    /* Call once after ADC2 registration and before enabling its sampling task. */
    if (board_adc2_handle == RT_NULL)
    {
        rt_kprintf("ADC2 board initialization failed\n");
        return -RT_ERROR;
    }

    if (HAL_ADCEx_Calibration_Start(board_adc2_handle) != HAL_OK)
    {
        rt_kprintf("ADC2 calibration failed\n");
        return -RT_ERROR;
    }

    return RT_EOK;
}
#endif /* BSP_USING_ADC2 */

RT_WEAK void rt_hw_board_init()
{
    extern void hw_board_init(char *clock_src, int32_t clock_src_freq, int32_t clock_target_freq);

    /* Heap initialization */
#if defined(RT_USING_HEAP)
    rt_system_heap_init((void *) HEAP_BEGIN, (void *) HEAP_END);
#endif

    hw_board_init(BSP_CLOCK_SOURCE, BSP_CLOCK_SOURCE_FREQ_MHZ, BSP_CLOCK_SYSTEM_FREQ_MHZ);

    /* Set the shell console output device */
#if defined(RT_USING_DEVICE) && defined(RT_USING_CONSOLE)
    rt_console_set_device(RT_CONSOLE_DEVICE_NAME);
#endif

    /* Board underlying hardware initialization */
#ifdef RT_USING_COMPONENTS_INIT
    rt_components_board_init();
#endif

}
