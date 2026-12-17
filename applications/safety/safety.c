#include <rtdevice.h>
#include <rthw.h>
#include <board.h>
#include "safety.h"
#include "../control/control_state.h"
#include "../control/balance_config.h"

static TIM_HandleTypeDef motor_timer;
static volatile rt_bool_t motor_ready;
static volatile rt_bool_t output_active;
static volatile rt_tick_t output_tick;
static volatile rt_uint32_t safety_fault_code;
static rt_uint32_t motor_pwm_period;

/* No blocking, logging or HAL calls: also used by the SysTick hook. */
static void motor_off(void)
{
    TIM3->CCER = 0;
    TIM3->CCR1 = TIM3->CCR2 = TIM3->CCR3 = TIM3->CCR4 = 0;
    output_active = RT_FALSE;
}

static void safety_tick(void)
{
    if (!motor_ready || !output_active) return;
    if ((GPIOC->IDR & GPIO_PIN_13) != 0)
        motor_off();
    else if ((rt_tick_t)(rt_tick_get() - output_tick) >=
             rt_tick_from_millisecond(BALANCE_OUTPUT_LEASE_MS))
    {
        motor_off();
        if (safety_fault_code == 0)
            safety_fault_code = CONTROL_FAULT_OUTPUT_TIMEOUT;
    }
}

rt_err_t safety_init(void)
{
    GPIO_InitTypeDef gpio = {0};
    TIM_OC_InitTypeDef oc = {0};
    rt_uint32_t timer_clock, channel;

    if (motor_ready) return -RT_EBUSY;
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_TIM3_FORCE_RESET();
    __HAL_RCC_TIM3_RELEASE_RESET();
    motor_off();
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0 | GPIO_PIN_1, GPIO_PIN_RESET);
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    HAL_GPIO_Init(GPIOA, &gpio);
    gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    HAL_GPIO_Init(GPIOB, &gpio);
    /* Reference KEY2_STATE: high=STOP, low=RUN; disconnected input stops. */
    rt_pin_mode(GET_PIN(C, 13), PIN_MODE_INPUT_PULLUP);

    timer_clock = HAL_RCC_GetPCLK1Freq();
    if ((RCC->CFGR & RCC_CFGR_PPRE1) != 0) timer_clock *= 2u;
    /* The HSI-based BSP runs at 64 MHz; other boards may use 72 MHz HSE.
     * Keep a 10 kHz carrier, and preserve the controller's 7200-count scale. */
    motor_pwm_period = timer_clock / BALANCE_PWM_CARRIER_HZ;
    if (timer_clock % BALANCE_PWM_CARRIER_HZ != 0 ||
        motor_pwm_period < 2u || motor_pwm_period > 65535u)
    {
        rt_kprintf("PWM clock unsupported: TIM3=%u Hz\n", (unsigned int)timer_clock);
        return -RT_ERROR;
    }
    motor_timer.Instance = TIM3;
    motor_timer.Init.Prescaler = 0;
    motor_timer.Init.CounterMode = TIM_COUNTERMODE_UP;
    motor_timer.Init.Period = motor_pwm_period - 1u;
    motor_timer.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    motor_timer.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&motor_timer) != HAL_OK) return -RT_ERROR;
    oc.OCMode = TIM_OCMODE_PWM1;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.Pulse = 0;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    for (channel = TIM_CHANNEL_1; channel <= TIM_CHANNEL_4; channel += 4u)
        if (HAL_TIM_PWM_ConfigChannel(&motor_timer, &oc, channel) != HAL_OK)
            return -RT_ERROR;

    __HAL_AFIO_REMAP_TIM3_DISABLE();
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    HAL_GPIO_Init(GPIOA, &gpio);
    gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    HAL_GPIO_Init(GPIOB, &gpio);
    TIM3->EGR = TIM_EGR_UG;
    TIM3->CR1 |= TIM_CR1_CEN;
    motor_ready = RT_TRUE;
    rt_tick_sethook(safety_tick);
    rt_kprintf("PWM ready: TIM3=%u Hz ARR=%u carrier=%u Hz\n",
               (unsigned int)timer_clock, (unsigned int)motor_timer.Init.Period,
               (unsigned int)BALANCE_PWM_CARRIER_HZ);
    return RT_EOK;
}

rt_bool_t safety_motor_allowed(void)
{
    return motor_ready && safety_fault_code == 0 &&
           (GPIOC->IDR & GPIO_PIN_13) == 0;
}

rt_bool_t safety_motor_running(void)
{
    return output_active;
}

void safety_motor_disable(void)
{
    rt_base_t level = rt_hw_interrupt_disable();
    if (motor_ready) motor_off();
    rt_hw_interrupt_enable(level);
}

void safety_request_fault(rt_uint32_t fault_code)
{
    rt_base_t level = rt_hw_interrupt_disable();
    if (motor_ready) motor_off();
    if (safety_fault_code == 0) safety_fault_code = fault_code;
    rt_hw_interrupt_enable(level);
}

rt_bool_t safety_fault_active(void)
{
    return safety_fault_code != 0;
}

rt_uint32_t safety_get_fault(void)
{
    return safety_fault_code;
}

static rt_uint32_t pwm_to_compare(rt_uint32_t logical_value)
{
    return logical_value * motor_pwm_period / BALANCE_PWM_PERIOD;
}

rt_err_t safety_motor_write(int left, int right)
{
    rt_base_t level = rt_hw_interrupt_disable();
    if (!safety_motor_allowed())
    {
        if (motor_ready) motor_off();
        rt_hw_interrupt_enable(level);
        return -RT_EBUSY;
    }
    if (left < -BALANCE_PWM_LIMIT || left > BALANCE_PWM_LIMIT ||
        right < -BALANCE_PWM_LIMIT || right > BALANCE_PWM_LIMIT)
    {
        motor_off();
        rt_hw_interrupt_enable(level);
        return -RT_EINVAL;
    }
    /* HAL Set_Pwm mapping, with opposite electrical directions for the wheels.
     * Preloaded CCRs transfer together on the next 10 kHz update event. */
    TIM3->CR1 |= TIM_CR1_UDIS;
    TIM3->CCR1 = pwm_to_compare(left > 0 ? BALANCE_PWM_PERIOD : BALANCE_PWM_PERIOD + left);
    TIM3->CCR2 = pwm_to_compare(left > 0 ? BALANCE_PWM_PERIOD - left : BALANCE_PWM_PERIOD);
    TIM3->CCR3 = pwm_to_compare(right > 0 ? BALANCE_PWM_PERIOD - right : BALANCE_PWM_PERIOD);
    TIM3->CCR4 = pwm_to_compare(right > 0 ? BALANCE_PWM_PERIOD : BALANCE_PWM_PERIOD + right);
    TIM3->CR1 &= ~TIM_CR1_UDIS;
    output_tick = rt_tick_get();
    output_active = RT_TRUE;
    TIM3->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E;
    rt_hw_interrupt_enable(level);
    return RT_EOK;
}
