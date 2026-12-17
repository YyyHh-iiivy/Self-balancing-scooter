#include <board.h>
#include "stm32f1xx_hal.h"
#include <string.h>
#include "encoder.h"

static TIM_HandleTypeDef htim4_encoder;
static TIM_HandleTypeDef htim8_encoder;
static rt_bool_t encoder_ready = 0;
static rt_uint16_t last_left;
static rt_uint16_t last_right;
static encoder_delta_t encoder_data;

/*
速度(mm/s) =
增量 × RT_TICK_PER_SECOND / interval_ticks
× π × 67
÷ 4 ÷ 30 ÷ 500
*/
rt_err_t encoder_calculate_speed(const encoder_delta_t *delta, rt_tick_t interval_ticks, encoder_speed_t *speed)
{
    if (interval_ticks == 0 || delta == RT_NULL || speed == RT_NULL)
    {
        return -RT_EINVAL;
    }
    float scale;

    scale = ((float)RT_TICK_PER_SECOND / (float)interval_ticks)
          * 3.1415926535897f * 67.0f / 4.0f / 30.0f / 500.0f;

    speed->left_mm_s = (float)delta->left_delta * scale;
    speed->right_mm_s = (float)delta->right_delta * scale;
    return RT_EOK;
}

// 这是 HAL 提供的底层初始化回调。HAL_TIM_Encoder_Init() 内部会调用它
void HAL_TIM_Encoder_MspInit(TIM_HandleTypeDef *htim)
{
    GPIO_InitTypeDef gpio = {0};

    if (htim->Instance == TIM4)
    {
        __HAL_RCC_TIM4_CLK_ENABLE();
        __HAL_RCC_GPIOB_CLK_ENABLE();

        gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
        gpio.Mode = GPIO_MODE_INPUT;
        gpio.Pull = GPIO_NOPULL;
        HAL_GPIO_Init(GPIOB, &gpio);
    }
    else if (htim->Instance == TIM8)
    {
        __HAL_RCC_TIM8_CLK_ENABLE();
        __HAL_RCC_GPIOC_CLK_ENABLE();

        gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
        gpio.Mode = GPIO_MODE_INPUT;
        gpio.Pull = GPIO_NOPULL;
        HAL_GPIO_Init(GPIOC, &gpio);
    }
}

static void encoder_fill_config(TIM_HandleTypeDef *htim)
{
    htim->Init.Prescaler = 0;
    htim->Init.CounterMode = TIM_COUNTERMODE_UP;
    htim->Init.Period = 0xFFFF;
    htim->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    htim->Init.RepetitionCounter = 0;
}

rt_err_t encoder_init(void)
{
    TIM_Encoder_InitTypeDef config = {0};
    memset(&encoder_data,0,sizeof(encoder_data));

    if (encoder_ready)
    {
        rt_kprintf("encoder already initialized\n");
        return 0;
    }

    config.EncoderMode = TIM_ENCODERMODE_TI12;
    config.IC1Polarity = TIM_ICPOLARITY_RISING;
    config.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    config.IC1Prescaler = TIM_ICPSC_DIV1;
    config.IC1Filter = 10;
    config.IC2Polarity = TIM_ICPOLARITY_RISING;
    config.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    config.IC2Prescaler = TIM_ICPSC_DIV1;
    config.IC2Filter = 10;

    htim4_encoder.Instance = TIM4;
    encoder_fill_config(&htim4_encoder);

    if (HAL_TIM_Encoder_Init(&htim4_encoder, &config) != HAL_OK)
    {
        rt_kprintf("TIM4 encoder init failed\n");
        return -1;
    }

    htim8_encoder.Instance = TIM8;
    encoder_fill_config(&htim8_encoder);

    if (HAL_TIM_Encoder_Init(&htim8_encoder, &config) != HAL_OK)
    {
        rt_kprintf("TIM8 encoder init failed\n");
        return -1;
    }

    if (HAL_TIM_Encoder_Start(&htim4_encoder, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_Encoder_Start(&htim4_encoder, TIM_CHANNEL_2) != HAL_OK ||
        HAL_TIM_Encoder_Start(&htim8_encoder, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_Encoder_Start(&htim8_encoder, TIM_CHANNEL_2) != HAL_OK)
    {
        rt_kprintf("encoder start failed\n");
        return -1;
    }

    __HAL_TIM_SET_COUNTER(&htim4_encoder, 0);
    __HAL_TIM_SET_COUNTER(&htim8_encoder, 0);
    last_left = 0;
    last_right = 0;
    encoder_ready = RT_TRUE;

    rt_kprintf("encoder ready: TIM4 PB6/PB7, TIM8 PC6/PC7\n");
    return 0;
}


rt_err_t encoder_clear(void)
{
    if (!encoder_ready)
    {
        rt_kprintf("run encoder_init first\n");
        return -1;
    }

    __HAL_TIM_SET_COUNTER(&htim4_encoder, 0);
    __HAL_TIM_SET_COUNTER(&htim8_encoder, 0);
    last_left = 0;
    last_right = 0;
    rt_kprintf("encoder counters cleared\n");
    return 0;
}

rt_err_t encoder_read(encoder_delta_t *delta)
{
    rt_uint16_t left;
    rt_uint16_t right;

    if (delta == RT_NULL)
    {
        return -RT_EINVAL;
    }

    if (!encoder_ready)
    {
        return -RT_ERROR;
    }

    left = (rt_uint16_t)__HAL_TIM_GET_COUNTER(&htim4_encoder);
    right = (rt_uint16_t)__HAL_TIM_GET_COUNTER(&htim8_encoder);

    delta->left_delta = (rt_int16_t)(left - last_left);
    delta->right_delta = -(rt_int16_t)(right - last_right);

//    rt_kprintf( "left_delta=%d right_delta=%d\n",
//               (int)delta->left_delta,
//               (int)delta->right_delta);

    last_left = left;
    last_right = right;

    return RT_EOK;
}
