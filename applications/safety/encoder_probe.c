//#include <rtthread.h>
//#include <board.h>
//#include "stm32f1xx_hal.h"
//
//static TIM_HandleTypeDef htim4_encoder;
//static TIM_HandleTypeDef htim8_encoder;
//static rt_bool_t encoder_ready;
//static rt_uint16_t last_left;
//static rt_uint16_t last_right;
//
//// 这是 HAL 提供的底层初始化回调。HAL_TIM_Encoder_Init() 内部会调用它
//void HAL_TIM_Encoder_MspInit(TIM_HandleTypeDef *htim)
//{
//    GPIO_InitTypeDef gpio = {0};
//
//    if (htim->Instance == TIM4)
//    {
//        __HAL_RCC_TIM4_CLK_ENABLE();
//        __HAL_RCC_GPIOB_CLK_ENABLE();
//
//        gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
//        gpio.Mode = GPIO_MODE_INPUT;
//        gpio.Pull = GPIO_NOPULL;
//        HAL_GPIO_Init(GPIOB, &gpio);
//    }
//    else if (htim->Instance == TIM8)
//    {
//        __HAL_RCC_TIM8_CLK_ENABLE();
//        __HAL_RCC_GPIOC_CLK_ENABLE();
//
//        gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
//        gpio.Mode = GPIO_MODE_INPUT;
//        gpio.Pull = GPIO_NOPULL;
//        HAL_GPIO_Init(GPIOC, &gpio);
//    }
//}
//
//static void encoder_fill_config(TIM_HandleTypeDef *htim)
//{
//    htim->Init.Prescaler = 0;
//    htim->Init.CounterMode = TIM_COUNTERMODE_UP;
//    htim->Init.Period = 0xFFFF;
//    htim->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
//    htim->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
//    htim->Init.RepetitionCounter = 0;
//}
//
//static int encoder_init(int argc, char **argv)
//{
//    TIM_Encoder_InitTypeDef config = {0};
//
//    (void)argc;
//    (void)argv;
//
//    if (encoder_ready)
//    {
//        rt_kprintf("encoder already initialized\n");
//        return 0;
//    }
//
//    config.EncoderMode = TIM_ENCODERMODE_TI12;
//    config.IC1Polarity = TIM_ICPOLARITY_RISING;
//    config.IC1Selection = TIM_ICSELECTION_DIRECTTI;
//    config.IC1Prescaler = TIM_ICPSC_DIV1;
//    config.IC1Filter = 10;
//    config.IC2Polarity = TIM_ICPOLARITY_RISING;
//    config.IC2Selection = TIM_ICSELECTION_DIRECTTI;
//    config.IC2Prescaler = TIM_ICPSC_DIV1;
//    config.IC2Filter = 10;
//
//    htim4_encoder.Instance = TIM4;
//    encoder_fill_config(&htim4_encoder);
//
//    if (HAL_TIM_Encoder_Init(&htim4_encoder, &config) != HAL_OK)
//    {
//        rt_kprintf("TIM4 encoder init failed\n");
//        return -1;
//    }
//
//    htim8_encoder.Instance = TIM8;
//    encoder_fill_config(&htim8_encoder);
//
//    if (HAL_TIM_Encoder_Init(&htim8_encoder, &config) != HAL_OK)
//    {
//        rt_kprintf("TIM8 encoder init failed\n");
//        return -1;
//    }
//
//    if (HAL_TIM_Encoder_Start(&htim4_encoder, TIM_CHANNEL_1) != HAL_OK ||
//        HAL_TIM_Encoder_Start(&htim4_encoder, TIM_CHANNEL_2) != HAL_OK ||
//        HAL_TIM_Encoder_Start(&htim8_encoder, TIM_CHANNEL_1) != HAL_OK ||
//        HAL_TIM_Encoder_Start(&htim8_encoder, TIM_CHANNEL_2) != HAL_OK)
//    {
//        rt_kprintf("encoder start failed\n");
//        return -1;
//    }
//
//    __HAL_TIM_SET_COUNTER(&htim4_encoder, 0);
//    __HAL_TIM_SET_COUNTER(&htim8_encoder, 0);
//    last_left = 0;
//    last_right = 0;
//    encoder_ready = RT_TRUE;
//
//    rt_kprintf("encoder probe ready: TIM4 PB6/PB7, TIM8 PC6/PC7\n");
//    return 0;
//}
//MSH_CMD_EXPORT(encoder_init, initialize temporary encoder probe);
//
//static int encoder_clear(int argc, char **argv)
//{
//    (void)argc;
//    (void)argv;
//
//    if (!encoder_ready)
//    {
//        rt_kprintf("run encoder_init first\n");
//        return -1;
//    }
//
//    __HAL_TIM_SET_COUNTER(&htim4_encoder, 0);
//    __HAL_TIM_SET_COUNTER(&htim8_encoder, 0);
//    last_left = 0;
//    last_right = 0;
//    rt_kprintf("encoder counters cleared\n");
//    return 0;
//}
//MSH_CMD_EXPORT(encoder_clear, clear encoder counters);
//
//static int encoder_read(int argc, char **argv)
//{
//    rt_uint16_t left;
//    rt_uint16_t right;
//    rt_int16_t left_delta;
//    rt_int16_t right_delta;
//
//    (void)argc;
//    (void)argv;
//
//    if (!encoder_ready)
//    {
//        rt_kprintf("run encoder_init first\n");
//        return -1;
//    }
//
//    left = (rt_uint16_t)__HAL_TIM_GET_COUNTER(&htim4_encoder);
//    right = (rt_uint16_t)__HAL_TIM_GET_COUNTER(&htim8_encoder);
//
//    left_delta = (rt_int16_t)(left - last_left);
//    right_delta = (rt_int16_t)(right - last_right);
//
//    rt_kprintf("left_raw=%u left_delta=%d right_raw=%u "
//               "right_delta_raw=%d right_delta_forward=%d\n",
//               (unsigned int)left,
//               (int)left_delta,
//               (unsigned int)right,
//               (int)right_delta,
//               (int)(-right_delta));
//
//    last_left = left;
//    last_right = right;
//    return 0;
//}
//MSH_CMD_EXPORT(encoder_read, read encoder counters and deltas);
