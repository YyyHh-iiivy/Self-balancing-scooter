#ifndef TEST_BOARD_H
#define TEST_BOARD_H
#include "rtthread.h"
typedef struct { uint32_t CCER, CCR1, CCR2, CCR3, CCR4, CR1, EGR; } TestTimer;
typedef struct { uint32_t IDR; } TestGPIO;
typedef struct { uint32_t CFGR; } TestRCC;
extern TestTimer test_timer;
extern TestGPIO test_gpio_a, test_gpio_b, test_gpio_c;
extern TestRCC test_rcc;
#define TIM3 (&test_timer)
#define GPIOA (&test_gpio_a)
#define GPIOB (&test_gpio_b)
#define GPIOC (&test_gpio_c)
#define RCC (&test_rcc)
#define GPIO_PIN_0 1u
#define GPIO_PIN_1 2u
#define GPIO_PIN_6 64u
#define GPIO_PIN_7 128u
#define GPIO_PIN_13 8192u
#define GPIO_PIN_RESET 0
#define GPIO_MODE_OUTPUT_PP 1
#define GPIO_MODE_AF_PP 2
#define GPIO_SPEED_FREQ_HIGH 3
#define GET_PIN(port, pin) (pin)
#define __HAL_RCC_GPIOA_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOB_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOC_CLK_ENABLE() ((void)0)
#define __HAL_RCC_AFIO_CLK_ENABLE() ((void)0)
#define __HAL_RCC_TIM3_CLK_ENABLE() ((void)0)
#define __HAL_RCC_TIM3_FORCE_RESET() ((void)0)
#define __HAL_RCC_TIM3_RELEASE_RESET() ((void)0)
#define __HAL_AFIO_REMAP_TIM3_DISABLE() ((void)0)
#define RCC_CFGR_PPRE1 (7u << 8)
#define TIM_COUNTERMODE_UP 0
#define TIM_CLOCKDIVISION_DIV1 0
#define TIM_AUTORELOAD_PRELOAD_ENABLE 1
#define TIM_OCMODE_PWM1 6
#define TIM_OCPOLARITY_HIGH 0
#define TIM_OCFAST_DISABLE 0
#define TIM_CHANNEL_1 0
#define TIM_CHANNEL_2 4
#define TIM_CHANNEL_3 8
#define TIM_CHANNEL_4 12
#define TIM_EGR_UG 1
#define TIM_CR1_CEN 1
#define TIM_CR1_UDIS 2
#define TIM_CCER_CC1E 1
#define TIM_CCER_CC2E 16
#define TIM_CCER_CC3E 256
#define TIM_CCER_CC4E 4096
#define HAL_OK 0
typedef struct { uint32_t Pin, Mode, Speed; } GPIO_InitTypeDef;
typedef struct { uint32_t OCMode, OCPolarity, Pulse, OCFastMode; } TIM_OC_InitTypeDef;
typedef struct {
    TestTimer *Instance;
    struct { uint32_t Prescaler, CounterMode, Period, ClockDivision, AutoReloadPreload; } Init;
} TIM_HandleTypeDef;
extern int test_hal_result;
extern uint32_t test_pclk1_hz;
typedef struct { uint32_t CYCCNT, CTRL; } TestDWT;
typedef struct { uint32_t DEMCR; } TestCoreDebug;
extern TestDWT test_dwt;
extern TestCoreDebug test_core_debug;
#define DWT (&test_dwt)
#define CoreDebug (&test_core_debug)
#define CoreDebug_DEMCR_TRCENA_Msk 1u
#define DWT_CTRL_CYCCNTENA_Msk 1u
#define SystemCoreClock 72000000u
static inline uint32_t HAL_RCC_GetPCLK1Freq(void) { return test_pclk1_hz; }
static inline int HAL_TIM_PWM_Init(TIM_HandleTypeDef *t) { (void)t; return test_hal_result; }
static inline int HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef *t, TIM_OC_InitTypeDef *o,
                                           unsigned int channel)
{ (void)t; (void)o; (void)channel; return test_hal_result; }
static inline void HAL_GPIO_Init(TestGPIO *p, GPIO_InitTypeDef *g) { (void)p; (void)g; }
static inline void HAL_GPIO_WritePin(TestGPIO *p, unsigned int pins, int val)
{ (void)p; (void)pins; (void)val; }
#endif
