#ifndef BALANCECAR_ENCODER_H
#define BALANCECAR_ENCODER_H
#include <rtthread.h>

typedef struct
{
    rt_int16_t left_delta;
    rt_int16_t right_delta;
} encoder_delta_t;

typedef struct
{
    float left_mm_s;
    float right_mm_s;
} encoder_speed_t;

rt_err_t encoder_calculate_speed(const encoder_delta_t *delta,
                                  rt_tick_t interval_ticks,
                                  encoder_speed_t *speed);

rt_err_t encoder_init(void);
rt_err_t encoder_read(encoder_delta_t *delta);
rt_err_t encoder_clear(void);


#endif
