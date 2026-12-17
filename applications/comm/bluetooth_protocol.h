#ifndef BALANCECAR_BLUETOOTH_PROTOCOL_H
#define BALANCECAR_BLUETOOTH_PROTOCOL_H
#include <rtthread.h>

typedef struct
{
    int speed_mm_s;
    int in_frame;
    rt_tick_t last_tick;
} bluetooth_parser_t;

typedef struct
{
    rt_int8_t direction;
    rt_int16_t speed_mm_s;
    rt_int16_t turn_pwm;
} bluetooth_command_t;

void bluetooth_parser_init(bluetooth_parser_t *parser);
/* Returns 1 for a command (including neutral), 0 for ignored framing/whitespace.
 * Parameter frames are discarded in full; they never change PID gains. */
int bluetooth_parse_byte(bluetooth_parser_t *parser, rt_uint8_t byte,
                          rt_tick_t received_tick, bluetooth_command_t *out);
#endif
