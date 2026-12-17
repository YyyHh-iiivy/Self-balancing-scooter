#include "bluetooth_protocol.h"
#include "../control/balance_config.h"

void bluetooth_parser_init(bluetooth_parser_t *parser)
{
    parser->speed_mm_s = BALANCE_REMOTE_SPEED_DEFAULT;
    parser->in_frame = 0;
    parser->last_tick = 0;
}

int bluetooth_parse_byte(bluetooth_parser_t *parser, rt_uint8_t byte,
                          rt_tick_t received_tick, bluetooth_command_t *out)
{
    out->direction = 0;
    out->speed_mm_s = 0;
    out->turn_pwm = 0;
    if (parser->in_frame)
    {
        int expired = (rt_tick_t)(received_tick - parser->last_tick) >
                       rt_tick_from_millisecond(BALANCE_COMMAND_TIMEOUT_MS);
        parser->last_tick = received_tick;
        if (byte == '}' || expired) parser->in_frame = 0;
        /* After an interrupted frame, discard the first new byte too. */
        return expired ? 1 : 0;
    }
    parser->last_tick = received_tick;
    if (byte == '{')
    {
        parser->in_frame = 1;
        return 1;
    }
    if (byte == '\r' || byte == '\n' || byte == '\t' || byte == ' ')
        return 0;
    /* Same flag mapping as HAL USART3, including the legacy binary MiniBalance app. */
    if (byte == 'A' || byte == 0x01) out->direction = 1;
    else if (byte == 'E' || byte == 0x05) out->direction = -1;
    else if (byte == 'B' || byte == 'C' || byte == 'D' ||
             byte == 0x02 || byte == 0x03 || byte == 0x04)
        out->turn_pwm = BALANCE_REMOTE_TURN_PWM;
    else if (byte == 'F' || byte == 'G' || byte == 'H' ||
             byte == 0x06 || byte == 0x07 || byte == 0x08)
        out->turn_pwm = -BALANCE_REMOTE_TURN_PWM;
    else if (byte == 'X')
    {
        parser->speed_mm_s += BALANCE_REMOTE_SPEED_STEP;
        if (parser->speed_mm_s > BALANCE_REMOTE_SPEED_MAX)
            parser->speed_mm_s = BALANCE_REMOTE_SPEED_MAX;
    }
    else if (byte == 'Y')
    {
        parser->speed_mm_s -= BALANCE_REMOTE_SPEED_STEP;
        if (parser->speed_mm_s < BALANCE_REMOTE_SPEED_MIN)
            parser->speed_mm_s = BALANCE_REMOTE_SPEED_MIN;
    }
    /* Z/0x00 and unknown bytes neutralize motion. X/Y change speed then neutralize. */
    if (out->direction) out->speed_mm_s = parser->speed_mm_s;
    return 1;
}
