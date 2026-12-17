#ifndef BALANCECAR_OLED_VIEW_H
#define BALANCECAR_OLED_VIEW_H
#include "../control/control_state.h"

typedef struct
{
    float q[4];
    float pitch, roll, yaw;
    rt_tick_t sample_tick;
    int valid;
} oled_attitude_t;

/* Independent, display-only observer; never writes control state or reads hardware. */
void oled_attitude_update(oled_attitude_t *a, const control_status_snapshot_t *s, rt_tick_t now);
void oled_format_lines(char lines[5][22], const control_status_snapshot_t *s,
                        const battery_snapshot_t *b, const oled_attitude_t *a,
                        rt_tick_t now, int stop, unsigned int safety_fault, int startup_error);
/* HAL reference page/bit orientation. Buffer is [page][column]. */
void oled_render(unsigned char pixels[8][128], const char lines[5][22]);
#endif
