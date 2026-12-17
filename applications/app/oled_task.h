#ifndef BALANCECAR_OLED_TASK_H
#define BALANCECAR_OLED_TASK_H
#include <rtthread.h>
rt_err_t oled_task_start(void);
void oled_show_startup_error(int error);
#endif
