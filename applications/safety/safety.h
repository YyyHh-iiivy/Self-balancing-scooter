#ifndef BALANCECAR_SAFETY_H
#define BALANCECAR_SAFETY_H

#include <rtthread.h>

rt_err_t safety_init(void);
rt_bool_t safety_motor_allowed(void);
rt_bool_t safety_motor_running(void);
void safety_motor_disable(void);
void safety_request_fault(rt_uint32_t fault_code);
rt_bool_t safety_fault_active(void);
rt_uint32_t safety_get_fault(void);
/* Only the control thread calls this; each accepted output expires after 15 ms. */
rt_err_t safety_motor_write(int left, int right);
#endif
