#ifndef TEST_RTDEVICE_H
#define TEST_RTDEVICE_H
#include "rtthread.h"
#define PIN_MODE_INPUT_PULLUP 1
#define PIN_IRQ_MODE_FALLING 1
#define PIN_IRQ_ENABLE 1
#define PIN_IRQ_DISABLE 0
#define RT_DEVICE_CTRL_CONFIG 1
#define RT_DEVICE_OFLAG_RDWR 3
#define RT_DEVICE_FLAG_INT_RX 0x100
#define BAUD_RATE_9600 9600u
typedef void *rt_device_t;
struct serial_configure { rt_uint32_t baud_rate; rt_uint16_t bufsz; };
#define RT_SERIAL_CONFIG_DEFAULT {115200u, 64}
rt_device_t rt_device_find(const char *name);
rt_err_t rt_device_control(rt_device_t dev, int cmd, void *arg);
rt_err_t rt_device_set_rx_indicate(rt_device_t dev, rt_err_t (*fn)(rt_device_t, rt_size_t));
rt_err_t rt_device_open(rt_device_t dev, rt_uint16_t flags);
rt_err_t rt_device_close(rt_device_t dev);
rt_size_t rt_device_read(rt_device_t dev, rt_off_t pos, void *buf, rt_size_t size);
#define MSH_CMD_EXPORT(fn, desc) \
    static void (*const test_export_##fn)(void) __attribute__((used)) = fn
static inline void rt_pin_mode(int pin, int mode) { (void)pin; (void)mode; }
static inline rt_err_t rt_pin_attach_irq(int pin, int mode, void (*fn)(void *), void *p)
{ (void)pin; (void)mode; (void)fn; (void)p; return RT_EOK; }
static inline rt_err_t rt_pin_irq_enable(int pin, int mode)
{ (void)pin; (void)mode; return RT_EOK; }
#endif
