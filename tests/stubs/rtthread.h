#ifndef TEST_RTTHREAD_H
#define TEST_RTTHREAD_H
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#define rt_snprintf snprintf
typedef uint8_t rt_uint8_t;
typedef int8_t rt_int8_t;
typedef uint16_t rt_uint16_t;
typedef int16_t rt_int16_t;
typedef uint32_t rt_uint32_t;
typedef uint32_t rt_tick_t;
typedef int rt_bool_t;
typedef int rt_err_t;
typedef int rt_base_t;
typedef uint32_t rt_size_t;
typedef int32_t rt_off_t;
typedef void *rt_thread_t;
struct rt_semaphore { int value; };
#define RT_TRUE 1
#define RT_FALSE 0
#define RT_EOK 0
#define RT_ERROR 1
#define RT_EBUSY 7
#define RT_EINVAL 10
#define RT_ENOMEM 5
#define RT_ENOSYS 6
#define RT_EIO 8
#define RT_ETIMEOUT 2
#define RT_NULL ((void *)0)
#define RT_WAITING_NO 0
#define RT_WAITING_FOREVER (-1)
#define RT_TICK_PER_SECOND 1000u
#define RT_IPC_FLAG_FIFO 0
#define rt_memset memset
static inline int rt_kprintf(const char *format, ...) { (void)format; return 0; }
extern rt_tick_t test_tick;
extern void (*test_tick_hook)(void);
static inline rt_tick_t rt_tick_get(void) { return test_tick; }
static inline rt_tick_t rt_tick_from_millisecond(int ms) { return ms; }
static inline void rt_tick_sethook(void (*hook)(void)) { test_tick_hook = hook; }
rt_err_t rt_sem_take(struct rt_semaphore *sem, rt_tick_t timeout);
#ifdef TEST_UART3_RUNTIME
rt_err_t rt_sem_init(struct rt_semaphore *s, const char *n, int v, int f);
rt_err_t rt_sem_release(struct rt_semaphore *s);
rt_err_t rt_sem_detach(struct rt_semaphore *s);
rt_thread_t rt_thread_create(const char *n, void (*fn)(void *), void *p,
                             unsigned int stack, int pri, int slice);
rt_err_t rt_thread_startup(rt_thread_t t);
rt_err_t rt_thread_delete(rt_thread_t t);
void rt_thread_mdelay(int ms);
#else
static inline rt_err_t rt_sem_init(struct rt_semaphore *s, const char *n, int v, int f)
{ (void)n; (void)f; s->value = v; return RT_EOK; }
static inline rt_err_t rt_sem_release(struct rt_semaphore *s) { s->value++; return RT_EOK; }
static inline rt_thread_t rt_thread_create(const char *n, void (*fn)(void *), void *p,
                                         unsigned int stack, int pri, int slice)
{ (void)n; (void)fn; (void)p; (void)stack; (void)pri; (void)slice; return RT_NULL; }
static inline rt_err_t rt_thread_startup(rt_thread_t t) { (void)t; return RT_EOK; }
static inline rt_err_t rt_thread_delete(rt_thread_t t) { (void)t; return RT_EOK; }
#endif
#endif
