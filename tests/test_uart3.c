/* Execute the real receiver against a scheduled RT-Thread/UART test double. */
#include <setjmp.h>
#include "../applications/comm/uart3_task.c"
#include "../applications/control/control_snapshot_internal.h"

rt_tick_t test_tick;
void (*test_tick_hook)(void);
static jmp_buf finish;
static int failure, open_count, detach_count, delete_count;
static int fake_device, fake_thread;
static rt_err_t (*rx_callback)(rt_device_t, rt_size_t);
static const rt_uint8_t *input;
static rt_size_t remaining;

__attribute__((noinline)) static void host_write(const char *text)
{
    register unsigned int op __asm("r0") = 4;
    register const char *arg __asm("r1") = text;
    __asm volatile("bkpt 0xab" : "+r"(op) : "r"(arg) : "memory");
}
__attribute__((noinline)) static void host_exit(int result)
{
    unsigned int args[2] = {0x20026, (unsigned int)result};
    register unsigned int op __asm("r0") = 0x20;
    register unsigned int *arg __asm("r1") = args;
    __asm volatile("bkpt 0xab" : "+r"(op) : "r"(arg) : "memory");
    while (1) { }
}
#define CHECK(expr) do { if (!(expr)) { host_write("FAIL uart3: " #expr "\n"); host_exit(1); } } while (0)

rt_device_t rt_device_find(const char *name)
{ CHECK(strcmp(name, "uart3") == 0); return failure == 1 ? RT_NULL : &fake_device; }
rt_err_t rt_device_control(rt_device_t dev, int cmd, void *arg)
{
    struct serial_configure *config = arg;
    CHECK(dev == &fake_device && cmd == RT_DEVICE_CTRL_CONFIG);
    CHECK(config->baud_rate == 9600 && config->bufsz == 64);
    return failure == 2 ? -RT_EIO : RT_EOK;
}
rt_err_t rt_device_set_rx_indicate(rt_device_t dev, rt_err_t (*fn)(rt_device_t, rt_size_t))
{
    CHECK(dev == &fake_device);
    if (fn && failure == 3) return -RT_EIO;
    rx_callback = fn;
    return RT_EOK;
}
rt_err_t rt_device_open(rt_device_t dev, rt_uint16_t flags)
{
    CHECK(dev == &fake_device && flags == (RT_DEVICE_OFLAG_RDWR | RT_DEVICE_FLAG_INT_RX));
    if (failure == 4) return -RT_EIO;
    open_count++;
    return RT_EOK;
}
rt_err_t rt_device_close(rt_device_t dev)
{ CHECK(dev == &fake_device && open_count == 1); open_count--; return RT_EOK; }
rt_size_t rt_device_read(rt_device_t dev, rt_off_t pos, void *buf, rt_size_t size)
{
    rt_size_t n = remaining < size ? remaining : size;
    CHECK(dev == &fake_device && pos == 0);
    memcpy(buf, input, n);
    input += n;
    remaining -= n;
    return n;
}
rt_err_t rt_sem_init(struct rt_semaphore *s, const char *n, int v, int f)
{ (void)n; (void)f; s->value = v; return failure == 7 ? -RT_ENOMEM : RT_EOK; }
rt_err_t rt_sem_release(struct rt_semaphore *s) { s->value++; return RT_EOK; }
rt_err_t rt_sem_detach(struct rt_semaphore *s)
{ s->value = 0; detach_count++; return RT_EOK; }
rt_thread_t rt_thread_create(const char *n, void (*fn)(void *), void *p,
                             unsigned int stack, int pri, int slice)
{
    (void)n; (void)p; (void)slice;
    CHECK(fn == uart3_receive_thread_entry && stack >= 1024 && pri > 5);
    return failure == 5 ? RT_NULL : &fake_thread;
}
rt_err_t rt_thread_startup(rt_thread_t t)
{ CHECK(t == &fake_thread); return failure == 6 ? -RT_ERROR : RT_EOK; }
rt_err_t rt_thread_delete(rt_thread_t t)
{ CHECK(t == &fake_thread); delete_count++; return RT_EOK; }
void rt_thread_mdelay(int ms) { test_tick += ms; }

typedef struct
{
    const char *data;
    rt_size_t size;
    rt_tick_t received, serviced, run_since, extra_callback;
    control_state_t state;
    int valid, direction, turn;
    rt_tick_t expected_tick;
} batch_t;
static const batch_t *script;
static unsigned int script_size, script_index;

rt_err_t rt_sem_take(struct rt_semaphore *s, rt_tick_t timeout)
{
    const batch_t *batch;
    if (script_index)
    {
        command_snapshot_t command;
        const batch_t *previous = &script[script_index - 1];
        control_task_get_command(&command);
        CHECK(command.valid == previous->valid);
        CHECK(command.direction == previous->direction && command.turn == previous->turn);
        if (command.valid) CHECK(command.update_tick == previous->expected_tick);
    }
    if (script_index == script_size) longjmp(finish, 1);
    batch = &script[script_index++];
    CHECK(timeout == (rt_tick_t)RT_WAITING_FOREVER && s == &uart3_rx_sem && rx_callback);
    input = (const rt_uint8_t *)batch->data;
    remaining = batch->size;
    test_tick = batch->received;
    CHECK(rx_callback(&fake_device, remaining) == RT_EOK);
    if (batch->extra_callback)
    {
        test_tick = batch->extra_callback;
        CHECK(rx_callback(&fake_device, remaining) == RT_EOK);
    }
    CHECK(s->value == 1); /* IRQ bursts coalesce rather than filling the semaphore. */
    s->value--;
    test_tick = batch->serviced;
    status_snapshot.state = batch->state;
    status_snapshot.run_tick = batch->run_since;
    return RT_EOK;
}

static void test_uart3(void)
{
    int i;
    static const batch_t batches[] = {
        {"A", 1, 1000, 1000, 900, 0, CONTROL_STATE_RUN, 1, 1, 0, 1000},
        {"AZ", 2, 1100, 1100, 900, 0, CONTROL_STATE_RUN, 1, 0, 0, 1100},
        {"A\r\n", 3, 1200, 1200, 900, 0, CONTROL_STATE_RUN, 1, 1, 0, 1200},
        {"?", 1, 1300, 1300, 900, 0, CONTROL_STATE_RUN, 1, 0, 0, 1300},
        {"\n", 1, 1400, 1400, 900, 0, CONTROL_STATE_RUN, 1, 0, 0, 1300},
        {"{", 1, 1500, 1500, 900, 0, CONTROL_STATE_RUN, 1, 0, 0, 1500},
        {"ABCE123XFGH", 11, 1501, 1501, 900, 0, CONTROL_STATE_RUN, 1, 0, 0, 1500},
        {"}", 1, 1502, 1502, 900, 0, CONTROL_STATE_RUN, 1, 0, 0, 1500},
        {"B", 1, 1600, 1600, 900, 0, CONTROL_STATE_RUN, 1, 0, 300, 1600},
        {"G", 1, 1700, 1700, 900, 0, CONTROL_STATE_RUN, 1, 0, -300, 1700},
        {"A", 1, 1800, 1800, 0, 0, CONTROL_STATE_WAIT, 0, 0, 0, 0},
        {"A", 1, 1900, 2000, 1950, 0, CONTROL_STATE_RUN, 0, 0, 0, 0},
        {"A", 1, 2100, 2100, 1950, 0, CONTROL_STATE_RUN, 1, 1, 0, 2100},
        {"A", 1, 2200, 2801, 1950, 0, CONTROL_STATE_RUN, 0, 0, 0, 0},
        {"}", 1, 2900, 2900, 1950, 0, CONTROL_STATE_RUN, 0, 0, 0, 0},
        {"A", 1, 3000, 3000, 1950, 0, CONTROL_STATE_RUN, 1, 1, 0, 3000},
        {"AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA", 63,
             3100, 3100, 1950, 0, CONTROL_STATE_RUN, 0, 0, 0, 0},
        {"}", 1, 3200, 3200, 1950, 0, CONTROL_STATE_RUN, 0, 0, 0, 0},
        {"G", 1, 3300, 3500, 1950, 3450, CONTROL_STATE_RUN, 1, 0, -300, 3300},
        {"A", 1, 3600, 3600, 0, 0, CONTROL_STATE_FAULT, 0, 0, 0, 0}
    };
    for (i = 1; i <= 7; i++)
    {
        failure = i;
        uart3_dev = RT_NULL;
        uart3_tid = RT_NULL;
        uart3_ready = RT_FALSE;
        rx_callback = RT_NULL;
        open_count = detach_count = delete_count = 0;
        test_tick = 0;
        CHECK(control_task_publish_command(1, 100, 0) == RT_EOK);
        if (i <= 4 || i == 7) CHECK(uart3_task_init() != RT_EOK);
        else
        {
            CHECK(uart3_task_init() == RT_EOK);
            CHECK(uart3_task_start() != RT_EOK);
        }
        CHECK(!uart3_ready && !uart3_tid && open_count == 0 && !rx_callback);
        CHECK(detach_count == (i == 7 ? 0 : 1));
        CHECK(delete_count == (i == 6 ? 1 : 0));
        CHECK(!command_snapshot.valid);
    }
    failure = 0;
    CHECK(uart3_task_init() == RT_EOK && uart3_task_start() == RT_EOK);
    CHECK(uart3_task_init() == -RT_EBUSY && uart3_task_start() == -RT_EBUSY);
    script = batches;
    script_size = sizeof(batches) / sizeof(batches[0]);
    script_index = 0;
    if (setjmp(finish) == 0) uart3_receive_thread_entry(RT_NULL);
    CHECK(discarded_batches == 2);
    bluetooth_log_status();
    host_write("PASS: actual UART3 init/start failures, burst coalescing, stop/CRLF, frame isolation, pre-arm/stale/overflow rejection and receive timestamps\n");
}

extern unsigned int _sidata, _sdata, _edata, _sbss, _ebss;
void Reset_Handler(void)
{
    unsigned int *src = &_sidata, *dst;
    for (dst = &_sdata; dst < &_edata;) *dst++ = *src++;
    for (dst = &_sbss; dst < &_ebss;) *dst++ = 0;
    test_uart3();
    host_exit(0);
}
__attribute__((section(".vectors"), used))
const unsigned int vectors[] = {0x20010000, (unsigned int)Reset_Handler};
