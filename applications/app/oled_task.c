#include <rtthread.h>
#include <board.h>
#include "oled_task.h"
#include "oled_view.h"
#include "../control/control_task.h"
#include "../safety/safety.h"

static rt_thread_t oled_tid;
static volatile int startup_error;
static unsigned char framebuffer[8][128];

/* PC14=SCLK, PB5=DATA, PB4=RESET, PB3=DC, as in WHEELTEC OLED reference.
 * Atomic BSRR/BRR writes do not disturb PC13 STOP. Interrupts stay enabled. */
static void edge_delay(void)
{
    volatile unsigned int n;
    for(n=0;n<12;n++) __NOP();
}

static void write_byte(unsigned char value, int data)
{
    unsigned int bit;
    if(data) GPIOB->BSRR=GPIO_PIN_3; else GPIOB->BRR=GPIO_PIN_3;
    for(bit=0;bit<8;bit++)
    {
        GPIOC->BRR=GPIO_PIN_14;
        if(value&0x80) GPIOB->BSRR=GPIO_PIN_5; else GPIOB->BRR=GPIO_PIN_5;
        edge_delay();
        GPIOC->BSRR=GPIO_PIN_14;
        edge_delay();
        value<<=1;
    }
}

static void send_page(unsigned int page)
{
    unsigned int x;
    write_byte(0xb0+page,0); write_byte(0x00,0); write_byte(0x10,0);
    for(x=0;x<128;x++) write_byte(framebuffer[page][x],1);
}

static void oled_init(void)
{
    GPIO_InitTypeDef gpio={0};
    /* Init sequence and page orientation from HAL OLED_Init(). */
    static const unsigned char commands[]={
        0xae,0xd5,80,0xa8,0x3f,0xd3,0,0x40,0x8d,0x14,0x20,2,
        0xa1,0xc0,0xda,0x12,0x81,0xef,0xd9,0xf1,0xdb,0x30,0xa4,0xa6};
    unsigned int i;
    __HAL_RCC_GPIOB_CLK_ENABLE(); __HAL_RCC_GPIOC_CLK_ENABLE(); __HAL_RCC_AFIO_CLK_ENABLE();
    /* Release PB3/PB4 from JTAG, retain SWD PA13/PA14 for programming. */
    __HAL_AFIO_REMAP_SWJ_NOJTAG();
    GPIOB->BRR=GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5;
    GPIOC->BRR=GPIO_PIN_14;
    gpio.Mode=GPIO_MODE_OUTPUT_PP; gpio.Speed=GPIO_SPEED_FREQ_LOW; gpio.Pull=GPIO_NOPULL;
    gpio.Pin=GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5;
    HAL_GPIO_Init(GPIOB,&gpio);
    gpio.Pin=GPIO_PIN_14; HAL_GPIO_Init(GPIOC,&gpio);
    rt_thread_mdelay(100);
    GPIOB->BSRR=GPIO_PIN_4;
    rt_thread_mdelay(10);
    for(i=0;i<sizeof(commands);i++) write_byte(commands[i],0);
    for(i=0;i<8;i++) send_page(i);
    write_byte(0xaf,0);
}

static void oled_thread(void *parameter)
{
    oled_attitude_t attitude={0};
    control_status_snapshot_t s;
    battery_snapshot_t b;
    char lines[5][22];
    unsigned int page=0;
    (void)parameter;
    while(1)
    {
        rt_tick_t now;
        control_task_get_status(&s);
        control_task_get_battery(&b);
        now=rt_tick_get();
        oled_attitude_update(&attitude,&s,now);
        if(page==0)
        {
            oled_format_lines(lines,&s,&b,&attitude,now,
                (GPIOC->IDR&GPIO_PIN_13)!=0,safety_get_fault(),startup_error);
            oled_render(framebuffer,lines);
        }
        /* One page per wake keeps CPU bursts short. Full frame about 160 ms.
         * Higher-priority control and Bluetooth can preempt every bit transfer. */
        send_page(page);
        page=(page+1)%8;
        rt_thread_mdelay(20);
    }
}

rt_err_t oled_task_start(void)
{
    rt_err_t err;
    if(oled_tid) return -RT_EBUSY;
    oled_init();
    oled_tid=rt_thread_create("oled",oled_thread,RT_NULL,2048,22,10);
    if(!oled_tid) return -RT_ENOMEM;
    err=rt_thread_startup(oled_tid);
    if(err!=RT_EOK) { rt_thread_delete(oled_tid); oled_tid=RT_NULL; }
    return err;
}

void oled_show_startup_error(int error)
{
    startup_error=error;
}
