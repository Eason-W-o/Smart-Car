#include "main.h"
#include "car_config.h"
#include "car_control.h"
#include "track.h"
#include "run_log.h"
#include <string.h>

#if CAR_ASSISTANT_IMAGE_ENABLE
static uint32_t assistant_offset;
static uint8_t assistant_sending;
#endif
#if CAR_ASSISTANT_IMAGE_ENABLE || CAR_RUN_LOG_ENABLE
static uint8_t assistant_wireless_ready = 1;
#endif

static void Init(void)
{
#if CAR_DISPLAY_ENABLE
    tft180_init();
#endif
    while(mt9v03x_init()){
#if CAR_DISPLAY_ENABLE
        tft180_show_string(0,16,"mt9v03x reinit.");
#endif
        system_delay_ms(500);
    }
    if(mt9v03x_set_exposure_time(CAR_CAMERA_EXPOSURE)){
#if CAR_DISPLAY_ENABLE
        tft180_show_string(0,32,"EXPOSURE ERR");
#endif
    }
    car_hardware_init();
    pit_ms_init(PIT_CH0,10);
}

static void display_frame(uint8_t *image,const track_result_t *result)
{
#if CAR_DISPLAY_ENABLE
    int row;
    /* 灰度图按 125x100 显示在 (0,0)，再在上面用彩色点画三条线：
     * 左线=红、中线=黄、右线=蓝（环岛补线时这三条就是补完后的线）。 */
    tft180_displayimage03x(image,125,100);
    for(row=CAR_SCAN_TOP;row<CAR_IMAGE_H;row+=2){
        uint16 sy=(uint16)((uint32)row*100u/CAR_IMAGE_H);
        uint16 lx=(uint16)((uint32)result->left[row]*125u/CAR_IMAGE_W);
        uint16 mx=(uint16)((uint32)result->mid[row]*125u/CAR_IMAGE_W);
        uint16 rx=(uint16)((uint32)result->right[row]*125u/CAR_IMAGE_W);
        tft180_draw_point(lx,sy,RGB565_RED);
        tft180_draw_point(mx,sy,RGB565_YELLOW);
        tft180_draw_point(rx,sy,RGB565_BLUE);
    }
    tft180_show_float(0,0,result->error,4,1);
    tft180_show_float(64,0,car_speed_setting,3,1);
    tft180_show_float(0,16,car_pwm_left,4,1);
    tft180_show_float(64,16,car_pwm_right,4,1);
    switch(car_mode){
    case CAR_WAIT:tft180_show_string(0,32,"STOP  C15 START");break;
    case CAR_COUNTDOWN:tft180_show_string(0,32,"READY");break;
    case CAR_RUN:tft180_show_string(0,32,"RUN");break;
    case CAR_FINISH:tft180_show_string(0,32,"FINISH");break;
    default:tft180_show_string(0,32,"FAULT STOP C14");break;
    }
    tft180_show_uint(0,48,result->threshold,3);
    tft180_show_uint(40,48,result->confidence,3);
    tft180_show_uint(80,48,(uint32)result->element,2);
    tft180_show_string(96,48,result->ring_cand?"RING":"    ");   /* x=96: 4字符宽32px，128宽屏内不越界 */
#if CAR_ASSISTANT_IMAGE_ENABLE
    if (!assistant_wireless_ready)
        tft180_show_string(0,64,"BAUD ERR");
    else if (gpio_get_level(WIRELESS_UART_RTS_PIN))
        tft180_show_string(0,64,"TX BUSY ");
    else
        tft180_show_string(0,64,assistant_sending ? "TX SEND " : "TX WAIT ");
#elif CAR_RUN_LOG_ENABLE
    if (!assistant_wireless_ready)
        tft180_show_string(0,64,"BAUD ERR        ");
    else if (run_log_radio_busy())
        tft180_show_string(0,64,"LOG BUSY        ");
    else {
        tft180_show_string(0,64,"LOG ");
        tft180_show_uint(32,64,run_log_sent_bytes()%100000u,5);
        tft180_show_string(80,64,"SEND");
    }
#endif
#else
    (void)image;(void)result;
#endif
}

uint8_t image[MT9V03X_H][MT9V03X_W];
static track_result_t track;

#if CAR_ASSISTANT_IMAGE_ENABLE
/* V1 camera framing from the RT1064 MT9V03X SeekFree Assistant example.
 * A separate snapshot stays unchanged until its entire frame is transmitted. */
static uint8_t assistant_image[MT9V03X_IMAGE_SIZE];
static const uint8_t assistant_header[8] = {
    0xAA, 0x02, 0x40, 0x08, /* frame head, camera function, grayscale, header length */
    MT9V03X_W & 0xff, (MT9V03X_W >> 8) & 0xff,
    MT9V03X_H & 0xff, (MT9V03X_H >> 8) & 0xff
};
static void assistant_capture(const uint8_t *gray)
{
    if (assistant_wireless_ready && !assistant_sending) {
        memcpy(assistant_image, gray, MT9V03X_IMAGE_SIZE);
        assistant_offset = 0;
        assistant_sending = 1;
    }
}

/* Poll the TX register without waiting; the wireless module also exposes RTS. */
static void assistant_send_step(void)
{
    uint8_t byte;
    LPUART_Type *uart;
    if (!assistant_wireless_ready || !assistant_sending) return;
#if CAR_ASSISTANT_WIRELESS
    if (gpio_get_level(WIRELESS_UART_RTS_PIN)) return;
    uart = LPUART8;
#else
    uart = LPUART1;
#endif
    if (!(uart->STAT & LPUART_STAT_TDRE_MASK)) return;
    if (assistant_offset < sizeof(assistant_header))
        byte = assistant_header[assistant_offset];
    else
        byte = assistant_image[assistant_offset - sizeof(assistant_header)];
    LPUART_WriteByte(uart, byte);
    assistant_offset++;
    if (assistant_offset == sizeof(assistant_header) + MT9V03X_IMAGE_SIZE)
        assistant_sending = 0;
}
#endif


int main(void)
{
    uint32_t last_display=0,last_telemetry=0;
    clock_init(SYSTEM_CLOCK_600M);
    debug_init();
#if CAR_ASSISTANT_IMAGE_ENABLE || CAR_RUN_LOG_ENABLE
    /* The wireless module replies through the UART8 interrupt during auto-baud. */
    interrupt_global_enable(0);
    system_delay_ms(300);
    assistant_wireless_ready = (wireless_uart_init() == 0);
#endif
    system_delay_ms(300);
    track_reset();
    Init();
    interrupt_global_enable(0);
    while(1){
        if(mt9v03x_finish_flag){
            uint32_t irq_mask=interrupt_global_disable();
            mt9v03x_finish_flag=0;
            memcpy((uint8_t *)image,(const uint8_t *)mt9v03x_image,MT9V03X_IMAGE_SIZE);
            interrupt_global_enable(irq_mask);
#if CAR_ASSISTANT_IMAGE_ENABLE
            assistant_capture((const uint8_t *)image); /* Before track processing modifies it. */
#endif
#if CAR_RUN_LOG_ENABLE
            run_log_gray((const uint8_t *)image);
#endif
            track_process((uint8_t *)image,car_ms,&track);
#if CAR_RUN_LOG_ENABLE
            run_log_frame((const uint8_t *)image,&track,car_ms);
#endif
            car_publish_frame(&track);
#if CAR_TELEMETRY_ENABLE
            if(car_ms-last_telemetry>=CAR_TELEMETRY_PERIOD_MS){
                printf("%lu,%d,%d,%d,%d,%u,%u\r\n",(unsigned long)car_ms,
                       (int)(track.error*10),(int)car_speed_left,(int)car_speed_right,
                       (int)car_mode,track.threshold,(unsigned)track.element);
                last_telemetry=car_ms;
            }
#endif
#if CAR_DISPLAY_ENABLE
            if(car_ms-last_display>=CAR_DISPLAY_PERIOD_MS){
                display_frame((uint8_t *)image,&track);
                last_display=car_ms;
            }
#endif
        }
#if CAR_ASSISTANT_IMAGE_ENABLE
        assistant_send_step();
#endif
#if CAR_RUN_LOG_ENABLE
        if (assistant_wireless_ready) run_log_poll();
#endif
    }
}
