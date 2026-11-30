#include "zf_common_headfile.h"
#include "run_log.h"
#include "car_control.h"
#include "run_log_build.h"
#include <string.h>

#if CAR_RUN_LOG_ENABLE
#define QUEUE_SIZE 64u
#define BIN_BYTES (24u*120u)
#define IMAGE_BYTES BIN_BYTES   /* 每帧只发 188x120 二值图（2880B），100ms 间隔 */
#define CHUNK 192u
static run_log_sample_t queue[QUEUE_SIZE];
static volatile uint32_t head, tail, dropped;
static uint32_t run_id, sample_seq, packet_seq, image_id, image_at;
static uint32_t last_image, image_offset, profile_at, image_run_id;
static uint8_t prev_mode, image_busy, gray_ready;
static uint8_t image[IMAGE_BYTES];
static uint8_t tx[256];
static uint16_t tx_size, tx_offset;
static uint32_t sent_bytes;
uint32_t run_log_sent_bytes(void){return sent_bytes;}
uint8_t run_log_radio_busy(void){return (uint8_t)gpio_get_level(WIRELESS_UART_RTS_PIN);}
/* type=4 环岛诊断：stage/votes/开口/缺口/对侧/贴合/环侧/远开口/近贴合，recorder 写 ring_diag.csv。 */
static uint8_t ring_pending,ring_stage,ring_votes,ring_open,ring_notch,ring_opposite,ring_match,ring_side,ring_far,ring_near;
static uint32_t ring_diag_ms;
void run_log_ring(uint32_t ms,uint8_t stage,uint8_t votes,uint8_t opening,uint8_t notch,uint8_t opposite,uint8_t match,uint8_t side,uint8_t far_open,uint8_t near_ok)
{
    ring_diag_ms=ms;ring_stage=stage;ring_votes=votes;
    ring_open=opening;ring_notch=notch;ring_opposite=opposite;ring_match=match;ring_side=side;
    ring_far=far_open;ring_near=near_ok;
    ring_pending=1;
}

typedef char sample_wire_size_must_be_80[(sizeof(run_log_sample_t)==80)?1:-1];
static void put16(uint8_t *p,uint16_t v){p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8);}
static void put32(uint8_t *p,uint32_t v){put16(p,(uint16_t)v);put16(p+2,(uint16_t)(v>>16));}
static uint32_t crc32(const uint8_t *p,uint32_t n)
{
    uint32_t crc=0xffffffffu,k;
    while(n--){crc^=*p++;for(k=0;k<8;k++)crc=(crc>>1)^(0xedb88320u & (0u-(crc&1u)));}
    return ~crc;
}

/* Called once from each 10 ms control interrupt, including early-stop paths.
 * It copies state only; UART, CRC and image work stay in the foreground. */
void run_log_control_tick(const run_log_sample_t *s)
{
    run_log_sample_t *q;
    uint8_t transition=(s->mode!=prev_mode);
    if(s->mode==1 && prev_mode!=1)run_id++;
    prev_mode=s->mode;
    if(!transition && (s->ms%20u))return;
    sample_seq++;
    if(head-tail>=QUEUE_SIZE){dropped++;return;}
    q=&queue[head%QUEUE_SIZE];
    *q=*s;q->run_id=run_id;q->sample_seq=sample_seq;q->dropped=dropped;
    __DMB();head++;
}

/* 二值图传输模式：只在到达采样间隔时允许本帧取图（灰度不再上传）。 */
void run_log_gray(const uint8_t *src)
{
    (void)src;
    gray_ready=(uint8_t)(!image_busy && (uint32_t)(car_ms-last_image)>=CAR_RUN_LOG_IMAGE_MS);
}

/* Same-frame recognition result, before the LCD draws into the image. */
void run_log_frame(const uint8_t *binary,const track_result_t *t,uint32_t ms)
{
    uint32_t x,y;
    (void)t;
    if(!gray_ready || image_busy)return;
    memset(image,0,BIN_BYTES);
    for(y=0;y<120;y++)for(x=0;x<188;x++)
        if(binary[y*188+x])image[y*24+x/8]|=(uint8_t)(0x80u>>(x%8));
    image_at=ms;image_run_id=run_id;image_id++;image_offset=0;image_busy=1;gray_ready=0;last_image=ms;
}

static void packet(uint8_t type,const uint8_t *payload,uint16_t len)
{
    memcpy(tx,"CRLG",4);tx[4]=1;tx[5]=type;put32(tx+6,packet_seq++);put16(tx+10,len);
    memcpy(tx+12,payload,len);put32(tx+12+len,crc32(tx+4,len+8));
    tx_size=(uint16_t)(len+16);tx_offset=0;
}

void run_log_poll(void)
{
    uint32_t mask,n=0;
    uint8_t payload[CHUNK+24];
    run_log_sample_t sample;
    if(tx_offset==tx_size){
        tx_offset=tx_size=0;
        if(!profile_at || (uint32_t)(car_ms-profile_at)>=1000u){
            packet(3,(const uint8_t *)RUN_LOG_BUILD_ID,64);profile_at=car_ms?car_ms:1;
        }else if(tail!=head){
            mask=interrupt_global_disable();sample=queue[tail%QUEUE_SIZE];tail++;
            interrupt_global_enable(mask);packet(1,(const uint8_t *)&sample,sizeof(sample));
        }else if(ring_pending){
            /* '<II10BII'：ms, run_id, stage, votes, misses, 开口, 缺口, 对侧, needed, reason, relatched, p2, 保留2个u32 */
            ring_pending=0;
            put32(payload,ring_diag_ms);put32(payload+4,run_id);
            payload[8]=ring_stage;payload[9]=ring_votes;payload[10]=ring_side;
            payload[11]=ring_open;payload[12]=ring_notch;payload[13]=ring_opposite;
            payload[14]=ring_match;payload[15]=0;payload[16]=ring_far;payload[17]=ring_near;
            put32(payload+18,0);put32(payload+22,0);
            packet(4,payload,26);
        }else if(image_busy){
            n=IMAGE_BYTES-image_offset;if(n>CHUNK)n=CHUNK;
            put32(payload,image_run_id);put32(payload+4,image_id);put32(payload+8,image_at);
            put32(payload+12,IMAGE_BYTES);put32(payload+16,image_offset);
            memcpy(payload+20,image+image_offset,n);packet(2,payload,(uint16_t)(n+20));
            image_offset+=n;if(image_offset==IMAGE_BYTES)image_busy=0;
        }
    }
    /* At most 16 writes, never wait for hardware or a busy radio.
     * Small image chunks allow telemetry to take priority between packets. */
    for(n=0;n<16 && tx_offset<tx_size;n++){
        if(gpio_get_level(WIRELESS_UART_RTS_PIN))break;
        if(!(LPUART8->STAT & LPUART_STAT_TDRE_MASK))break;
        LPUART_WriteByte(LPUART8,tx[tx_offset++]);sent_bytes++;
    }
}
#else
void run_log_control_tick(const run_log_sample_t *s){(void)s;}
void run_log_gray(const uint8_t *s){(void)s;}
void run_log_frame(const uint8_t *s,const track_result_t *t,uint32_t ms){(void)s;(void)t;(void)ms;}
void run_log_ring(uint32_t ms,uint8_t stage,uint8_t votes,uint8_t opening,uint8_t notch,uint8_t opposite,uint8_t match,uint8_t side,uint8_t far_open,uint8_t near_ok)
{(void)ms;(void)stage;(void)votes;(void)opening;(void)notch;(void)opposite;(void)match;(void)side;(void)far_open;(void)near_ok;}
void run_log_poll(void){}
uint32_t run_log_sent_bytes(void){return 0;}
uint8_t run_log_radio_busy(void){return 0;}
#endif
