#ifndef TRACK_H
#define TRACK_H
#include <stdint.h>
#include "car_config.h"
typedef enum {
    TRACK_NORMAL, TRACK_CROSS, TRACK_RING_LEFT, TRACK_RING_RIGHT,
    TRACK_OBSTACLE_LEFT, TRACK_OBSTACLE_RIGHT, TRACK_ZEBRA, TRACK_LOST
} track_element_t;
typedef struct {
    float error;
    float curvature;
    uint8_t ring_cand;   /* 1=本帧检测到环岛特征（仅显示/记录用，不影响控制） */   /* 远端中线 - 近端中线（像素）：负=前方向左弯，用于弯道提前打角 */
    float speed_factor;
    uint8_t valid, threshold, confidence, zebra;
    track_element_t element;
    uint8_t left[CAR_IMAGE_H], right[CAR_IMAGE_H], mid[CAR_IMAGE_H];
} track_result_t;
const uint8_t *track_repair_flags(void);
const uint8_t *track_mid_ok(void);   /* 该行中线是否有效（供显示黄线） */
const uint8_t *track_hline_y(void);   /* 环岛内部右边线：每列分界行 */
uint8_t track_hline_ok(void);
uint8_t track_hline_corner_x(void);
uint8_t track_hline_corner_y(void);
uint8_t track_repair_sides(void);   /* 本帧补线侧：bit0=左 bit1=右 */
uint8_t track_mouth_state(void);    /* 入/出环口判别：0无 1出环口 2重现 3入环口 */   /* 阶段3：每行补线标记 bit0=左 bit1=右 */
void track_reset(void);
void track_process(uint8_t *gray, uint32_t now_ms, track_result_t *out);
#endif
