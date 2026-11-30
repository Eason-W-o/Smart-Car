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
void track_reset(void);
void track_process(uint8_t *gray, uint32_t now_ms, track_result_t *out);
#endif
