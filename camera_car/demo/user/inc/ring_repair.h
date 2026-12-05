#ifndef RING_REPAIR_H
#define RING_REPAIR_H
#include <stdint.h>
#include "car_config.h"
#include "track.h"

/* 补线模块接口：调用方（ring_update）只负责阶段/打角/兜底，
 * 补线算法本身通过 ring_repair_run() 替换（CAR_RING_REPAIR_ALGO）。 */
typedef struct {
    const uint8_t *im;          /* 二值图，可为 NULL（算法不用就不传） */
    track_result_t *o;          /* 当前帧，可直接写回补后的左右线/中线 */
    const uint8_t *row_seen;    /* 行有效标志 */
    const float   *road_width;  /* 路宽模型（旧算法用） */
    int stage;                  /* RING_STAGE_* */
    int ring_side;              /* -1 左环 / +1 右环 */
    int trust_side;             /* 补线时信哪条边（旧算法用） */
    uint32_t car_distance;
    uint32_t now_ms;
} ring_repair_in_t;

typedef struct {
    float   error;              /* 补线算出的误差（未加偏置） */
    uint8_t ok;                 /* 1=补线成功 */
} ring_repair_out_t;

void ring_repair_reset(void);
/* 非环岛时调用：记录/更新直道基准 */
void ring_repair_save_ref(const track_result_t *o,const uint8_t *row_seen,
                          const float *road_width,uint32_t now_ms);
/* 旧算法用：选可信边；新算法可返回 ring_side 或忽略 */
int  ring_repair_pick_trust(const ring_repair_in_t *in);
/* 补线主入口：成功返回 1，out->error 有效 */
int  ring_repair_run(const ring_repair_in_t *in,ring_repair_out_t *out);

#endif
