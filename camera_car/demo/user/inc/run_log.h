#ifndef RUN_LOG_H
#define RUN_LOG_H
#include "track.h"

/* Fixed wire representation: 6 uint32, 8 uint8, 12 float32, little endian. */
typedef struct {
    uint32_t ms, run_id, sample_seq, frame_at, distance, dropped;
    uint8_t mode, fault, element, valid, threshold, confidence, zebra, fixed_pwm;
    float error, speed_factor, speed_setting, target, target_l, target_r;
    float speed_l, speed_r, pwm_l, pwm_r, servo_us, derivative;
} run_log_sample_t;

void run_log_control_tick(const run_log_sample_t *s);
void run_log_gray(const uint8_t *gray);
void run_log_frame(const uint8_t *binary, const track_result_t *track, uint32_t ms);
void run_log_ring(uint32_t ms, uint8_t stage, uint8_t votes, uint8_t opening, uint8_t notch, uint8_t opposite, uint8_t match, uint8_t side, uint8_t far_open, uint8_t near_ok);
void run_log_poll(void);
uint32_t run_log_sent_bytes(void);
uint8_t run_log_radio_busy(void);
#endif
