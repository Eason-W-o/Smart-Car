#ifndef CAR_CONTROL_H
#define CAR_CONTROL_H
#include "track.h"
typedef enum {CAR_WAIT, CAR_COUNTDOWN, CAR_RUN, CAR_FINISH, CAR_FAULT} car_mode_t;
typedef enum {FAULT_NONE, FAULT_CAMERA, FAULT_LINE, FAULT_ENCODER, FAULT_STALL,
              FAULT_DIRECTION, FAULT_FINISH_TIMEOUT} car_fault_t;
extern volatile uint32_t car_ms, car_distance;
extern volatile car_mode_t car_mode;
extern volatile car_fault_t car_fault;
extern volatile float car_speed_setting, car_pwm_left, car_pwm_right;
extern volatile int car_speed_left, car_speed_right;
extern volatile uint8_t car_start_seen;
void car_hardware_init(void);
void car_tick_10ms(void);
void car_publish_frame(const track_result_t *frame);
void car_camera_failed(void);
#endif
