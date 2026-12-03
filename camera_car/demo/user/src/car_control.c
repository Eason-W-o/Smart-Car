#include "zf_common_headfile.h"
#include "car_control.h"
#include "pid.h"
#include "run_log.h"
#include <math.h>
#include <stdlib.h>

volatile uint32_t car_ms,car_distance;
volatile car_mode_t car_mode=CAR_WAIT;
volatile car_fault_t car_fault=FAULT_NONE;
volatile float car_speed_setting=CAR_SPEED_DEFAULT,car_pwm_left,car_pwm_right;
volatile int car_speed_left,car_speed_right;
volatile uint8_t car_start_seen;
static volatile uint32_t frame_at,valid_at;
static volatile float frame_error,frame_curvature,frame_speed_factor=1;
static volatile uint8_t frame_good,frame_zebra,valid_frames;
#if CAR_RUN_LOG_ENABLE
static volatile uint8_t log_element,log_threshold,log_confidence;
static float log_target_l,log_target_r;
#endif
static volatile uint32_t frame_serial;
static uint32_t countdown_at,run_at,start_at,start_distance,finish_distance,finish_at;
static uint32_t zebra_clear_since,last_frame_serial,last_control_frame_at;
static unsigned zebra_hits,zebra_latched,finishing;
static unsigned stall_l,stall_r,wrong_l,wrong_r;
static float target_speed,servo_us=CAR_SERVO_CENTER_US,derivative,last_error;
static float speed_filt_l,speed_filt_r;   /* 测速一阶低通后的值，只给速度环 PID 用 */
static pid_param_t left_pid,right_pid;
static uint8_t key_count[4],key_down[4];
static const gpio_pin_enum key_pin[4]={CAR_KEY_START,CAR_KEY_STOP,CAR_KEY_FASTER,CAR_KEY_SLOWER};
#if CAR_BUZZER_ENABLE
static uint8_t buzzer_wanted;    /* 1=本帧识别到环岛，需要鸣叫 */
static uint8_t buzzer_phase;     /* 鸣叫节拍计数（10ms 单位） */
#endif


static float limit(float v,float lo,float hi){return v<lo?lo:(v>hi?hi:v);}
static void motor_off(void)
{
    car_pwm_left=car_pwm_right=0;
    pwm_set_duty(CAR_LEFT_PWM,0);
#if !CAR_SINGLE_MOTOR
    pwm_set_duty(CAR_RIGHT_PWM,0);
#endif
}
static void reset_pid(void)
{
    Pid_Param_Init(&left_pid,CAR_SPEED_KP_LEFT,CAR_SPEED_KI_LEFT,CAR_SPEED_KD_LEFT,CAR_SPEED_IMAX,CAR_PWM_MAX);
    Pid_Param_Init(&right_pid,CAR_SPEED_KP_RIGHT,CAR_SPEED_KI_RIGHT,CAR_SPEED_KD_RIGHT,CAR_SPEED_IMAX,CAR_PWM_MAX);
    target_speed=derivative=last_error=0;stall_l=stall_r=wrong_l=wrong_r=0;
    speed_filt_l=speed_filt_r=0;
}
static void fault_stop(car_fault_t why)
{
    car_fault=why;car_mode=CAR_FAULT;motor_off();reset_pid();
}
void car_camera_failed(void){fault_stop(FAULT_CAMERA);}

void car_hardware_init(void)
{
    unsigned k;
    gpio_init(CAR_LEFT_DIR,GPO,CAR_LEFT_FORWARD_LEVEL,GPO_PUSH_PULL);
    pwm_init(CAR_LEFT_PWM,CAR_MOTOR_PWM_HZ,0);
#if !CAR_SINGLE_MOTOR
    gpio_init(CAR_RIGHT_DIR,GPO,CAR_RIGHT_FORWARD_LEVEL,GPO_PUSH_PULL);
    pwm_init(CAR_RIGHT_PWM,CAR_MOTOR_PWM_HZ,0);
#endif
#if CAR_ENCODER_DIRECTION_MODE
    encoder_dir_init(CAR_LEFT_ENCODER,CAR_LEFT_ENCODER_A,CAR_LEFT_ENCODER_B);
#if !CAR_SINGLE_MOTOR
    encoder_dir_init(CAR_RIGHT_ENCODER,CAR_RIGHT_ENCODER_A,CAR_RIGHT_ENCODER_B);
#endif
#else
    encoder_quad_init(CAR_LEFT_ENCODER,CAR_LEFT_ENCODER_A,CAR_LEFT_ENCODER_B);
#if !CAR_SINGLE_MOTOR
    encoder_quad_init(CAR_RIGHT_ENCODER,CAR_RIGHT_ENCODER_A,CAR_RIGHT_ENCODER_B);
#endif
#endif
#if !CAR_DIFFERENTIAL_ONLY
    pwm_init(CAR_SERVO_PWM,CAR_SERVO_HZ,(uint32)(CAR_SERVO_CENTER_US*CAR_SERVO_HZ*PWM_DUTY_MAX/1000000.0f));
#endif
    for(k=0;k<4;k++)gpio_init(key_pin[k],GPI,GPIO_HIGH,GPI_PULL_UP);
#if CAR_BUZZER_ENABLE
    gpio_init(CAR_BUZZER_PIN,GPO,CAR_BUZZER_ACTIVE_HIGH?GPIO_LOW:GPIO_HIGH,GPO_PUSH_PULL);
#endif
    reset_pid();
}

/* ISR consumes one coherent result; publish with a very short critical section. */
void car_publish_frame(const track_result_t *f)
{
#if CAR_BUZZER_ENABLE
    /* 识别到环岛（黑岛特征 或 已进入环岛状态）→ 让蜂鸣器叫 */
    buzzer_wanted=(uint8_t)((f->ring_cand||f->element==TRACK_RING_LEFT||f->element==TRACK_RING_RIGHT)?1u:0u);
#endif
    uint32_t mask=interrupt_global_disable();
    frame_error=f->error;frame_curvature=f->curvature;frame_speed_factor=f->speed_factor;
    frame_good=f->valid;frame_zebra=f->zebra;
#if CAR_RUN_LOG_ENABLE
    log_element=(uint8_t)f->element;log_threshold=f->threshold;log_confidence=f->confidence;
#endif
    frame_at=car_ms;
    if(f->valid){valid_at=car_ms;if(valid_frames<255)valid_frames++;}
    else valid_frames=0;
    frame_serial++;
    interrupt_global_enable(mask);
}

static void keys_tick(void)
{
    unsigned k;
    uint8_t pressed[4]={0};
    for(k=0;k<4;k++){
        if(!gpio_get_level(key_pin[k])){
            if(key_count[k]<3)key_count[k]++;
            if(key_count[k]==3 && !key_down[k]){pressed[k]=1;key_down[k]=1;}
        }else{key_count[k]=0;key_down[k]=0;}
    }
    /* Stop always wins over start, including simultaneous presses. */
    if(key_down[1]){
        car_mode=CAR_WAIT;car_fault=FAULT_NONE;motor_off();reset_pid();return;
    }
    if(pressed[2])car_speed_setting=limit(car_speed_setting+CAR_SPEED_STEP,CAR_SPEED_MIN,CAR_SPEED_MAX);
    if(pressed[3])car_speed_setting=limit(car_speed_setting-CAR_SPEED_STEP,CAR_SPEED_MIN,CAR_SPEED_MAX);
    if(pressed[0] && (car_mode==CAR_WAIT||car_mode==CAR_FINISH||car_mode==CAR_FAULT)){
        if(valid_frames>=CAR_START_VALID_FRAMES && car_ms-frame_at<CAR_CAMERA_TIMEOUT_MS){
            car_fault=FAULT_NONE;car_mode=CAR_COUNTDOWN;countdown_at=car_ms;
            car_start_seen=0;finishing=zebra_hits=zebra_latched=0;
            zebra_clear_since=car_ms;car_distance=0;reset_pid();
            last_control_frame_at=car_ms;
        }
    }
}

static float forward_pid(pid_param_t *p,float target,float real)
{
    float error=target-real,old=p->integrator,out;
    if(target<=0){p->integrator=p->last_error=0;return 0;}
    out=PidLocCtrl(p,error,0.01f);
    if((out>=CAR_PWM_MAX && error>0)||(out<=-CAR_PWM_MAX && error<0))p->integrator=old;
    /* 允许负修正：实际速度高于目标时能把 PWM 压到前馈以下（弯道实测超目标 23% 的原因） */
    return limit(out,-CAR_PWM_MAX,CAR_PWM_MAX);
}

static void control_tick_10ms(void)
{
#if CAR_BUZZER_ENABLE
    /* 蜂鸣器节拍：环岛时 80ms 响 / 80ms 停，非环岛静音；不阻塞控制 */
    {
        uint8_t on=0;
        if(buzzer_wanted){
            buzzer_phase=(uint8_t)((buzzer_phase+1u)%(CAR_BUZZER_ON_MS+CAR_BUZZER_OFF_MS));
            on=(uint8_t)(buzzer_phase<CAR_BUZZER_ON_MS);
        }else buzzer_phase=0;
        gpio_set_level(CAR_BUZZER_PIN,(CAR_BUZZER_ACTIVE_HIGH?on:!on)?GPIO_HIGH:GPIO_LOW);
    }
#endif
    float left_target,right_target,diff,wanted,steer_err;
    int l=CAR_ENCODER_LEFT_SIGN*(int)encoder_get_count(CAR_LEFT_ENCODER),r;
    encoder_clear_count(CAR_LEFT_ENCODER);
#if CAR_SINGLE_MOTOR
    r=l;
#else
    r=CAR_ENCODER_RIGHT_SIGN*(int)encoder_get_count(CAR_RIGHT_ENCODER);
    encoder_clear_count(CAR_RIGHT_ENCODER);
#endif
    car_speed_left=l;car_speed_right=r;car_ms+=10;
    /* 编码器噪声较大（相邻帧差 p90≈15 计数/10ms），先一阶低通再进速度环 */
    speed_filt_l+=CAR_SPEED_PID_FILTER*((float)l-speed_filt_l);
    speed_filt_r+=CAR_SPEED_PID_FILTER*((float)r-speed_filt_r);
    keys_tick();
    if(car_mode==CAR_COUNTDOWN){
        motor_off();
        if(car_ms-frame_at>CAR_CAMERA_TIMEOUT_MS){fault_stop(FAULT_CAMERA);return;}
        if(car_ms-countdown_at>=CAR_START_DELAY_MS){
            if(!frame_good){fault_stop(FAULT_LINE);return;}
            car_mode=CAR_RUN;run_at=car_ms;car_distance=0;
            target_speed=car_speed_setting;
            last_frame_serial=frame_serial;last_control_frame_at=car_ms;valid_at=car_ms;
        }
    }
    if(car_mode!=CAR_RUN){motor_off();return;}
    if(abs(l)>CAR_ENCODER_MAX_COUNTS||abs(r)>CAR_ENCODER_MAX_COUNTS){fault_stop(FAULT_ENCODER);return;}
    car_distance+=(uint32_t)((abs(l)+abs(r))/2);
    if(car_ms-frame_at>CAR_CAMERA_TIMEOUT_MS){fault_stop(FAULT_CAMERA);return;}
    if(car_ms-valid_at>CAR_LOST_LINE_MS){fault_stop(FAULT_LINE);return;}
    if(frame_serial!=last_frame_serial){
        float dt=limit((float)(car_ms-last_control_frame_at)*0.001f,0.005f,0.2f);
        last_control_frame_at=car_ms;last_frame_serial=frame_serial;
        if(dt<0.19f)
            derivative+=CAR_STEER_D_FILTER*((frame_error-last_error)/dt-derivative);
        last_error=frame_error;
        if(frame_zebra && frame_good){
            if(zebra_hits<CAR_ZEBRA_CONFIRM_FRAMES)zebra_hits++;
            if(zebra_hits>=CAR_ZEBRA_CONFIRM_FRAMES && !zebra_latched){
                zebra_latched=1;
                if(!car_start_seen){car_start_seen=1;start_at=car_ms;start_distance=car_distance;}
                else if(car_ms-start_at>=CAR_LAP_MIN_MS && car_distance-start_distance>=CAR_LAP_MIN_COUNTS){
                    finishing=1;finish_distance=car_distance;finish_at=car_ms;
                }
            }
            zebra_clear_since=car_ms;
        }else{
            zebra_hits=0;
            if(car_ms-zebra_clear_since>=CAR_ZEBRA_CLEAR_MS)zebra_latched=0;
        }
    }
    if(finishing){
        if(car_distance-finish_distance>=CAR_FINISH_PASS_COUNTS){car_mode=CAR_FINISH;motor_off();reset_pid();return;}
        if(car_ms-finish_at>=CAR_FINISH_MAX_MS){fault_stop(FAULT_FINISH_TIMEOUT);return;}
    }
    wanted=car_speed_setting*frame_speed_factor;
    if(!frame_good || finishing)wanted=CAR_SPEED_MIN;
    target_speed+=limit(wanted-target_speed,-2*CAR_SPEED_RAMP,CAR_SPEED_RAMP);
    diff=frame_error*(CAR_DIFFERENTIAL_ONLY?CAR_F_STEERING_GAIN:CAR_DIFFERENTIAL_GAIN);
    diff=limit(diff,-target_speed*0.6f,target_speed*0.6f);
    left_target=target_speed+diff;right_target=target_speed-diff;
#if CAR_SINGLE_MOTOR
    left_target=target_speed;
#endif
#if CAR_RUN_LOG_ENABLE
#if CAR_FIXED_PWM_TEST
    log_target_l=log_target_r=0;
#else
    log_target_l=left_target;log_target_r=right_target;
#endif
#endif
#if CAR_FIXED_PWM_TEST
    car_pwm_left=car_pwm_right=CAR_FIXED_MOTOR_PWM;
#else
    {
        /* PWM 前馈（克服死区 + 按实测斜率给出基础占空比） + 速度环 PID 微调
         * 前馈承担电池电压/负载的主要差异，PID 只负责消除残差，避免纯 PID 起步慢/超调。 */
        float ff=(target_speed>1.0f)?(CAR_SPEED_FF*target_speed+CAR_SPEED_FF_OFFSET):0.0f;
        ff=limit(ff,0.0f,CAR_PWM_MAX);
        car_pwm_left =limit(ff+forward_pid(&left_pid, left_target, speed_filt_l),0.0f,CAR_PWM_MAX);
        car_pwm_right=limit(ff+forward_pid(&right_pid,right_target,speed_filt_r),0.0f,CAR_PWM_MAX);
    }
#endif
    stall_l=(car_pwm_left>CAR_STALL_PWM && abs(l)<1)?stall_l+10:0;
    stall_r=(car_pwm_right>CAR_STALL_PWM && abs(r)<1)?stall_r+10:0;
    wrong_l=l<-2?wrong_l+10:0;wrong_r=r<-2?wrong_r+10:0;
    if(stall_l>=CAR_STALL_MS||stall_r>=CAR_STALL_MS){fault_stop(FAULT_STALL);return;}
    if(wrong_l>=CAR_WRONG_DIRECTION_MS||wrong_r>=CAR_WRONG_DIRECTION_MS){fault_stop(FAULT_DIRECTION);return;}
    pwm_set_duty(CAR_LEFT_PWM,(uint32)car_pwm_left);
#if !CAR_SINGLE_MOTOR
    pwm_set_duty(CAR_RIGHT_PWM,(uint32)car_pwm_right);
#endif
#if !CAR_DIFFERENTIAL_ONLY
    steer_err=limit(frame_error,-CAR_STEER_ERR_LIMIT_PX,CAR_STEER_ERR_LIMIT_PX);
    if(steer_err>=-CAR_STEER_DEADBAND_PX && steer_err<=CAR_STEER_DEADBAND_PX)steer_err=0;
    /* 非线性转向增益：小误差保持温和（直道不摆），大误差额外放大（弯道打角更狠、更早满舵） */
    if(fabsf(steer_err)>CAR_STEER_BOOST_ERR_PX)
        steer_err+=(steer_err>0.0f?1.0f:-1.0f)*(fabsf(steer_err)-CAR_STEER_BOOST_ERR_PX)*CAR_STEER_BOOST_GAIN;
    steer_err=limit(steer_err,-CAR_STEER_ERR_LIMIT_PX*2.0f,CAR_STEER_ERR_LIMIT_PX*2.0f);
    /* 弯道前馈已取消（转弯过早），保留 curvature 仅用于记录 */
    (void)frame_curvature;
    wanted=CAR_SERVO_CENTER_US+CAR_SERVO_SIGN*(CAR_STEER_KP*steer_err+CAR_STEER_KD*derivative);
    wanted=limit(wanted,CAR_SERVO_MIN_US,CAR_SERVO_MAX_US);
    servo_us+=limit(wanted-servo_us,-CAR_STEER_SLEW_US,CAR_STEER_SLEW_US);
    pwm_set_duty(CAR_SERVO_PWM,(uint32)(servo_us*CAR_SERVO_HZ*PWM_DUTY_MAX/1000000.0f));
#endif
    (void)run_at;
}

/* Record state after each tick, including early returns and faults. */
void car_tick_10ms(void)
{
    control_tick_10ms();
#if CAR_RUN_LOG_ENABLE
    run_log_sample_t sample;
    sample.ms=car_ms;sample.run_id=sample.sample_seq=sample.dropped=0;
    sample.frame_at=frame_at;sample.distance=car_distance;
    sample.mode=(uint8_t)car_mode;sample.fault=(uint8_t)car_fault;
    sample.element=log_element;sample.valid=frame_good;
    sample.threshold=log_threshold;sample.confidence=log_confidence;
    sample.zebra=frame_zebra;sample.fixed_pwm=CAR_FIXED_PWM_TEST;
    sample.error=frame_error;sample.speed_factor=frame_speed_factor;
    sample.speed_setting=car_speed_setting;
    sample.target=(car_mode==CAR_RUN && !CAR_FIXED_PWM_TEST)?target_speed:0;
    sample.target_l=(car_mode==CAR_RUN)?log_target_l:0;
    sample.target_r=(car_mode==CAR_RUN)?log_target_r:0;
    sample.speed_l=(float)car_speed_left;sample.speed_r=(float)car_speed_right;
    sample.pwm_l=car_pwm_left;sample.pwm_r=car_pwm_right;
    sample.servo_us=servo_us;sample.derivative=derivative;
    run_log_control_tick(&sample);
#endif
}
