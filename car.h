#ifndef CAR_H
#define CAR_H
#include <stdbool.h>
#include <stdint.h>
#include "line_sensor.h"

typedef enum {
    CAR_IDLE,       /* 待机 */
    CAR_TURN,       /* 转到下一段方向 */
    CAR_STRAIGHT,   /* 陀螺仪 PD 保持直行，见白线到点 */
    CAR_ARC,        /* 灰度 PD 循迹走半圆，离线/转满半圈到点 */
    CAR_DONE, CAR_FAULT
} car_state_t;

typedef enum {
  CAR_OK, 
  CAR_ERR_IMU,
  CAR_ERR_LINE, 
  CAR_ERR_TIMEOUT
} car_fault_t;

typedef struct {
    float yaw_rate_rad_s;           /* 左转为正，单位 rad/s */
    bool imu_ok;
    line_sample_t line;
} car_input_t;

typedef struct {
    car_state_t state;
    car_fault_t fault;
    uint8_t task, segment, laps_done; /* 项目、当前路段、完成圈数 */
    uint8_t point_events;             /* 到顶点的累计次数，用于声光提示 */
    char point;
    uint32_t elapsed_ms, segment_ms;
    float yaw_rad, heading_rad;       /* 实际车头角度、目标角度，单位 rad */
    uint16_t left_pwm, right_pwm;     /* 直接输出的左右轮正向 PWM */
    float last_line_error;
    bool saw_white_this_segment;
    bool end_line_confirmed;
    bool line_seen, line_previous_valid;
    uint16_t end_line_phase_ms;      /* 确认前计连续有效黑线时长，确认后计继续前移时长。 */
    uint16_t lost_line_ms, white_exit_ms, centered_exit_ms;
} car_t;

void car_init(car_t *car);
bool car_running(const car_t *car);
bool car_start(car_t *car, uint8_t task, bool imu_ok); /* task 取 1～4 */
void car_stop(car_t *car);
void car_fail(car_t *car, car_fault_t fault);
void car_tick(car_t *car, const car_input_t *input); /* 每 10ms 调用 */
const char *car_state_name(car_state_t state);
const char *car_fault_name(car_fault_t fault);
#endif
