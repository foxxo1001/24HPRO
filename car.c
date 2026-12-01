/* 无编码器版：基础 PWM + 直线陀螺仪 PD + 半圆灰度 PD，靠黑白线跳变与角度判顶点。 */
#include "car.h"
#include "app_config.h"
#include <math.h>
#include <string.h>

#define PI_F             3.14159265359f
#define DIAGONAL_ANGLE   0.6747409422f  /* atan2(800, 1000) ≈ 38.66 度 */
#define INWARD_BIAS_RAD  0.008f         /* 对角线向半圆内侧微偏约 0.5 度，兼顾防漏线与顶点精度 */

/* 四段固定为：直线、半圆、直线、半圆。 */
static const float normal_heading[4] = {0.0f, 0.0f, -PI_F, -PI_F};
static const float cross_heading[4] = {
    INWARD_BIAS_RAD,
    DIAGONAL_ANGLE,
    PI_F + 2.0f * DIAGONAL_ANGLE - INWARD_BIAS_RAD,
    PI_F + DIAGONAL_ANGLE
};

static float angle_error(float angle)
{
    while (angle > PI_F) angle -= 2.0f * PI_F;
    while (angle < -PI_F) angle += 2.0f * PI_F;
    return angle;
}

void car_init(car_t *car)
{
    memset(car, 0, sizeof(*car));
    car->task = 1;
    car->point = 'A';
}

bool car_running(const car_t *car)
{
    return car->state == CAR_TURN || car->state == CAR_STRAIGHT || car->state == CAR_ARC;
}

void car_stop(car_t *car)
{
    car->state = CAR_IDLE;
    car->fault = CAR_OK;
    car->left_pwm = car->right_pwm = 0;
}

void car_fail(car_t *car, car_fault_t fault)
{
    car_stop(car);
    car->state = CAR_FAULT;
    car->fault = fault;
}

/* 左转修正为正：左轮减 PWM、右轮加 PWM。转向量先夹到 ±base*ratio，ratio ≤ 1 故两轮不会为负（ratio=1 时单侧可为 0）；超限等比缩放。 */
static void set_pwm(car_t *car, float base_pwm, float steering_pwm, float steering_limit_ratio)
{
    float max_steering_pwm = base_pwm * steering_limit_ratio;
    if (steering_pwm > max_steering_pwm) steering_pwm = max_steering_pwm;
    if (steering_pwm < -max_steering_pwm) steering_pwm = -max_steering_pwm;
    float left_pwm = base_pwm - steering_pwm;
    float right_pwm = base_pwm + steering_pwm;
    float higher_pwm = fmaxf(left_pwm, right_pwm);
    if (higher_pwm > MOTOR_PWM_LIMIT) {
        /* 两轮用同一比例缩小 PWM，保留转弯时的左右轮比例。 */
        float scale = MOTOR_PWM_LIMIT / higher_pwm;
        left_pwm *= scale;
        right_pwm *= scale;
    }
    car->left_pwm = (uint16_t)(left_pwm + 0.5f);
    car->right_pwm = (uint16_t)(right_pwm + 0.5f);
}

/* 进入新路段：清零路段计时与寻线状态，设置本段目标航向。 */
static void begin_segment(car_t *car)
{
    float heading = car->task >= 3 ? cross_heading[car->segment] : normal_heading[car->segment];
    float error = angle_error(heading - car->yaw_rad);
    car->heading_rad = car->yaw_rad + error;
    car->segment_ms = 0;
    car->end_line_phase_ms = car->lost_line_ms = car->white_exit_ms = 0;
    car->saw_white_this_segment = car->end_line_confirmed = car->line_seen = car->line_previous_valid = false;
    car->last_line_error = 0.0f;
    car->centered_exit_ms = 0;
    car->state = (car->segment % 2 == 0) ? CAR_STRAIGHT : CAR_ARC;
    if (car->task >= 3 && fabsf(error) > CAR_TURN_ENTER_ERROR_RAD) car->state = CAR_TURN;
}

bool car_start(car_t *car, uint8_t task, bool imu_ok)
{
    if (car_running(car)) return false;
    car_init(car);
    car->task = task;
    if (!imu_ok) {
        car_fail(car, CAR_ERR_IMU);
        return false;
    }
    car->point_events = 1;
    begin_segment(car);
    return true;
}

/* 到达 B/C/D/A 后切换下一段，规定圈数走完即停车。 */
static void reach_point(car_t *car)
{
    const char *points = car->task <= 2 ? "ABCDA" : "ACBDA";
    car->point = points[car->segment + 1];
    ++car->point_events;
    if (++car->segment == 4) {
        car->segment = 0;
        ++car->laps_done;
    }
    unsigned laps = car->task == 4 ? 4U : 1U;
    if (car->task == 1 || car->laps_done == laps) {
        car_stop(car);
        car->state = CAR_DONE;
    } else {
        begin_segment(car);
    }
}

/* 直线：陀螺仪航向 PD 保直行；M1 到点前移停车，M2～M4 确认黑线后及时入弯。 */
static bool run_straight(car_t *car, const car_input_t *input)
{
    if (input->line.mask == 0U) car->saw_white_this_segment = true;

    if (car->saw_white_this_segment && car->segment_ms >= CAR_STRAIGHT_MIN_MS) {
        const uint32_t coast_ms = car->task == 1
            ? CAR_STRAIGHT_HIT_COAST_MS : CAR_STRAIGHT_TO_ARC_COAST_MS;
        if (car->end_line_confirmed) {
            car->end_line_phase_ms += CONTROL_PERIOD_MS;
            if (car->end_line_phase_ms >= coast_ms)
            {
                return true;
            }
        } else if (input->line.valid) {
            car->end_line_phase_ms += CONTROL_PERIOD_MS;
            if (car->end_line_phase_ms >= CAR_STRAIGHT_CONFIRM_MS) {
                car->end_line_confirmed = true;
                car->end_line_phase_ms = 0;
            }
        } else {
            car->end_line_phase_ms = 0;
        }
    }
    /* 前移完成和限时同拍时，上面的到点判断优先。 */
    if (car->segment_ms >= CAR_STRAIGHT_MAX_MS) {
        car_fail(car, CAR_ERR_LINE);
        return false;
    }

    uint32_t base_pwm = CAR_STRAIGHT_PWM;
    if (car->elapsed_ms < CAR_START_RAMP_MS) {
        uint32_t remaining_ms = CAR_START_RAMP_MS - car->elapsed_ms;
        base_pwm = (CAR_START_PWM * remaining_ms + CAR_STRAIGHT_PWM * car->elapsed_ms)
            / CAR_START_RAMP_MS;
    }

    float heading_error_rad = angle_error(car->heading_rad - car->yaw_rad);
    float steering_pwm = CAR_HEADING_KP * heading_error_rad - CAR_HEADING_KD * input->yaw_rate_rad_s;
    steering_pwm += base_pwm * (CAR_STRAIGHT_TRIM_PERCENT * 0.01f);
    set_pwm(car, base_pwm, steering_pwm, 0.85f);
    return false;
}

/* 半圆先给一个转弯差速，再用灰度偏差修正。出口可按灰度或转角判点。 */
static bool run_arc(car_t *car, const car_input_t *input)
{
    /* 左转取 +1，右转取 -1，沿本段方向转过的角度统一为正。 */
    int turn_direction = (car->task >= 3 && car->segment == 1) ? 1 : -1;
    float turned_rad = turn_direction * (car->yaw_rad - car->heading_rad);
    float remaining_rad = PI_F - turned_rad;
    bool within_exit_limit = remaining_rad >= -CAR_ARC_EXIT_OVERSHOOT_RAD;
    if (input->line.valid) {
        car->line_seen = true;
        car->lost_line_ms = 0;
        car->white_exit_ms = 0;
        /* 角度备用出口只认角窗内连续居中的读数。 */
        if (within_exit_limit && remaining_rad <= CAR_ARC_ARRIVAL_MARGIN_RAD
            && fabsf(input->line.error) <= CAR_ARC_CENTER_ERROR_MAX) {
            car->centered_exit_ms += CONTROL_PERIOD_MS;
            if (car->centered_exit_ms >= CAR_ARC_ARRIVAL_CONFIRM_MS) return true;
        } else {
            car->centered_exit_ms = 0;
        }
    } else {
        car->centered_exit_ms = 0;
        /* 全白必须始于出口区内的一次居中读数。失线后再转进出口区仍按丢线处理。 */
        bool left_centered_line = within_exit_limit && car->line_previous_valid
            && fabsf(car->last_line_error) <= CAR_ARC_CENTER_ERROR_MAX;
        if (input->line.mask == 0U && turned_rad >= CAR_ARC_EXIT_MIN_ANGLE_RAD
            && (left_centered_line || car->white_exit_ms > 0)) {
            car->white_exit_ms += CONTROL_PERIOD_MS;
            if (car->white_exit_ms >= CAR_ARC_WHITE_EXIT_MS) {
                /* 用出口切向校正漂移，留约 2° 补偿轮轴到终点的距离。 */
                float exit_yaw_rad = car->heading_rad + turn_direction * (PI_F - 0.035f);
                car->yaw_rad += 0.65f * angle_error(exit_yaw_rad - car->yaw_rad);
                return true;
            }
        } else {
            car->white_exit_ms = 0;
        }
        /* 无效读数统一计时，包括中途被打断的出口候选。 */
        car->lost_line_ms += CONTROL_PERIOD_MS;
        unsigned line_search_limit_ms = car->line_seen ? CAR_ARC_LOST_LINE_MS : CAR_ARC_FIND_LINE_MS;
        if (car->lost_line_ms >= line_search_limit_ms) {
            car_fail(car, CAR_ERR_LINE);
            return false;
        }
    }
    if (car->segment_ms >= CAR_ARC_MAX_MS) {
        car_fail(car, CAR_ERR_TIMEOUT);
        return false;
    }
    float base_pwm = remaining_rad < 0.30f ? CAR_ARC_PWM * 0.82f : CAR_ARC_PWM;
    float steering_pwm = turn_direction * CAR_ARC_FF_PWM * (base_pwm / CAR_ARC_PWM);
    if (car->task >= 3 && car->line_seen &&
        (fabsf(car->last_line_error) >= CAR_ARC_CENTER_ERROR_MAX || !input->line.valid)) {
        /* 保留原曲线前馈，减小前进量。用上一帧有效偏差避开刚入弯的端线瞬态。 */
        base_pwm *= CAR_CROSS_ARC_RECOVERY_SPEED_RATIO;
    }
    if (input->line.valid) {
        /* 上一拍也有效时才算偏差变化，重新见线的第一拍只看当前偏差。 */
        float line_error_change = car->line_previous_valid
            ? (input->line.error - car->last_line_error) : 0.0f;
        steering_pwm += CAR_LINE_KP * input->line.error + CAR_LINE_KD * line_error_change;
        car->last_line_error = input->line.error;
    } else if (input->line.mask == 0U && car->line_seen
        && fabsf(car->last_line_error) > CAR_ARC_CENTER_ERROR_MAX) {
        /* 从一侧滑出探头时，继续朝最后见线的一侧找线；找线仍受上面的超时保护。 */
        steering_pwm += CAR_LINE_KP * car->last_line_error;
    }
    car->line_previous_valid = input->line.valid;
    float steering_limit_ratio = car->task <= 2 ? CAR_NORMAL_ARC_STEER_RATIO : 0.92f;
    set_pwm(car, base_pwm, steering_pwm, steering_limit_ratio);
    return false;
}

void car_tick(car_t *car, const car_input_t *input)
{
    if (!input->imu_ok) {
        if (car_running(car)) car_fail(car, CAR_ERR_IMU);
        return;
    }
    car->yaw_rad += input->yaw_rate_rad_s * CONTROL_DT;
    if (!car_running(car)) return;

    car->elapsed_ms += CONTROL_PERIOD_MS;
    car->segment_ms += CONTROL_PERIOD_MS;

    /* M1～M4 各有总限时，单次对准车头还有自己的限时。 */
    const uint32_t task_timeout_ms[4] = {15000U, 35000U, 45000U, 180000U};
    if (car->elapsed_ms >= task_timeout_ms[car->task - 1]
        || (car->state == CAR_TURN && car->segment_ms > CAR_TURN_TIMEOUT_MS)) {
        car_fail(car, CAR_ERR_TIMEOUT);
        return;
    }

    if (car->state == CAR_TURN) {
        float heading_error_rad = angle_error(car->heading_rad - car->yaw_rad);
        if (fabsf(heading_error_rad) > CAR_TURN_DONE_ERROR_RAD) {
            float steering_pwm = CAR_HEADING_KP * heading_error_rad - CAR_HEADING_KD * input->yaw_rate_rad_s;
            float min_turn_pwm = CAR_TURN_PWM * 0.85f;
            if (heading_error_rad > 0.0f && steering_pwm < min_turn_pwm) {
                steering_pwm = min_turn_pwm;
            }
            if (heading_error_rad < 0.0f && steering_pwm > -min_turn_pwm) {
                steering_pwm = -min_turn_pwm;
            }
            /* 单侧轮近零速支点转向，最小化前冲半径且不反转 */
            set_pwm(car, CAR_TURN_PWM, steering_pwm, 1.0f);
            return;
        }
        car->segment_ms = 0;
        car->state = (car->segment % 2 == 0) ? CAR_STRAIGHT : CAR_ARC;
    }

    bool arrived = (car->state == CAR_STRAIGHT)
        ? run_straight(car, input)
        : run_arc(car, input);
    if (arrived) reach_point(car);
}

const char *car_state_name(car_state_t state)
{
    static const char *const names[] = {"IDLE", "TURN", "STRAIGHT", "ARC", "DONE", "FAULT"};
    return names[state];
}

const char *car_fault_name(car_fault_t fault)
{
    static const char *const names[] = {"OK", "IMU", "LINE", "TIME"};
    return names[fault];
}
