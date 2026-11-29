#include "ti_msp_dl_config.h"
#include "car.h"
#include "pid.h"
#include "app_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define SIM_TRACK_MM        128.0f
#define SIM_MM_S_PER_PWM    0.20f  /* 模拟电机：1300 PWM ≈ 260 mm/s */
#define SIM_SENSOR_FWD_MM   50.0f

uint32_t test_gpio_input;

static void basic_tests(void)
{
    /* 从 GPIO 电平验证白底、居中和两侧边缘的灰度位置。 */
    uint32_t white = LINE_BLACK_LEVEL == 0 ? UINT32_MAX : 0;
    test_gpio_input = white;
    assert(line_sensor_read().mask == 0);
    test_gpio_input = white ^ (LINE_S3_PIN | LINE_S4_PIN);
    line_sample_t center = line_sensor_read();
    assert(center.mask == 0x18 && center.valid && center.error == 0.0f);
    test_gpio_input = white ^ LINE_S0_PIN;
    line_sample_t left = line_sensor_read();
    assert(left.mask == 0x01 && left.valid && left.error == 3.5f);
    test_gpio_input = white ^ LINE_S6_PIN;
    line_sample_t near_right = line_sensor_read();
    assert(near_right.mask == 0x40 && near_right.valid && near_right.error == -2.5f);
    test_gpio_input = white ^ LINE_S7_PIN;
    line_sample_t right = line_sensor_read();
    assert(right.mask == 0x80 && right.valid && right.error == -3.5f);
    assert(!line_decode(0x00).valid);
    assert(line_decode(0x1F).valid);
    assert(!line_decode(0x3F).valid);
    assert(!line_decode(0x81).valid);
    assert(!line_decode(0xFF).valid);

    car_t car;
    car_init(&car);
    assert(!car_start(&car, 1, false) && car.fault == CAR_ERR_IMU);
    assert(car_start(&car, 1, true));
    assert(!car_start(&car, 2, true));
    car_input_t in = {.imu_ok = false};
    car_tick(&car, &in);
    assert(car.fault == CAR_ERR_IMU && car.left_pwm == 0 && car.right_pwm == 0);
    car_stop(&car);
    assert(car.state == CAR_IDLE && car.right_pwm == 0);
    assert(car_start(&car, 1, true));
    in = (car_input_t){.imu_ok = true};
    do {
        car_tick(&car, &in);
        float progress = fminf(1.0f, (float)car.elapsed_ms / CAR_START_RAMP_MS);
        float expected_pwm = (1.0f - progress) * CAR_START_PWM + progress * CAR_STRAIGHT_PWM;
        assert(car.left_pwm == car.right_pwm && fabsf(car.left_pwm - expected_pwm) <= 1.0f);
    } while (car.elapsed_ms < CAR_START_RAMP_MS);
    assert(car.left_pwm == CAR_STRAIGHT_PWM);
    car.elapsed_ms = 14990;
    car_tick(&car, &in);
    assert(car.fault == CAR_ERR_TIMEOUT);

    pid_ctrl_t pid;
    PID_init(&pid, 10, 2, 0, 100, 80);
    for (int i = 0; i < 1000; ++i) {
        float out = PID_calc(&pid, 0, 100);
        assert(out == 100 && pid.i_out == 0);
    }
    assert(PID_calc(&pid, 100, 0) == 0 && pid.i_out == 0);
    PID_clear(&pid);
    assert(PID_calc(&pid, 5, 0) == 0);

    /* M2 确认黑线后下一拍入弯；M1 仍保留到点前移。 */
    car_init(&car);
    assert(car_start(&car, 2, true));
    car.saw_white_this_segment = true;
    car.segment_ms = CAR_STRAIGHT_MIN_MS;
    car.end_line_confirmed = true;
    car.end_line_phase_ms = CAR_STRAIGHT_CONFIRM_MS;
    in = (car_input_t){.imu_ok = true, .line = line_decode(0x18)};
    car_tick(&car, &in);
    assert(car.segment == 1 && car.state == CAR_ARC);

    car_init(&car);
    assert(car_start(&car, 1, true));
    car.saw_white_this_segment = true;
    car.segment_ms = CAR_STRAIGHT_MIN_MS;
    car.end_line_confirmed = true;
    car.end_line_phase_ms = CAR_STRAIGHT_CONFIRM_MS;
    car_tick(&car, &in);
    assert(car.segment == 0 && car.state == CAR_STRAIGHT);
}

/* 独立的场地几何模型：8 路灰度（间距 12mm），黑线只在左右半圆上，直线区全白。 */
static line_sample_t field_line(float x, float y, float yaw)
{
    uint8_t mask = 0;
    for (unsigned i = 0; i < 8; ++i) {
        float lateral = (3.5f - (float)i) * 12.0f;
        float sx = x + SIM_SENSOR_FWD_MM * cosf(yaw) - lateral * sinf(yaw);
        float sy = y + SIM_SENSOR_FWD_MM * sinf(yaw) + lateral * cosf(yaw);
        bool left = sx <= 0.0f && fabsf(hypotf(sx, sy + 400.0f) - 400.0f) <= 9.0f;
        bool right = sx >= 1000.0f && fabsf(hypotf(sx - 1000.0f, sy + 400.0f) - 400.0f) <= 9.0f;
        if (left || right) mask |= (uint8_t)(1U << i);
    }
    return line_decode(mask);
}

static void simulate(unsigned task, unsigned remove_line, bool slew_speed, float gyro_drift_rad_s)
{
    car_t car;
    car_init(&car);
    assert(car_start(&car, (uint8_t)task, true));
    float x = 0.0f, y = 0.0f;
    float yaw = task >= 3 ? -atan2f(800.0f, 1000.0f) : 0.0f;
    float actual_left = 0.0f, actual_right = 0.0f;
    float max_point_error = 0.0f;
    unsigned events = car.point_events;
    char visited[32] = "A";
    unsigned visited_length = 1;

    for (unsigned tick = 0; tick < 24000 && car_running(&car); ++tick) {
        assert(car.left_pwm <= MOTOR_PWM_LIMIT && car.right_pwm <= MOTOR_PWM_LIMIT);
        float left = (float)car.left_pwm * SIM_MM_S_PER_PWM;
        float right = (float)car.right_pwm * SIM_MM_S_PER_PWM;
        if (slew_speed) {
            /* 模拟电机加减速惯性与 60ms 一阶机械响应。 */
            actual_left += (left - actual_left) * CONTROL_DT / (0.06f + CONTROL_DT);
            actual_right += (right - actual_right) * CONTROL_DT / (0.06f + CONTROL_DT);
            left = actual_left;
            right = actual_right;
        }
        float ds = (left + right) * 0.5f * CONTROL_DT;
        float da = (right - left) / SIM_TRACK_MM * CONTROL_DT;
        x += ds * cosf(yaw + da * 0.5f);
        y += ds * sinf(yaw + da * 0.5f);
        yaw += da;

        bool hide_line = (remove_line == 1U)
            || (remove_line == 2U && car.state == CAR_ARC && car.line_seen && car.segment_ms > 1500U);
        car_input_t in = {
            .yaw_rate_rad_s = da / CONTROL_DT + gyro_drift_rad_s,
            .imu_ok = true,
            .line = hide_line ? line_decode(0) : field_line(x, y, yaw)
        };
        car_tick(&car, &in);

        if (car.state == CAR_ARC && !remove_line) {
            float center_x = car.segment == 1 ? 1000.0f : 0.0f;
            assert(fabsf(hypotf(x - center_x, y + 400.0f) - 400.0f) < 80.0f);
        }
        if (events != car.point_events) {
            events = car.point_events;
            visited[visited_length++] = car.point;
            visited[visited_length] = '\0';
            float px = (car.point == 'B' || car.point == 'C') ? 1000.0f : 0.0f;
            float py = (car.point == 'C' || car.point == 'D') ? -800.0f : 0.0f;
            float error = hypotf(x - px, y - py);
            max_point_error = fmaxf(max_point_error, error);
        }
    }
    printf("task %u slew=%u drift=%.4f remove_line=%u: %s/%s visits=%s t=%.2f s max_point_error=%.1f mm\n",
        task, slew_speed, gyro_drift_rad_s, remove_line,
        car_state_name(car.state), car_fault_name(car.fault),
        visited, car.elapsed_ms / 1000.0f, max_point_error);

    if (remove_line) {
        assert(car.state == CAR_FAULT && car.fault == CAR_ERR_LINE);
    } else {
        assert(car.state == CAR_DONE && car.fault == CAR_OK);
        unsigned expected_events = task == 1 ? 2U : (task == 4 ? 17U : 5U);
        assert(car.point_events == expected_events);
        static const char *const expected_routes[] = {
            "AB", "ABCDA", "ACBDA", "ACBDACBDACBDACBDA"
        };
        assert(strcmp(visited, expected_routes[task - 1]) == 0);
        assert(car.laps_done == (task == 1 ? 0U : (task == 4 ? 4U : 1U)));
        assert(max_point_error < 75.0f); /* 小于车身投影可覆盖范围 */
        assert(car.elapsed_ms < (task == 1 ? 15000U : (task == 2 ? 30000U : (task == 3 ? 40000U : 180000U))));
        assert(car.left_pwm == 0 && car.right_pwm == 0);
    }
}

int main(void)
{
    setbuf(stdout, NULL);
    basic_tests();

    for (unsigned task = 1; task <= 4; ++task) {
        simulate(task, 0, false, 0.0f);
        simulate(task, 0, true, 0.0f);
    }
    /* 验证 M4 四圈在陀螺仪持续零偏漂移（约 ±0.12 deg/s）下仍能靠半圆切向自动消漂完赛。 */
    simulate(4, 0, true,  0.0020f);
    simulate(4, 0, true, -0.0020f);
    simulate(2, 1, true, 0.0f);
    simulate(3, 2, true, 0.0f);
    puts("All encoderless PD car tests passed.");
    return 0;
}
