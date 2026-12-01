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

    /* M2 的普通路线切向连续，C 点出口残差应由直线 PD 修正，不能触发支点转向。 */
    car_init(&car);
    assert(car_start(&car, 2, true));
    car.state = CAR_ARC;
    car.segment = 1;
    car.yaw_rad = -3.10f;
    car.heading_rad = 0.0f;
    car.line_seen = true;
    car.white_exit_ms = CAR_ARC_WHITE_EXIT_MS - CONTROL_PERIOD_MS;
    in = (car_input_t){.imu_ok = true};
    car_tick(&car, &in);
    assert(car.point == 'C' && car.segment == 2 && car.state == CAR_STRAIGHT);

    /* 交叉路线仍需在换段时对准新的对角线方向。 */
    car_init(&car);
    assert(car_start(&car, 3, true));
    car.state = CAR_ARC;
    car.segment = 1;
    car.yaw_rad = 3.10f;
    car.heading_rad = 0.0f;
    car.line_seen = true;
    car.white_exit_ms = CAR_ARC_WHITE_EXIT_MS - CONTROL_PERIOD_MS;
    car_tick(&car, &in);
    assert(car.point == 'B' && car.segment == 2 && car.state == CAR_TURN);

    /* M2 入弯读到端线瞬态时仍保持双轮明显前进，不能单侧近停。 */
    car_init(&car);
    assert(car_start(&car, 2, true));
    car.state = CAR_ARC;
    car.segment = 1;
    in = (car_input_t){.imu_ok = true, .line = line_decode(0x01)};
    car_tick(&car, &in);
    assert(car.state == CAR_ARC && car.left_pwm >= CAR_ARC_PWM * 0.30f
        && car.right_pwm >= CAR_ARC_PWM * 0.30f);

    /* 交叉路线保留原来的半圆纠偏能力。 */
    car_init(&car);
    assert(car_start(&car, 3, true));
    car.state = CAR_ARC;
    car.segment = 3;
    car_tick(&car, &in);
    assert(car.left_pwm == (uint16_t)(CAR_ARC_PWM * 0.08f + 0.5f)
        && car.right_pwm == (uint16_t)(CAR_ARC_PWM * 1.92f + 0.5f));

    /* 出口全白被无效花纹打断，此后即使陀螺仪转满半圈也不能记 B。 */
    car_init(&car);
    assert(car_start(&car, 3, true));
    car.state = CAR_ARC;
    car.segment = 1;
    car.heading_rad = 0.0f;
    car.yaw_rad = 3.0f;
    in.line = line_decode(0x18);
    car_tick(&car, &in);
    in.line = line_decode(0);
    for (unsigned ms = 0; ms < CAR_ARC_WHITE_EXIT_MS - CONTROL_PERIOD_MS; ms += CONTROL_PERIOD_MS) {
        car_tick(&car, &in);
    }
    in.line = line_decode(0x81);
    car_tick(&car, &in);
    assert(car.state == CAR_ARC && car.white_exit_ms == 0);
    car.yaw_rad = 3.15f;
    in.line = line_decode(0);
    for (unsigned ms = 0; ms < CAR_ARC_LOST_LINE_MS; ms += CONTROL_PERIOD_MS) car_tick(&car, &in);
    assert(car.state == CAR_FAULT && car.fault == CAR_ERR_LINE && car.point_events == 1);
}

static void arc_exit_tests(void)
{
    car_t car;
    car_init(&car);
    assert(car_start(&car, 4, true));
    car.state = CAR_ARC;
    car.segment = 1;
    car.heading_rad = 0.0f;
    car_input_t in = {.imu_ok = true, .line = line_decode(0x18)};

    /* 较慢的合法半圆仍可运行，持续居中但没有任何转角最终必须独立停车。 */
    for (unsigned ms = CONTROL_PERIOD_MS; ms < CAR_ARC_MAX_MS; ms += CONTROL_PERIOD_MS)
        car_tick(&car, &in);
    assert(car.state == CAR_ARC && car.point_events == 1);
    car_tick(&car, &in);
    assert(car.state == CAR_FAULT && car.fault == CAR_ERR_TIMEOUT && car.point_events == 1);
    assert(car.left_pwm == 0 && car.right_pwm == 0);

    assert(car_start(&car, 4, true));
    car.state = CAR_ARC;
    car.segment = 1;
    car.heading_rad = 0.0f;
    car.yaw_rad = 3.14159f;
    for (unsigned ms = CONTROL_PERIOD_MS; ms < CAR_ARC_ARRIVAL_CONFIRM_MS; ms += CONTROL_PERIOD_MS)
        car_tick(&car, &in);
    assert(car.state == CAR_ARC);
    in.line = line_decode(0x01); /* 有效但只压在边缘，打断连续居中。 */
    car_tick(&car, &in);
    in.line = line_decode(0x18);
    for (unsigned ms = CONTROL_PERIOD_MS; ms < CAR_ARC_ARRIVAL_CONFIRM_MS; ms += CONTROL_PERIOD_MS)
        car_tick(&car, &in);
    assert(car.state == CAR_ARC);
    car_tick(&car, &in);
    assert(car.point == 'B' && car.point_events == 2);

    /* 已转到约 210° 才重新见线，无论持续居中还是随后全白，都不得误报顶点。 */
    car_stop(&car);
    assert(car_start(&car, 4, true));
    car.state = CAR_ARC;
    car.segment = 1;
    car.heading_rad = 0.0f;
    car.yaw_rad = 3.66519f;
    for (unsigned ms = 0; ms < CAR_ARC_ARRIVAL_CONFIRM_MS; ms += CONTROL_PERIOD_MS)
        car_tick(&car, &in);
    in.line = line_decode(0);
    for (unsigned ms = 0; ms < CAR_ARC_WHITE_EXIT_MS; ms += CONTROL_PERIOD_MS)
        car_tick(&car, &in);
    assert(car.state == CAR_ARC && car.point_events == 1 && car.white_exit_ms == 0);

    /* 窗内从居中线驶入全白可继续确认，即使后续角度转出了上限。 */
    car.yaw_rad = 3.22f;
    in.line = line_decode(0x18);
    car_tick(&car, &in);
    in.line = line_decode(0);
    car_tick(&car, &in);
    car.yaw_rad = 3.24f;
    for (unsigned ms = CONTROL_PERIOD_MS; ms < CAR_ARC_WHITE_EXIT_MS; ms += CONTROL_PERIOD_MS)
        car_tick(&car, &in);
    assert(car.point == 'B' && car.point_events == 2);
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

typedef enum {
    TRACK_NORMAL, TRACK_NO_LINE, TRACK_LOST_IN_ARC, TRACK_BRIEF_GAPS, TRACK_WEAK_STEERING,
    TRACK_LEFT_WHEEL_SLOW, TRACK_RIGHT_WHEEL_SLOW
} track_case_t;

static void simulate(unsigned task, track_case_t track, bool slew_speed, float gyro_drift_rad_s)
{
    car_t car;
    car_init(&car);
    assert(car_start(&car, (uint8_t)task, true));
    float x = 0.0f, y = 0.0f;
    float yaw = task >= 3 ? -atan2f(800.0f, 1000.0f) : 0.0f;
    float actual_left = 0.0f, actual_right = 0.0f;
    float max_point_error = 0.0f;
    float max_outside_mm = 0.0f;
    bool expect_line_fault = track == TRACK_NO_LINE || track == TRACK_LOST_IN_ARC;
    unsigned gap_segments = 0, gap_ticks = 0;
    unsigned events = car.point_events;
    char visited[32] = "A";
    unsigned visited_length = 1;

    for (unsigned tick = 0; tick < 24000 && car_running(&car); ++tick) {
        assert(car.left_pwm <= MOTOR_PWM_LIMIT && car.right_pwm <= MOTOR_PWM_LIMIT);
        float left = (float)car.left_pwm * SIM_MM_S_PER_PWM;
        float right = (float)car.right_pwm * SIM_MM_S_PER_PWM;
        /* 固定轮速差作用于全程，包括转向及半圆。 */
        if (track == TRACK_LEFT_WHEEL_SLOW) left *= 0.90f;
        if (track == TRACK_RIGHT_WHEEL_SLOW) right *= 0.90f;
        if (slew_speed) {
            /* 模拟电机加减速惯性与 60ms 一阶机械响应。 */
            actual_left += (left - actual_left) * CONTROL_DT / (0.06f + CONTROL_DT);
            actual_right += (right - actual_right) * CONTROL_DT / (0.06f + CONTROL_DT);
            left = actual_left;
            right = actual_right;
        }
        float ds = (left + right) * 0.5f * CONTROL_DT;
        float da = (right - left) / SIM_TRACK_MM * CONTROL_DT;
        bool on_arc = car.state == CAR_ARC;
        if (on_arc && track == TRACK_WEAK_STEERING) da *= 0.30f;
        x += ds * cosf(yaw + da * 0.5f);
        y += ds * sinf(yaw + da * 0.5f);
        yaw += da;

        if (on_arc && track == TRACK_BRIEF_GAPS && !(gap_segments & (1U << car.segment))
            && fabsf(car.yaw_rad - car.heading_rad) >= 2.618f) {
            /* 两个半圆都在约 150° 时遮住探头 240 ms，之后恢复真实场地读数。 */
            gap_segments |= 1U << car.segment;
            gap_ticks = 240U / CONTROL_PERIOD_MS;
        }
        bool hide_line = track == TRACK_NO_LINE || gap_ticks > 0
            || (track == TRACK_LOST_IN_ARC && on_arc && car.line_seen && car.segment_ms > 1500U);
        if (gap_ticks > 0) --gap_ticks;
        car_input_t in = {
            .yaw_rate_rad_s = da / CONTROL_DT + gyro_drift_rad_s,
            .imu_ok = true,
            .line = hide_line ? line_decode(0) : field_line(x, y, yaw)
        };
        if (on_arc && !expect_line_fault) {
            float center_x = car.segment == 1 ? 1000.0f : 0.0f;
            float radial_error = hypotf(x - center_x, y + 400.0f) - 400.0f;
            max_outside_mm = fmaxf(max_outside_mm, radial_error);
            assert(fabsf(radial_error) < 80.0f);
        }
        car_tick(&car, &in);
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
    printf("task %u slew=%u drift=%.4f track=%d: %s/%s visits=%s t=%.2f s max_point_error=%.1f mm peak_outside=%.1f mm\n",
        task, slew_speed, gyro_drift_rad_s, (int)track,
        car_state_name(car.state), car_fault_name(car.fault),
        visited, car.elapsed_ms / 1000.0f, max_point_error, max_outside_mm);

    if (expect_line_fault) {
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
        if (track == TRACK_BRIEF_GAPS) assert(gap_segments == ((1U << 1) | (1U << 3)));
    }
}

int main(int argc, char **argv)
{
    setbuf(stdout, NULL);
    if (argc == 2 && strcmp(argv[1], "left-slow") == 0) {
        simulate(4, TRACK_LEFT_WHEEL_SLOW, true, 0.0f);
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "right-slow") == 0) {
        simulate(4, TRACK_RIGHT_WHEEL_SLOW, true, 0.0f);
        return 0;
    }
    assert(argc == 1);
    basic_tests();
    arc_exit_tests();

    for (unsigned task = 1; task <= 4; ++task) {
        simulate(task, TRACK_NORMAL, false, 0.0f);
        simulate(task, TRACK_NORMAL, true, 0.0f);
    }
    /* 验证 M4 四圈在陀螺仪持续零偏漂移（约 ±0.12 deg/s）下仍能靠半圆切向自动消漂完赛。 */
    simulate(4, TRACK_NORMAL, true,  0.0020f);
    simulate(4, TRACK_NORMAL, true, -0.0020f);
    simulate(2, TRACK_NO_LINE, true, 0.0f);
    simulate(3, TRACK_LOST_IN_ARC, true, 0.0f);
    simulate(3, TRACK_BRIEF_GAPS, true, 0.0f);
    simulate(3, TRACK_WEAK_STEERING, true, 0.0f);
    puts("All encoderless PD car tests passed.");
    return 0;
}
