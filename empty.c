/* 无编码器普通 PD 版：10ms 读灰度与陀螺仪 -> 路线状态机与双 PD 差速 -> 直接输出 PWM。 */
#include "ti_msp_dl_config.h"
#include "app_config.h"
#include "car.h"
#include "key.h"
#include "line_sensor.h"
#include "motor.h"
#include "mpu6050.h"
#include "uart.h"
#include "oled.h"
#include <stdio.h>

/* key_scan_pressed 的三位分别对应 SW1、SW2、SW3。 */
#define SW1_PRESSED (1U << 0)
#define SW2_PRESSED (1U << 1)
#define SW3_PRESSED (1U << 2)

static car_t car;
static car_input_t input;
static volatile uint32_t time_ms;
static volatile bool imu_ok;
static volatile uint8_t selected_task = 1;
static uint8_t last_point_events, consecutive_imu_failures;
static uint16_t beep_ms, brake_remaining_ms;

static void update_motors(bool was_running_at_tick_start)
{
    if (car_running(&car)) {
        motor_set_forward(car.left_pwm, car.right_pwm);
    } else if (was_running_at_tick_start) {
        /* 本拍刚从行驶转为停车，启动一次短路制动。 */
        motor_brake();
        brake_remaining_ms = 300;
    } else if (brake_remaining_ms > 0) {
        brake_remaining_ms -= CONTROL_PERIOD_MS;
        if (brake_remaining_ms == 0) motor_disable();
    }
}

static void update_indicators(void)
{
    if (car.point_events != last_point_events) {
        last_point_events = car.point_events;
        beep_ms = 200;
    }
    bool signal = beep_ms > 0 || (car.state == CAR_FAULT && time_ms % 500 < 100);
    /* 底板 LED1 为共阳 RGB（低电平点亮）：RED=到点/故障提示，GREEN=行驶中，BLUE=完赛。 */
    if (signal) DL_GPIO_clearPins(LED_LED0_PORT, LED_LED0_PIN);
    else DL_GPIO_setPins(LED_LED0_PORT, LED_LED0_PIN);
    if (car_running(&car)) DL_GPIO_clearPins(LED_LED1_PORT, LED_LED1_PIN);
    else DL_GPIO_setPins(LED_LED1_PORT, LED_LED1_PIN);
    if (car.state == CAR_DONE) DL_GPIO_clearPins(LED_LED2_PORT, LED_LED2_PIN);
    else DL_GPIO_setPins(LED_LED2_PORT, LED_LED2_PIN);

    if (signal == BUZZER_ACTIVE_LEVEL) DL_GPIO_setPins(ALARM_PORT, ALARM_BUZZER_PIN);
    else DL_GPIO_clearPins(ALARM_PORT, ALARM_BUZZER_PIN);
    if (beep_ms > 0) beep_ms -= CONTROL_PERIOD_MS;
}

void PID_TIMER_INST_IRQHandler(void)
{
    if (DL_Timer_getPendingInterrupt(PID_TIMER_INST) != DL_TIMER_IIDX_ZERO) return;
    time_ms += CONTROL_PERIOD_MS;
    bool was_running_at_tick_start = car_running(&car);

    /* 1. 读灰度和陀螺仪。短暂读失败时沿用上一次角速度，连续 5 次失败才判离线。 */
    input.line = line_sensor_read();
    if (imu_ok) {
        float yaw_rate_rad_s;
        if (mpu6050_read_yaw_rate(&yaw_rate_rad_s)) {
            input.yaw_rate_rad_s = yaw_rate_rad_s;
            consecutive_imu_failures = 0;
        } else if (++consecutive_imu_failures >= 5U) {
            imu_ok = false;
        }
    }
    input.imu_ok = imu_ok;

    /* 2. 先处理停车键。同一拍有多个按键事件时，SW3 优先，其次是 SW2、SW1。 */
    uint8_t pressed_keys = key_scan_pressed();
    if (pressed_keys & SW3_PRESSED) {
        car_stop(&car);
    } else if (pressed_keys & SW2_PRESSED) {
        car_stop(&car);
        if (!was_running_at_tick_start) {
            selected_task = (uint8_t)(selected_task % 4U + 1U); /* 车没在跑时循环选 M1～M4。 */
        }
    } else if ((pressed_keys & SW1_PRESSED) && !was_running_at_tick_start) {
        motor_disable();
        brake_remaining_ms = 0;
        car_start(&car, selected_task, imu_ok);
        last_point_events = car.point_events;
        if (car_running(&car)) beep_ms = 200;
    }

    /* 3. 更新路线状态，由陀螺仪 PD 或灰度 PD 直接计算左右轮 PWM。 */
    car_tick(&car, &input);
    update_motors(was_running_at_tick_start);
    update_indicators();
}

static void show_row(unsigned y, const char *text)
{
    OLED_ShowString(0, y, (u8 *)"                ", 16);
    OLED_ShowString(0, y, (u8 *)text, 16);
}

/* 第三行：8 位二进制掩码从左到右对应 OUT1～OUT8（bit0 在最左），1 表示该路读到黑线。 */
static void show_line_row(uint8_t mask, long yaw_deg)
{
    char row[17];
    for (unsigned i = 0; i < 8; ++i) row[i] = (mask & (1U << i)) ? '1' : '0';
    snprintf(row + 8, sizeof(row) - 8, " Y%+5ld", yaw_deg);
    show_row(32, row);
}

static void show_status(void)
{
    /* 只在复制状态快照时短暂关中断。 */
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    car_t status = car;
    car_input_t sensors = input;
    uint8_t task = selected_task;
    __set_PRIMASK(saved);
    const char *fault = car_fault_name(status.fault);

    char text[160];
    snprintf(text, sizeof(text),
        "M:%u %s %s pwm:%u,%u gray:%02X yaw10:%ld\r\n",
        (unsigned)task, car_state_name(status.state), fault,
        (unsigned)status.left_pwm, (unsigned)status.right_pwm,
        (unsigned)sensors.line.mask, (long)(status.yaw_rad * 572.957795f));
    UART_SendString(text);

    char row[17];
    snprintf(row, sizeof(row), "M%u %-8s %s", (unsigned)task, car_state_name(status.state), fault);
    show_row(0, row);
    snprintf(row, sizeof(row), "PWM %4u %4u", (unsigned)status.left_pwm, (unsigned)status.right_pwm);
    show_row(16, row);
    show_line_row(sensors.line.mask, (long)(status.yaw_rad * 57.2957795f));
    snprintf(row, sizeof(row), "L%u P%c T%lu", (unsigned)status.laps_done, status.point,
        (unsigned long)(status.elapsed_ms / 1000U));
    show_row(48, row);
    OLED_Refresh();
}

int main(void)
{
    __disable_irq();
    SYSCFG_DL_init();
    motor_init();
    car_init(&car);

    OLED_Init();
    show_row(0, "KEEP STILL");
    show_row(16, "IMU CALIBRATING");
    OLED_Refresh();
    UART_SendString("Keep still for MPU6050 calibration...\r\n");
    imu_ok = mpu6050_init_and_calibrate();
    if (!imu_ok) car_fail(&car, CAR_ERR_IMU);
    UART_SendString(imu_ok ? "IMU ready\r\n" : "IMU failed: check wiring and reset\r\n");

    NVIC_SetPriority(PID_TIMER_INST_INT_IRQN, 2);
    DL_Timer_clearInterruptStatus(PID_TIMER_INST, DL_TIMER_INTERRUPT_ZERO_EVENT);
    NVIC_ClearPendingIRQ(PID_TIMER_INST_INT_IRQN);
    NVIC_EnableIRQ(PID_TIMER_INST_INT_IRQN);
    DL_Timer_startCounter(PID_TIMER_INST);
    __enable_irq();

    uint32_t last_display = 0;
    while (1) {
        if (time_ms - last_display >= 500U) {
            last_display = time_ms;
            show_status();
        }
        __WFI();
    }
}
