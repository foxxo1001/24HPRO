#include "ti_msp_dl_config.h"
#include "motor.h"
#include "app_config.h"

/* 底板双 DRV8870（左轮 U3/CN3: TIMA1 PB2/PB3；右轮 U2/CN1: TIMG7 PA28/PA31）：
 * 80MHz 中心对齐 PWM（timerCount=8000 -> 10kHz，半周期满量程 4000）：
 *   CC = 4000 -> 输出恒低 0；CC = 0 -> 输出恒高 1。
 * DRV8870 慢衰减调制（Drive-Brake，TI 手册 7.3.1 节推荐）：
 *   正转 (OUT1->OUT2)：IN1 恒高 (CC=0)，IN2 低脉宽占比 = duty/4000 (CC=duty)
 *   反转 (OUT2->OUT1)：IN1 低脉宽占比 = duty/4000 (CC=duty)，IN2 恒高 (CC=0)
 *   短路刹车 (1, 1)  ：IN1=1, IN2=1 (CC0=0, CC1=0)
 *   断电滑行 (0, 0)  ：IN1=0, IN2=0 (CC0=4000, CC1=4000，1ms 后自动休眠)
 */
#define PWM_FULL_SCALE 4000U

static void drv8870_write(GPTIMER_Regs *inst, uint16_t duty, int sign)
{
    if (sign > 0) {
        DL_Timer_setCaptureCompareValue(inst, 0U,   DL_TIMER_CC_0_INDEX);
        DL_Timer_setCaptureCompareValue(inst, duty, DL_TIMER_CC_1_INDEX);
    } else {
        DL_Timer_setCaptureCompareValue(inst, duty, DL_TIMER_CC_0_INDEX);
        DL_Timer_setCaptureCompareValue(inst, 0U,   DL_TIMER_CC_1_INDEX);
    }
}

void motor_disable(void)
{
    DL_Timer_setCaptureCompareValue(PWM_L_INST, PWM_FULL_SCALE, DL_TIMER_CC_0_INDEX);
    DL_Timer_setCaptureCompareValue(PWM_L_INST, PWM_FULL_SCALE, DL_TIMER_CC_1_INDEX);
    DL_Timer_setCaptureCompareValue(PWM_R_INST, PWM_FULL_SCALE, DL_TIMER_CC_0_INDEX);
    DL_Timer_setCaptureCompareValue(PWM_R_INST, PWM_FULL_SCALE, DL_TIMER_CC_1_INDEX);
}

void motor_init(void)
{
    motor_disable();
}

void motor_brake(void)
{
    DL_Timer_setCaptureCompareValue(PWM_L_INST, 0U, DL_TIMER_CC_0_INDEX);
    DL_Timer_setCaptureCompareValue(PWM_L_INST, 0U, DL_TIMER_CC_1_INDEX);
    DL_Timer_setCaptureCompareValue(PWM_R_INST, 0U, DL_TIMER_CC_0_INDEX);
    DL_Timer_setCaptureCompareValue(PWM_R_INST, 0U, DL_TIMER_CC_1_INDEX);
}

void motor_set_forward(uint16_t left, uint16_t right)
{
    drv8870_write(PWM_L_INST, left, MOTOR_LEFT_FORWARD_SIGN);
    drv8870_write(PWM_R_INST, right, MOTOR_RIGHT_FORWARD_SIGN);
}
