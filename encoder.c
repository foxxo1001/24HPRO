#include "ti_msp_dl_config.h"
#include "encoder.h"
#include "app_config.h"

/* 预留底板编码器驱动（左轮 CN3: PB6/PB7，右轮 CN1: PA21/PA22）。当前普通 PD 模式未调用。 */
static volatile int32_t counts[2];
static volatile int32_t totals[2];

void encoder_init(void)
{
    DL_GPIO_clearInterruptStatus(DC_MOTOR_AA_PORT, DC_MOTOR_AA_PIN);
    DL_GPIO_clearInterruptStatus(DC_MOTOR_BA_PORT, DC_MOTOR_BA_PIN);
    NVIC_ClearPendingIRQ(DC_MOTOR_GPIOB_INT_IRQN);
    NVIC_SetPriority(DC_MOTOR_GPIOB_INT_IRQN, 0);
    NVIC_EnableIRQ(DC_MOTOR_GPIOB_INT_IRQN);
    NVIC_EnableIRQ(DC_MOTOR_GPIOA_INT_IRQN);
}

void encoder_read_pair(int32_t *left, int32_t *right)
{
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    *left = counts[0];
    *right = counts[1];
    counts[0] = counts[1] = 0;
    __set_PRIMASK(saved);
}

void encoder_total_pair(int32_t *left, int32_t *right)
{
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    *left = totals[0];
    *right = totals[1];
    __set_PRIMASK(saved);
}

void GROUP1_IRQHandler(void)
{
    switch (DL_Interrupt_getPendingGroup(DL_INTERRUPT_GROUP_1)) {
        case DL_INTERRUPT_GROUP1_IIDX_GPIOB: {
            uint32_t status = DL_GPIO_getEnabledInterruptStatus(GPIOB, DC_MOTOR_AA_PIN);
            DL_GPIO_clearInterruptStatus(GPIOB, status);
            if ((status & DC_MOTOR_AA_PIN) != 0U) {
                int32_t step = DL_GPIO_readPins(DC_MOTOR_AB_PORT, DC_MOTOR_AB_PIN)
                    ? ENCODER_LEFT_SIGN : -ENCODER_LEFT_SIGN;
                counts[0] += step;
                totals[0] += step;
            }
            break;
        }
        case DL_INTERRUPT_GROUP1_IIDX_GPIOA: {
            uint32_t status = DL_GPIO_getEnabledInterruptStatus(GPIOA, DC_MOTOR_BA_PIN);
            DL_GPIO_clearInterruptStatus(GPIOA, status);
            if ((status & DC_MOTOR_BA_PIN) != 0U) {
                int32_t step = DL_GPIO_readPins(DC_MOTOR_BB_PORT, DC_MOTOR_BB_PIN)
                    ? ENCODER_RIGHT_SIGN : -ENCODER_RIGHT_SIGN;
                counts[1] += step;
                totals[1] += step;
            }
            break;
        }
        default: break;
    }
}
