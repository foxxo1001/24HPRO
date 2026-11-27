#include "ti_msp_dl_config.h"
#include "line_sensor.h"
#include "app_config.h"

/* OUT1~OUT8 对应从左到右的 S0~S7，左边为正，右边为负。 */
line_sample_t line_decode(uint8_t mask)
{
    line_sample_t line = {0};
    float black_position_sum = 0.0f;
    unsigned black_sensor_count = 0;
    unsigned black_group_count = 0;
    bool previous_sensor_is_black = false;
    line.mask = mask;
    for (unsigned i = 0; i < 8; ++i) {
        bool sensor_is_black = (mask & (1U << i)) != 0;
        if (sensor_is_black) {
            ++black_sensor_count;
            black_position_sum += 3.5f - (float)i; /* 第 4、5 路之间为零点。 */
            if (!previous_sensor_is_black) ++black_group_count;
        }
        previous_sensor_is_black = sensor_is_black;
    }
    /* 只接受一组相邻的黑色探头，避免把两块分开的黑色平均成一条线。 */
    line.valid = black_sensor_count >= 1 && black_sensor_count <= 5 && black_group_count == 1;
    if (line.valid) line.error = black_position_sum / (float)black_sensor_count;
    return line;
}

line_sample_t line_sensor_read(void)
{
    const uint32_t levels[8] = {
        DL_GPIO_readPins(LINE_S0_PORT, LINE_S0_PIN),
        DL_GPIO_readPins(LINE_S1_PORT, LINE_S1_PIN),
        DL_GPIO_readPins(LINE_S2_PORT, LINE_S2_PIN),
        DL_GPIO_readPins(LINE_S3_PORT, LINE_S3_PIN),
        DL_GPIO_readPins(LINE_S4_PORT, LINE_S4_PIN),
        DL_GPIO_readPins(LINE_S5_PORT, LINE_S5_PIN),
        DL_GPIO_readPins(LINE_S6_PORT, LINE_S6_PIN),
        DL_GPIO_readPins(LINE_S7_PORT, LINE_S7_PIN)
    };
    uint8_t black = 0;
    for (unsigned i = 0; i < 8; ++i) {
        unsigned high = levels[i] != 0U;
        /* 原始 DO 的高低电平，统一转换成“这一位为 1 就是黑色”。 */
        if (high == LINE_BLACK_LEVEL) black |= (uint8_t)(1U << i);
    }
    /* 中间两路为黑色时，black=0x18，位置误差为 0。 */
    return line_decode(black);
}
