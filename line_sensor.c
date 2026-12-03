#include "ti_msp_dl_config.h"
#include "line_sensor.h"
#include "app_config.h"

/* OUT1~OUT8 对应从左到右的 S0~S7，左边为正，右边为负。 */

/* 8 路探头的位置坐标：S0(最左)=+3.5 … S7(最右)=-3.5。
   坐标 0 落在中间两路 S3/S4 的缝上；单位是相邻探头间距（"格"）。 */
static const float LINE_SENSOR_POSITION[8] = {
     3.5f,  2.5f,  1.5f,  0.5f,   /* S0 S1 S2 S3 ← 左 */
    -0.5f, -1.5f, -2.5f, -3.5f,   /* S4 S5 S6 S7 → 右 */
};

#define LINE_SENSOR_COUNT       8U
#define LINE_MAX_BLACK_SENSORS  5U   /* 超过 5 路黑：十字/起跑线/整车压偏，不可信 */

/* mask 的 bit i 对应第 i 路探头（S0 在最左），1 = 黑。 */
static bool line_sensor_is_black(uint8_t mask, unsigned index)
{
    return (mask & (1U << index)) != 0U;
}

line_sample_t line_decode(uint8_t mask)
{
    line_sample_t line = {0};
    line.mask = mask;

    /* ① 数有几路黑，并把它们的坐标加起来（平均后就是黑块中心）。 */
    unsigned black_count = 0;
    float position_sum = 0.0f;
    for (unsigned i = 0; i < LINE_SENSOR_COUNT; ++i) {
        if (line_sensor_is_black(mask, i)) {
            ++black_count;
            position_sum += LINE_SENSOR_POSITION[i];
        }
    }

    /* ② 数黑块被白隔成了几段：既是黑、左边又是白（或已没有左边）就算一段的开头。 */
    unsigned group_count = 0;
    for (unsigned i = 0; i < LINE_SENSOR_COUNT; ++i) {
        if (line_sensor_is_black(mask, i)
            && (i == 0U || !line_sensor_is_black(mask, i - 1U))) {
            ++group_count;
        }
    }

    /* ③ 三条判据全过，才算读到一条可信的线：
          至少一路黑（全白=丢线）、最多 5 路黑（再多=十字/起跑线/整车压偏）、
          只允许一整段（两块分开的黑不能平均成一条线）。 */
    line.valid = black_count >= 1U
        && black_count <= LINE_MAX_BLACK_SENSORS
        && group_count == 1U;

    /* 只有可信时才给偏差（黑块质心）；无效时保持 0，调用方必须先看 valid。 */
    if (line.valid) line.error = position_sum / (float)black_count;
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
        /* 原始 DO 的高低电平，统一转换成"这一位为 1 就是黑色"。 */
        if (high == LINE_BLACK_LEVEL) black |= (uint8_t)(1U << i);
    }
    /* 中间两路为黑色时，black=0x18，位置误差为 0。 */
    return line_decode(black);
}
