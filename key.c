#include "ti_msp_dl_config.h"
#include "key.h"

/* 底板按键 SW1(PB20)/SW2(PB19)/SW3(PA8) 均有 10k 上拉，按下接地为低电平。 */
uint8_t getkeysta(uint32_t key)
{
    if (key == KEY_KEY3_PIN)
        return DL_GPIO_readPins(KEY_KEY3_PORT, KEY_KEY3_PIN) == 0U;
    return DL_GPIO_readPins(GPIOB, key) == 0U;
}

uint8_t key_scan_pressed(void)
{
    static uint8_t stable[3], different[3];
    const uint32_t pins[3] = {KEY_KEY1_PIN, KEY_KEY2_PIN, KEY_KEY3_PIN};
    uint8_t events = 0;
    for (uint8_t i = 0; i < 3; ++i) {
        uint8_t raw = getkeysta(pins[i]);
        if (raw == stable[i]) different[i] = 0;
        else if (++different[i] >= 3U) {
            different[i] = 0;
            stable[i] = raw;
            if (raw) events |= (uint8_t)(1U << i);
        }
    }
    return events;
}
