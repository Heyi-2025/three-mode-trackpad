/*
 * EVT 02 接收器 · 板级 IO 实现（CH584F）。⚠️ 待实板验证。
 */
#include "CH58x_common.h"

#include "board_evt02.h"
#include "board_io.h"

static uint32_t pin_mask(uint16_t p)
{
    return (uint32_t)1u << EVT02_PIN_NUM(p);
}

static volatile uint32_t s_ms;

__INTERRUPT
__HIGH_CODE
void TMR0_IRQHandler(void)
{
    if (TMR0_GetITFlag(TMR0_3_IT_CYC_END)) {
        TMR0_ClearITFlag(TMR0_3_IT_CYC_END);
        s_ms++;
    }
}

uint32_t board_io_now_ms(void)
{
    return s_ms;
}

void board_io_init(void)
{
    HSECFG_Capacitance(HSECap_12p);   /* Y1 32MHz 12pF（board_evt02.h） */
    SetSysClock(SYSCLK_FREQ);

    /* LED 低有效：先输出高=灭 */
    GPIOB_SetBits(pin_mask(EVT02_RX_PIN_LED_R));
    GPIOB_ModeCfg(pin_mask(EVT02_RX_PIN_LED_R), GPIO_ModeOut_PP_5mA);
    GPIOB_SetBits(pin_mask(EVT02_RX_PIN_LED_B));
    GPIOB_ModeCfg(pin_mask(EVT02_RX_PIN_LED_B), GPIO_ModeOut_PP_5mA);

    /* 配对键：上拉输入，按下接地 */
    GPIOB_ModeCfg(pin_mask(EVT02_RX_PIN_PAIR), GPIO_ModeIN_PU);

    TMR0_TimerInit(GetSysClock() / 1000);
    TMR0_ITCfg(ENABLE, TMR0_3_IT_CYC_END);
    PFIC_EnableIRQ(TMR0_IRQn);
}

void board_io_led(uint8_t red_on, uint8_t blue_on)
{
    if (red_on) GPIOB_ResetBits(pin_mask(EVT02_RX_PIN_LED_R));
    else        GPIOB_SetBits(pin_mask(EVT02_RX_PIN_LED_R));
    if (blue_on) GPIOB_ResetBits(pin_mask(EVT02_RX_PIN_LED_B));
    else         GPIOB_SetBits(pin_mask(EVT02_RX_PIN_LED_B));
}

void board_io_led_tick(uint32_t now_ms, bool usb_configured, bool rf_linked, bool pairing)
{
    uint8_t slow = (uint8_t)((now_ms / 500) & 1u);
    uint8_t fast = (uint8_t)((now_ms / 100) & 1u);

    if (pairing) {
        board_io_led(fast, fast);
    } else if (!usb_configured) {
        board_io_led(0, slow);
    } else if (!rf_linked) {
        board_io_led(slow, 0);
    } else {
        board_io_led(0, 1);
    }
}

bool board_io_pair_pressed(void)
{
    return GPIOB_ReadPortPin(pin_mask(EVT02_RX_PIN_PAIR)) == 0;
}
