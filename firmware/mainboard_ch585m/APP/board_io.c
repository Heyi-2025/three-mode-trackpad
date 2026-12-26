/*
 * EVT 02 主板 · 板级 IO 实现（CH585M）。⚠️ 待实板验证。
 * WCH SDK 接口名取自 CH585EVT_ZIP 例程（GPIO/TMR/ADC/CLK）。
 */
#include "CH58x_common.h"

#include "board_evt02.h"
#include "board_io.h"

/* ---------------- 引脚辅助 ---------------- */
static uint32_t pin_mask(uint16_t p)
{
    return (uint32_t)1u << EVT02_PIN_NUM(p);
}
/* ---------------- 1ms 时基 ---------------- */
static volatile uint32_t s_ms;

void board_io_tick_1ms_isr(void)
{
    s_ms++;
}

__INTERRUPT
__HIGH_CODE
void TMR0_IRQHandler(void)
{
    if (TMR0_GetITFlag(TMR0_3_IT_CYC_END)) {
        TMR0_ClearITFlag(TMR0_3_IT_CYC_END);
        board_io_tick_1ms_isr();
    }
}

uint32_t board_io_now_ms(void)
{
    return s_ms;
}

/* ---------------- 初始化 ---------------- */
void board_io_init(void)
{
    /* Y1 32MHz 12pF（board_evt02.h）；起振不稳时按 WCH 建议改 18p */
    HSECFG_Capacitance(HSECap_12p);
    SetSysClock(SYSCLK_FREQ);

    /* 电源使能：先拉低（板上下拉保持关断，等 board_io_power_up 时序） */
    GPIOB_ModeCfg(pin_mask(EVT02_PIN_EN_3V3), GPIO_ModeOut_PP_5mA);
    GPIOB_ResetBits(pin_mask(EVT02_PIN_EN_3V3));
    GPIOA_ModeCfg(pin_mask(EVT02_PIN_EN_5V), GPIO_ModeOut_PP_5mA);
    GPIOA_ResetBits(pin_mask(EVT02_PIN_EN_5V));

    /* 双色 LED 低有效：输出高=灭 */
    GPIOA_SetBits(pin_mask(EVT02_PIN_LED_R));
    GPIOA_ModeCfg(pin_mask(EVT02_PIN_LED_R), GPIO_ModeOut_PP_5mA);
    GPIOB_SetBits(pin_mask(EVT02_PIN_LED_B));
    GPIOB_ModeCfg(pin_mask(EVT02_PIN_LED_B), GPIO_ModeOut_PP_5mA);

    /* WAKE 输入上拉（按下接地） */
    GPIOB_ModeCfg(pin_mask(EVT02_PIN_WAKE), GPIO_ModeIN_PU);

    /* SW1 触点导通组合待测。固定输出版本只设上拉输入，不驱动相连触点 */
    GPIOA_ModeCfg(pin_mask(EVT02_PIN_MODE_1), GPIO_ModeIN_PU);
    GPIOA_ModeCfg(pin_mask(EVT02_PIN_MODE_2), GPIO_ModeIN_PU);
    GPIOA_ModeCfg(pin_mask(EVT02_PIN_MODE_3), GPIO_ModeIN_PU);
    GPIOB_ModeCfg(pin_mask(EVT02_PIN_MODE_4), GPIO_ModeIN_PU);

    /* VBAT_ADC（PA4/A0）：浮空输入 + 关数字输入缓冲（照 ADC 例程写法） */
    GPIOA_ModeCfg(pin_mask(EVT02_PIN_VBAT_ADC), GPIO_ModeIN_Floating);
    GPIOADigitalCfg(DISABLE, pin_mask(EVT02_PIN_VBAT_ADC));
    ADC_ChannelCfg(0);                              /* PA4 = A0 */
    ADC_ExtSingleChSampInit(SampleFreq_8_or_4, ADC_PGA_0);
    (void)ADC_ExcutSingleConver();                  /* 丢弃首次采样 */
    ADC_ClearITFlag();

    /* 1ms 节拍 */
    TMR0_TimerInit(GetSysClock() / 1000);
    TMR0_ITCfg(ENABLE, TMR0_3_IT_CYC_END);
    PFIC_EnableIRQ(TMR0_IRQn);
}

void board_io_power_up(void)
{
    /* 3V3 先上（TPS22919），稳定后升压 5V（TPS61240 → J1.14 给 A1466） */
    GPIOB_SetBits(pin_mask(EVT02_PIN_EN_3V3));
    mDelaymS(20);
    GPIOA_SetBits(pin_mask(EVT02_PIN_EN_5V));
    mDelaymS(50);
}

/* ---------------- LED ---------------- */
void board_io_led(uint8_t red_on, uint8_t blue_on)
{
    if (red_on) GPIOA_ResetBits(pin_mask(EVT02_PIN_LED_R));
    else        GPIOA_SetBits(pin_mask(EVT02_PIN_LED_R));
    if (blue_on) GPIOB_ResetBits(pin_mask(EVT02_PIN_LED_B));
    else         GPIOB_SetBits(pin_mask(EVT02_PIN_LED_B));
}

/* SW2 配对键 */
bool board_io_wake_pressed(void)
{
    return GPIOB_ReadPortPin(pin_mask(EVT02_PIN_WAKE)) == 0;
}

/* ---------------- VBAT ADC ---------------- */
uint16_t board_io_vbat_raw(void)
{
    ADC_ClearITFlag();
    return ADC_ExcutSingleConver();
}
