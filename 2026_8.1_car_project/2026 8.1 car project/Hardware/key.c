#include "key.h"

/*
 * 板载BLS：
 * PA18 / GPIOA.18 / IOMUX_PINCM40
 *
 * 参考工程的keyValue()表明：
 * - 松开时PA18为低电平；
 * - 按下时PA18为高电平。
 *
 * 因此本版本给PA18启用内部下拉和输入迟滞，防止松开时
 * 输入悬空。按键状态机还要求上电后先稳定松开约100ms，
 * 才允许产生短按或长按事件。
 */
#define BLS_PORT       GPIOA
#define BLS_PIN        DL_GPIO_PIN_18
#define BLS_IOMUX      IOMUX_PINCM40

volatile uint8_t g_bls_raw_level = 0U;

static uint8_t g_bls_last_raw_level = 0U;
static uint8_t g_bls_stable_level = 0U;
static uint8_t g_bls_is_armed = 0U;
static uint8_t g_bls_press_active = 0U;
static uint8_t g_bls_long_event_sent = 0U;
static uint16_t g_bls_debounce_count = 0U;
static uint16_t g_bls_release_count = 0U;
static uint16_t g_bls_hold_count = 0U;

void BLS_Button_Init(void)
{
    /*
     * BLS按下时接高电平，所以松开状态使用内部下拉。
     * 输入迟滞用于抑制按键边沿附近的抖动。
     */
    DL_GPIO_initDigitalInputFeatures(
        BLS_IOMUX,
        DL_GPIO_INVERSION_DISABLE,
        DL_GPIO_RESISTOR_PULL_DOWN,
        DL_GPIO_HYSTERESIS_ENABLE,
        DL_GPIO_WAKEUP_DISABLE
    );

    g_bls_raw_level = BLS_Button_GetRawLevel();
    g_bls_last_raw_level = g_bls_raw_level;
    g_bls_stable_level = g_bls_raw_level;

    g_bls_is_armed = 0U;
    g_bls_press_active = 0U;
    g_bls_long_event_sent = 0U;
    g_bls_debounce_count = 0U;
    g_bls_release_count = 0U;
    g_bls_hold_count = 0U;
}

uint8_t BLS_Button_GetRawLevel(void)
{
    if ((DL_GPIO_readPins(BLS_PORT, BLS_PIN) & BLS_PIN) != 0U)
    {
        return 1U;
    }

    return 0U;
}

UserKeyState_t key_scan(uint16_t freq)
{
    uint8_t raw_level;
    uint16_t debounce_ticks;
    uint16_t release_arm_ticks;
    uint16_t long_press_ticks;

    /*
     * Key()由5ms定时器以200Hz调用。
     * freq保留为参数，便于以后改变控制周期。
     */
    if (freq == 0U)
    {
        freq = 200U;
    }

    /* 约20ms消抖。 */
    debounce_ticks = (uint16_t)(freq / 50U);
    if (debounce_ticks == 0U)
    {
        debounce_ticks = 1U;
    }

    /* 上电后必须稳定松开约100ms，才允许识别按键。 */
    release_arm_ticks = (uint16_t)(freq / 10U);
    if (release_arm_ticks == 0U)
    {
        release_arm_ticks = 1U;
    }

    /* 长按约1秒。 */
    long_press_ticks = freq;

    raw_level = BLS_Button_GetRawLevel();
    g_bls_raw_level = raw_level;

    /*
     * 原始电平连续保持约20ms后，才更新稳定电平。
     */
    if (raw_level == g_bls_last_raw_level)
    {
        if (g_bls_debounce_count < debounce_ticks)
        {
            g_bls_debounce_count++;
        }
    }
    else
    {
        g_bls_last_raw_level = raw_level;
        g_bls_debounce_count = 1U;
    }

    if ((g_bls_debounce_count >= debounce_ticks) &&
        (g_bls_stable_level != raw_level))
    {
        g_bls_stable_level = raw_level;

        if (g_bls_stable_level != 0U)
        {
            /*
             * 检测到一次新的稳定按下。
             * 只有已完成松开自检后，才开始本次按键过程。
             */
            if (g_bls_is_armed != 0U)
            {
                g_bls_press_active = 1U;
                g_bls_long_event_sent = 0U;
                g_bls_hold_count = 0U;
            }
        }
        else
        {
            /*
             * 稳定松开。
             * 长按已经触发时，松开不能再产生短按事件。
             */
            if ((g_bls_is_armed != 0U) &&
                (g_bls_press_active != 0U))
            {
                g_bls_press_active = 0U;
                g_bls_hold_count = 0U;

                if (g_bls_long_event_sent == 0U)
                {
                    return USEKEY_single_click;
                }

                g_bls_long_event_sent = 0U;
            }
        }
    }

    if (g_bls_stable_level == 0U)
    {
        /*
         * 稳定松开期间完成上电解锁。
         * 这可防止上电瞬间或输入异常时自动触发模式切换。
         */
        if (g_bls_is_armed == 0U)
        {
            if (g_bls_release_count < release_arm_ticks)
            {
                g_bls_release_count++;
            }

            if (g_bls_release_count >= release_arm_ticks)
            {
                g_bls_is_armed = 1U;
            }
        }
    }
    else
    {
        g_bls_release_count = 0U;
    }

    if ((g_bls_is_armed != 0U) &&
        (g_bls_press_active != 0U) &&
        (g_bls_stable_level != 0U))
    {
        if (g_bls_hold_count < long_press_ticks)
        {
            g_bls_hold_count++;
        }

        /*
         * 一次按住过程只允许返回一次长按事件。
         * 必须松开并再次按下后，才允许产生下一次事件。
         */
        if ((g_bls_hold_count >= long_press_ticks) &&
            (g_bls_long_event_sent == 0U))
        {
            g_bls_long_event_sent = 1U;
            return USEKEY_long_click;
        }
    }

    return USEKEY_stateless;
}
