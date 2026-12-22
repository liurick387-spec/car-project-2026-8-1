#ifndef _KEY_H
#define _KEY_H

#include "ti_msp_dl_config.h"
#include "board.h"

/*
 * BLS按键事件：
 * - 短按松开：USEKEY_single_click
 * - 按住约1秒：USEKEY_long_click
 *
 * 本版本不使用双击。
 */
typedef enum
{
    USEKEY_stateless = 0,
    USEKEY_single_click,
    USEKEY_double_click,
    USEKEY_long_click
} UserKeyState_t;

/*
 * BLS原始电平，供OLED诊断显示：
 * 0 = 松开
 * 1 = 按下
 */
extern volatile uint8_t g_bls_raw_level;

void BLS_Button_Init(void);
uint8_t BLS_Button_GetRawLevel(void);
UserKeyState_t key_scan(uint16_t freq);

#endif
