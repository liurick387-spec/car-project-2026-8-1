#ifndef _IR_MODULE_H
#define _IR_MODULE_H

#include "ti_msp_dl_config.h"
#include "board.h"

/* 赛道模式 */
#define TRACK_MODE_RECTANGLE        0U
#define TRACK_MODE_CAPSULE          1U

/* 胶囊赛道状态 */
#define CAPSULE_STAGE_WAIT_LEAVE    0U
#define CAPSULE_STAGE_RUNNING       1U
#define CAPSULE_STAGE_FINISHED      2U

/* 四路红外实时电平 */
extern volatile uint32_t ir_dh1_state;
extern volatile uint32_t ir_dh2_state;
extern volatile uint32_t ir_dh3_state;
extern volatile uint32_t ir_dh4_state;

/* OLED和任务逻辑使用的胶囊赛道诊断量 */
extern const uint32_t active_track_mode;
extern volatile uint32_t capsule_track_stage;
extern volatile uint32_t capsule_finish_detected;
extern volatile uint32_t capsule_run_samples;
extern volatile uint32_t capsule_lap_count;
extern volatile uint32_t capsule_marker_count;
extern volatile uint32_t capsule_marker_latched;
extern volatile uint32_t capsule_recovery_active;
extern volatile uint32_t capsule_recovery_samples;
extern volatile int32_t capsule_recovery_direction;
extern volatile float capsule_distance_mm;

/* 红外引脚读取宏 */
#define IR_DH1_Read() \
    (DL_GPIO_readPins(IR_DH1_PORT, IR_DH1_PIN_27_PIN) ? 1U : 0U)
#define IR_DH2_Read() \
    (DL_GPIO_readPins(IR_DH2_PORT, IR_DH2_PIN_12_PIN) ? 1U : 0U)
#define IR_DH3_Read() \
    (DL_GPIO_readPins(IR_DH3_PORT, IR_DH3_PIN_16_PIN) ? 1U : 0U)
#define IR_DH4_Read() \
    (DL_GPIO_readPins(IR_DH4_PORT, IR_DH4_PIN_17_PIN) ? 1U : 0U)

void IR_Module_Read(void);
void IRDM_line_inspection(void);
void IR_CapsuleReset(void);

extern float Turn90Angle;
extern float TurnMaxAngle;
extern float TurnMidAngle;
extern float TurnMinAngle;
extern float base_speed_mm;
extern float BaseSpeed;
extern float ForwardLimit;
extern float turn_diff;

#endif
