#include "IR_Module.h"

/*==============================================================
 * 四路红外实时电平
 *==============================================================*/
volatile uint32_t ir_dh1_state;
volatile uint32_t ir_dh2_state;
volatile uint32_t ir_dh3_state;
volatile uint32_t ir_dh4_state;

/*==============================================================
 * 赛道模式
 *==============================================================*/
#define ACTIVE_TRACK_MODE TRACK_MODE_CAPSULE

const uint32_t active_track_mode = ACTIVE_TRACK_MODE;

/*==============================================================
 * 胶囊赛道节点状态机参数
 *
 * 控制周期为5ms。赛道一圈约7.71m：
 * A->B直线约1.50m，B->C半圆约2.36m，
 * C->D直线约1.50m，D->A半圆约2.36m。
 *
 * B、C、D使用“宽黑 + 里程分区”识别，避免一次漏记后
 * 后续节点身份全部错位。返回A允许三黑或四黑停车。
 *==============================================================*/
#define CAPSULE_CONTROL_PERIOD_S                  0.005f
#define CAPSULE_LEAVE_CONFIRM_SAMPLES             20U   /* 100ms */
#define CAPSULE_MARKER_ENTER_SAMPLES               3U   /* 15ms */
#define CAPSULE_MARKER_EXIT_SAMPLES               16U   /* 80ms */
#define CAPSULE_MARKER_BLACK_CHANNELS              3U
#define CAPSULE_MIN_MARKER_GAP_MM                500.0f
#define CAPSULE_MIN_FIRST_MARKER_DISTANCE_MM     800.0f

/* 相邻节点理论里程中点，用于B/C/D身份分区。 */
#define CAPSULE_B_C_BOUNDARY_MM                  2700.0f
#define CAPSULE_C_D_BOUNDARY_MM                  4600.0f
/*
 * 返回A停车采用“独立进度开窗 + 宽黑积分确认”。
 *
 * 终点窗口不再依赖D是否被正确识别。上一版若D漏记、D恢复未退出、
 * 或D后的里程/时间没有达到条件，A点即使出现四黑也会被直接忽略。
 *
 * 新逻辑只修改终点识别：
 * 1. 使用运行时间、编码器里程和按目标速度积分得到的参考里程开窗；
 * 2. 开窗位置位于理论A点前，且远晚于D点，不会把B/C/D认成终点；
 * 3. 四黑/三黑采用积分确认，允许少量红外抖动；
 * 4. 即使D节点状态锁存异常，已进入终点窗口后仍优先识别A点。
 */
#define CAPSULE_FINISH_ARM_MIN_RUN_SAMPLES        8800U  /* 44s */
#define CAPSULE_FINISH_ARM_REFERENCE_MM           7200.0f
#define CAPSULE_FINISH_ARM_ENCODER_MM             7200.0f
#define CAPSULE_FINISH_MODE1_TIME_SAMPLES          9800U  /* 49s */
#define CAPSULE_FINISH_MODE3_TIME_SAMPLES         11200U  /* 56s */
#define CAPSULE_FINISH_MODE1_SPEED_THRESHOLD_MM    140.0f

/* A点宽黑积分：四黑权重大于三黑，低于三黑时缓慢衰减。 */
#define CAPSULE_FINISH_SCORE_THRESHOLD             12U
#define CAPSULE_FINISH_SCORE_MAX                   24U
#define CAPSULE_FINISH_SCORE_FOUR_BLACK             4U
#define CAPSULE_FINISH_SCORE_THREE_BLACK            1U
#define CAPSULE_FINISH_SCORE_DECAY                  1U

/* 红外完全失效时的最终安全兜底，只会在理论A点之后触发。 */
#define CAPSULE_FINISH_ABSOLUTE_RUN_SAMPLES      16000U /* 80s */
#define CAPSULE_FINISH_ABSOLUTE_REFERENCE_MM      9000.0f

/* 节点恢复类型。 */
#define CAPSULE_RECOVERY_NONE                       0U
#define CAPSULE_RECOVERY_B                          1U
#define CAPSULE_RECOVERY_C                          2U
#define CAPSULE_RECOVERY_D                          3U

/*
 * B、D是进入顺时针半圆：B在宽黑前缘立即右转；D在宽黑连续
 * 15ms确认后才右转，避免D点切入过早。离开节点后仍保留圆弧
 * 曲率前馈，直到C或终点A。C是圆弧出口，单独逐步回正。
 */
#define CAPSULE_BD_ENTRY_TURN_RATIO               0.22f
#define CAPSULE_CURVE_FEEDFORWARD_RATIO            0.085f
#define CAPSULE_CURVE_LOST_TURN_RATIO              0.22f
#define CAPSULE_APPROACH_TURN_RATIO                0.040f
#define CAPSULE_C_CONTINUE_RATIO                   0.06f
#define CAPSULE_SEARCH_TURN_RATIO                  0.11f
#define CAPSULE_BD_ENTRY_FULL_SAMPLES              50U  /* 250ms */
#define CAPSULE_BD_MIN_RECOVERY_SAMPLES           100U  /* 500ms */
#define CAPSULE_BD_REACQUIRE_CONFIRM_SAMPLES       12U  /* 60ms */
#define CAPSULE_C_EXIT_DECAY_SAMPLES               16U  /* 80ms */
#define CAPSULE_C_STRAIGHT_HOLD_SAMPLES            20U  /* 100ms */
#define CAPSULE_RECOVERY_LINE_CONFIRM_SAMPLES       4U  /* 20ms */
#define CAPSULE_RECOVERY_TIMEOUT_SAMPLES           600U /* 3s */
#define CAPSULE_RECOVERY_STRAIGHT_DEADBAND_MM      2.0f
#define CAPSULE_CLOCKWISE_TURN_SIGN                 (-1)
#define CAPSULE_TURN_REFERENCE_SPEED_MM           150.0f

/* 节点识别的里程兜底。正常仍以三黑/四黑为主。 */
#define CAPSULE_B_FALLBACK_ARM_MM                1350.0f
#define CAPSULE_B_FALLBACK_FORCE_MM              1580.0f
#define CAPSULE_C_FALLBACK_FORCE_MM              3980.0f
#define CAPSULE_D_FALLBACK_ARM_MM                6000.0f
#define CAPSULE_FALLBACK_EVIDENCE_SAMPLES           8U  /* 40ms */
#define CAPSULE_D_FALLBACK_EVIDENCE_SAMPLES        20U  /* 100ms */

/* 循迹差速不超过基础速度的35%，避免任一车轮反转。 */
#define CAPSULE_TURN_RATIO_LIMIT                   0.35f

/* 返回A识别后先让速度闭环对0制动100ms，再关闭PWM。 */
#define CAPSULE_FINISH_BRAKE_SAMPLES                20U

volatile uint32_t capsule_track_stage = CAPSULE_STAGE_WAIT_LEAVE;
volatile uint32_t capsule_finish_detected = 0U;
volatile uint32_t capsule_run_samples = 0U;
volatile uint32_t capsule_lap_count = 0U;
volatile uint32_t capsule_marker_count = 0U;
volatile uint32_t capsule_marker_latched = 0U;
volatile uint32_t capsule_recovery_active = 0U;
volatile uint32_t capsule_recovery_samples = 0U;
volatile int32_t capsule_recovery_direction =
    CAPSULE_CLOCKWISE_TURN_SIGN;
volatile float capsule_distance_mm = 0.0f;

static uint32_t g_leave_confirm_count = 0U;
static uint32_t g_marker_enter_count = 0U;
static uint32_t g_marker_exit_count = 0U;
static float g_marker_gap_mm = 0.0f;
static float g_capsule_last_valid_turn = 0.0f;
static uint32_t g_recovery_edge_hold_count = 0U;
static uint32_t g_recovery_line_confirm_count = 0U;
static uint32_t g_recovery_node = CAPSULE_RECOVERY_NONE;
static uint32_t g_finish_brake_count = 0U;
static uint32_t g_fallback_evidence_count = 0U;
static uint32_t g_after_d_samples = 0U;
static uint32_t g_finish_evidence_score = 0U;
static float g_finish_reference_mm = 0.0f;

static void IR_UpdateCapsuleFallback(int sensor_state);
static void IR_ConfirmCapsuleFinish(void);

/*==============================================================
 * 转向与速度参数
 *==============================================================*/
float Turn90Angle = 70.0f;
float TurnMaxAngle = 45.0f;
float TurnMidAngle = 20.0f;
float TurnMinAngle = 15.0f;

float BaseSpeed = 150.0f;
float ForwardLimit = 70.0f;

float base_speed_mm = 0.0f;
float turn_diff = 0.0f;

/*==============================================================
 * 红外状态
 *
 * 黑线输出0，白色输出1。
 * 位顺序：DH1 DH2 DH3 DH4
 *==============================================================*/
typedef enum
{
    STATE_CROSS       = 0,   /* 0000：全黑/宽黑节点 */
    STATE_LEFT_90_A   = 1,   /* 0001 */
    STATE_MIXED_0010  = 2,   /* 0010 */
    STATE_LEFT_90_B   = 3,   /* 0011 */
    STATE_MIXED_0100  = 4,   /* 0100 */
    STATE_MIXED_0101  = 5,   /* 0101 */
    STATE_MIXED_0110  = 6,   /* 0110 */
    STATE_LEFT_BIG    = 7,   /* 0111 */
    STATE_RIGHT_90_A  = 8,   /* 1000 */
    STATE_STRAIGHT    = 9,   /* 1001 */
    STATE_MIXED_1010  = 10,  /* 1010 */
    STATE_LEFT_SMALL  = 11,  /* 1011 */
    STATE_RIGHT_90_B  = 12,  /* 1100 */
    STATE_RIGHT_SMALL = 13,  /* 1101 */
    STATE_RIGHT_BIG   = 14,  /* 1110 */
    STATE_LOST        = 15   /* 1111：全白/丢线 */
} SensorState_t;

static float IR_AbsFloat(float value)
{
    return (value >= 0.0f) ? value : -value;
}

static uint32_t IR_GetBlackCount(int sensor_state)
{
    uint32_t black_count = 0U;

    if ((sensor_state & 0x08) == 0)
    {
        black_count++;
    }
    if ((sensor_state & 0x04) == 0)
    {
        black_count++;
    }
    if ((sensor_state & 0x02) == 0)
    {
        black_count++;
    }
    if ((sensor_state & 0x01) == 0)
    {
        black_count++;
    }

    return black_count;
}

/*==============================================================
 * 读取四路红外
 *==============================================================*/
static int IR_ReadSensorState(void)
{
    ir_dh4_state =
        DL_GPIO_readPins(IR_DH4_PORT, IR_DH4_PIN_17_PIN) ? 1U : 0U;
    ir_dh3_state =
        DL_GPIO_readPins(IR_DH3_PORT, IR_DH3_PIN_16_PIN) ? 1U : 0U;
    ir_dh2_state =
        DL_GPIO_readPins(IR_DH2_PORT, IR_DH2_PIN_12_PIN) ? 1U : 0U;
    ir_dh1_state =
        DL_GPIO_readPins(IR_DH1_PORT, IR_DH1_PIN_27_PIN) ? 1U : 0U;

    return (int)(
        (ir_dh1_state << 3) |
        (ir_dh2_state << 2) |
        (ir_dh3_state << 1) |
        ir_dh4_state
    );
}

/*==============================================================
 * 新任务复位
 *==============================================================*/
void IR_CapsuleReset(void)
{
    capsule_track_stage = CAPSULE_STAGE_WAIT_LEAVE;
    capsule_finish_detected = 0U;
    capsule_run_samples = 0U;
    capsule_lap_count = 0U;
    capsule_marker_count = 0U;
    capsule_marker_latched = 0U;
    capsule_recovery_active = 0U;
    capsule_recovery_samples = 0U;
    capsule_recovery_direction = CAPSULE_CLOCKWISE_TURN_SIGN;
    capsule_distance_mm = 0.0f;

    g_leave_confirm_count = 0U;
    g_marker_enter_count = 0U;
    g_marker_exit_count = 0U;
    g_marker_gap_mm = 0.0f;
    g_capsule_last_valid_turn = 0.0f;
    g_recovery_edge_hold_count = 0U;
    g_recovery_line_confirm_count = 0U;
    g_recovery_node = CAPSULE_RECOVERY_NONE;
    g_finish_brake_count = 0U;
    g_fallback_evidence_count = 0U;
    g_after_d_samples = 0U;
    g_finish_evidence_score = 0U;
    g_finish_reference_mm = 0.0f;

    base_speed_mm = 0.0f;
    turn_diff = 0.0f;
    MotorA.Target_Encoder = 0.0f;
    MotorB.Target_Encoder = 0.0f;
}

/*==============================================================
 * 编码器里程累计
 *==============================================================*/
static void IR_UpdateCapsuleDistance(void)
{
    float left_speed;
    float right_speed;
    float center_speed;
    float distance_step_mm;

    left_speed = IR_AbsFloat(MotorA.Current_Encoder);
    right_speed = IR_AbsFloat(MotorB.Current_Encoder);

    /*
     * 排除编码器毛刺。比赛速度远低于1m/s。
     */
    if (left_speed > 1.0f)
    {
        left_speed = 1.0f;
    }
    if (right_speed > 1.0f)
    {
        right_speed = 1.0f;
    }

    center_speed = (left_speed + right_speed) * 0.5f;
    distance_step_mm =
        center_speed * CAPSULE_CONTROL_PERIOD_S * 1000.0f;

    capsule_distance_mm += distance_step_mm;
    g_marker_gap_mm += distance_step_mm;

    /*
     * 参考里程按当前目标基础速度积分，不依赖编码器是否少计。
     * 只用于终点A开窗，不参与B/C/D识别、转向或速度闭环。
     */
    if (BaseSpeed > 0.0f)
    {
        g_finish_reference_mm +=
            BaseSpeed * CAPSULE_CONTROL_PERIOD_S;
    }
}

/*==============================================================
 * 节点里程分区与终点窗口
 *==============================================================*/
static uint32_t IR_IsFinishWindow(void)
{
    /*
     * 终点窗口与D节点计数解耦。这样D漏识别、D锁存未清除或
     * 编码器累计偏小，都不会再导致A点永远没有识别资格。
     */
    if ((capsule_track_stage != CAPSULE_STAGE_RUNNING) ||
        (capsule_finish_detected != 0U))
    {
        return 0U;
    }

    /* 44s以前绝不允许停车，避免B/C/D和D点附近的宽黑误触发。 */
    if (capsule_run_samples < CAPSULE_FINISH_ARM_MIN_RUN_SAMPLES)
    {
        return 0U;
    }

    /*
     * 里程开窗放在理论终点前约0.5m：参考里程或编码器里程达到
     * 7200mm即可。若两种里程都异常，则模式1在49s、模式3在56s
     * 以时间兜底开窗。该逻辑不依赖D是否识别成功。
     */
    if ((g_finish_reference_mm >= CAPSULE_FINISH_ARM_REFERENCE_MM) ||
        (capsule_distance_mm >= CAPSULE_FINISH_ARM_ENCODER_MM))
    {
        return 1U;
    }

    if (BaseSpeed >= CAPSULE_FINISH_MODE1_SPEED_THRESHOLD_MM)
    {
        return (capsule_run_samples >=
                CAPSULE_FINISH_MODE1_TIME_SAMPLES) ? 1U : 0U;
    }

    return (capsule_run_samples >=
            CAPSULE_FINISH_MODE3_TIME_SAMPLES) ? 1U : 0U;
}

static void IR_ConfirmCapsuleFinish(void)
{
    capsule_recovery_active = 0U;
    capsule_recovery_samples = 0U;
    g_recovery_node = CAPSULE_RECOVERY_NONE;
    capsule_marker_count = 4U;
    capsule_marker_latched = 1U;
    capsule_finish_detected = 1U;
    capsule_lap_count = 1U;
    capsule_track_stage = CAPSULE_STAGE_FINISHED;
    g_finish_brake_count = 0U;
    g_finish_evidence_score = 0U;
    g_marker_enter_count = 0U;
}

static uint32_t IR_ClassifyCapsuleMarker(void)
{
    if (IR_IsFinishWindow() != 0U)
    {
        return 4U;
    }

    if (capsule_distance_mm < CAPSULE_MIN_FIRST_MARKER_DISTANCE_MM)
    {
        return 0U;
    }

    if (capsule_distance_mm < CAPSULE_B_C_BOUNDARY_MM)
    {
        return 1U; /* B */
    }

    if (capsule_distance_mm < CAPSULE_C_D_BOUNDARY_MM)
    {
        return 2U; /* C */
    }

    return 3U;     /* D */
}

static void IR_StartCapsuleRecovery(uint32_t marker_id)
{
    if ((marker_id < 1U) || (marker_id > 3U) ||
        (marker_id <= capsule_marker_count))
    {
        return;
    }

    capsule_marker_count = marker_id;
    capsule_marker_latched = 1U;
    g_marker_gap_mm = 0.0f;
    g_marker_enter_count = 0U;
    g_marker_exit_count = 0U;

    capsule_recovery_active = 1U;
    capsule_recovery_samples = 0U;
    capsule_recovery_direction = CAPSULE_CLOCKWISE_TURN_SIGN;
    g_recovery_edge_hold_count = 0U;
    g_recovery_line_confirm_count = 0U;
    g_fallback_evidence_count = 0U;

    if (marker_id == 1U)
    {
        g_recovery_node = CAPSULE_RECOVERY_B;
    }
    else if (marker_id == 2U)
    {
        g_recovery_node = CAPSULE_RECOVERY_C;
    }
    else
    {
        g_recovery_node = CAPSULE_RECOVERY_D;
        g_after_d_samples = 0U;
    }
}

/*==============================================================
 * 确认一次新的宽黑节点
 *==============================================================*/
static void IR_ConfirmCapsuleMarker(int sensor_state)
{
    uint32_t marker_id;

    (void)sensor_state;

    capsule_marker_latched = 1U;
    g_marker_enter_count = 0U;
    g_marker_exit_count = 0U;

    marker_id = IR_ClassifyCapsuleMarker();

    /* 返回A：必须已进入终点窗口，具体宽黑可靠性由积分器确认。 */
    if (marker_id == 4U)
    {
        IR_ConfirmCapsuleFinish();
        return;
    }

    /* 太靠近起点、同一节点抖动、或里程身份倒退时不重复计数。 */
    if ((marker_id == 0U) ||
        (g_marker_gap_mm < CAPSULE_MIN_MARKER_GAP_MM) ||
        (marker_id <= capsule_marker_count))
    {
        return;
    }

    /*
     * 直接采用里程分区身份，因此B漏记时，C仍会显示N=2；
     * C漏记时，D仍会显示N=3，不会发生后续全部错位。
     */
    IR_StartCapsuleRecovery(marker_id);
}

/*==============================================================
 * 胶囊赛道A/B/C/D节点状态机
 *==============================================================*/
static void IR_UpdateCapsuleMarker(int sensor_state)
{
    uint32_t black_count;
    uint32_t wide_black;
    uint32_t finish_window;

    black_count = IR_GetBlackCount(sensor_state);
    wide_black =
        (black_count >= CAPSULE_MARKER_BLACK_CHANNELS) ? 1U : 0U;

    switch (capsule_track_stage)
    {
        case CAPSULE_STAGE_WAIT_LEAVE:
            /*
             * 起点A不计入节点。连续100ms离开宽黑区域后，
             * 才开始正式记录B、C、D和终点A。
             */
            capsule_run_samples = 0U;
            capsule_finish_detected = 0U;
            capsule_lap_count = 0U;
            capsule_marker_count = 0U;
            capsule_marker_latched = 0U;
            capsule_recovery_active = 0U;
            capsule_recovery_samples = 0U;
            capsule_recovery_direction =
                CAPSULE_CLOCKWISE_TURN_SIGN;
            capsule_distance_mm = 0.0f;
            g_marker_gap_mm = 0.0f;
            g_marker_enter_count = 0U;
            g_marker_exit_count = 0U;
            g_recovery_edge_hold_count = 0U;
            g_recovery_line_confirm_count = 0U;
            g_recovery_node = CAPSULE_RECOVERY_NONE;
            g_finish_brake_count = 0U;
            g_fallback_evidence_count = 0U;
            g_after_d_samples = 0U;
            g_finish_evidence_score = 0U;
            g_finish_reference_mm = 0.0f;

            if (wide_black == 0U)
            {
                if (g_leave_confirm_count <
                    CAPSULE_LEAVE_CONFIRM_SAMPLES)
                {
                    g_leave_confirm_count++;
                }

                if (g_leave_confirm_count >=
                    CAPSULE_LEAVE_CONFIRM_SAMPLES)
                {
                    capsule_track_stage = CAPSULE_STAGE_RUNNING;
                    capsule_run_samples = 0U;
                    g_leave_confirm_count = 0U;
                }
            }
            else
            {
                g_leave_confirm_count = 0U;
            }
            break;

        case CAPSULE_STAGE_RUNNING:
            if (capsule_run_samples < 0xFFFFFFFFU)
            {
                capsule_run_samples++;
            }

            IR_UpdateCapsuleDistance();

            if (capsule_marker_count >= 3U)
            {
                if (g_after_d_samples < 0xFFFFFFFFU)
                {
                    g_after_d_samples++;
                }
            }
            else
            {
                g_after_d_samples = 0U;
            }

            IR_UpdateCapsuleFallback(sensor_state);

            /*
             * 终点判定必须优先于普通节点锁存处理。上一版先检查
             * capsule_marker_latched，若D点锁存没有正常释放，A点的
             * 四黑会在这里直接被跳过，造成越过A仍不停车。
             */
            finish_window = IR_IsFinishWindow();

            /*
             * 终点A采用积分确认：
             * - 四黑每个5ms样本加4分；
             * - 三黑每个样本加2分；
             * - 其他状态每个样本减1分。
             * 达到12分确认停车：四黑约15ms、三黑约60ms。
             */
            if (finish_window != 0U)
            {
                if (black_count >= 4U)
                {
                    if (g_finish_evidence_score <=
                        (CAPSULE_FINISH_SCORE_MAX -
                         CAPSULE_FINISH_SCORE_FOUR_BLACK))
                    {
                        g_finish_evidence_score +=
                            CAPSULE_FINISH_SCORE_FOUR_BLACK;
                    }
                    else
                    {
                        g_finish_evidence_score =
                            CAPSULE_FINISH_SCORE_MAX;
                    }
                }
                else if (black_count == 3U)
                {
                    if (g_finish_evidence_score <=
                        (CAPSULE_FINISH_SCORE_MAX -
                         CAPSULE_FINISH_SCORE_THREE_BLACK))
                    {
                        g_finish_evidence_score +=
                            CAPSULE_FINISH_SCORE_THREE_BLACK;
                    }
                    else
                    {
                        g_finish_evidence_score =
                            CAPSULE_FINISH_SCORE_MAX;
                    }
                }
                else if (g_finish_evidence_score >=
                         CAPSULE_FINISH_SCORE_DECAY)
                {
                    g_finish_evidence_score -=
                        CAPSULE_FINISH_SCORE_DECAY;
                }
                else
                {
                    g_finish_evidence_score = 0U;
                }

                if (g_finish_evidence_score >=
                    CAPSULE_FINISH_SCORE_THRESHOLD)
                {
                    IR_ConfirmCapsuleFinish();
                    break;
                }

                /*
                 * 红外完全失效时的最终保险，只在80s且参考里程
                 * 超过9000mm后触发，位置一定晚于正常A点。
                 */
                if ((capsule_run_samples >=
                     CAPSULE_FINISH_ABSOLUTE_RUN_SAMPLES) &&
                    (g_finish_reference_mm >=
                     CAPSULE_FINISH_ABSOLUTE_REFERENCE_MM))
                {
                    IR_ConfirmCapsuleFinish();
                    break;
                }

                /* 开窗后不再把宽黑交给B/C/D节点分类。 */
                g_marker_enter_count = 0U;
                break;
            }

            g_finish_evidence_score = 0U;

            if (capsule_marker_latched != 0U)
            {
                /*
                 * 已计数的节点必须连续80ms恢复非宽黑线型，
                 * 才允许识别下一个节点。
                 */
                if (wide_black == 0U)
                {
                    if (g_marker_exit_count <
                        CAPSULE_MARKER_EXIT_SAMPLES)
                    {
                        g_marker_exit_count++;
                    }

                    if (g_marker_exit_count >=
                        CAPSULE_MARKER_EXIT_SAMPLES)
                    {
                        capsule_marker_latched = 0U;
                        g_marker_exit_count = 0U;
                    }
                }
                else
                {
                    g_marker_exit_count = 0U;
                }
                break;
            }

            if (wide_black != 0U)
            {
                if (g_marker_enter_count <
                    CAPSULE_MARKER_ENTER_SAMPLES)
                {
                    g_marker_enter_count++;
                }

                if (g_marker_enter_count >=
                    CAPSULE_MARKER_ENTER_SAMPLES)
                {
                    IR_ConfirmCapsuleMarker(sensor_state);
                }
            }
            else
            {
                g_marker_enter_count = 0U;
            }
            break;

        case CAPSULE_STAGE_FINISHED:
            capsule_finish_detected = 1U;
            capsule_lap_count = 1U;
            capsule_marker_count = 4U;
            break;

        default:
            IR_CapsuleReset();
            break;
    }
}

/*==============================================================
 * 矩形赛道直角处理（保留原功能，当前编译未选择）
 *==============================================================*/
static int IR_RectangleCornerHandler(int sensor_state)
{
    static int turn_cnt = 0;
    static int saved_state = STATE_STRAIGHT;

    if ((sensor_state == STATE_LEFT_90_A ||
         sensor_state == STATE_LEFT_90_B ||
         sensor_state == STATE_RIGHT_90_A ||
         sensor_state == STATE_RIGHT_90_B) &&
        (turn_cnt == 0))
    {
        saved_state = sensor_state;
        turn_cnt = 1;
    }

    if (turn_cnt > 0)
    {
        if (turn_cnt < 175)
        {
            sensor_state = STATE_STRAIGHT;
        }
        else if ((turn_cnt < 4000) &&
                 (sensor_state != STATE_LEFT_BIG) &&
                 (sensor_state != STATE_RIGHT_BIG))
        {
            sensor_state = saved_state;
        }
        else
        {
            turn_cnt = 0;
            saved_state = STATE_STRAIGHT;
        }

        if (turn_cnt > 0)
        {
            turn_cnt++;
        }
    }

    return sensor_state;
}

/*==============================================================
 * 矩形赛道转向（保留原功能，当前编译未选择）
 *==============================================================*/
static void IR_CalculateRectangleTurn(
    int sensor_state,
    int last_state
)
{
    switch (sensor_state)
    {
        case STATE_CROSS:
            turn_diff = 0.0f;
            break;

        case STATE_LEFT_90_A:
        case STATE_LEFT_90_B:
            turn_diff = Turn90Angle;
            break;

        case STATE_RIGHT_90_A:
        case STATE_RIGHT_90_B:
            turn_diff = -Turn90Angle;
            break;

        case STATE_LEFT_BIG:
            turn_diff = TurnMaxAngle;
            break;

        case STATE_RIGHT_BIG:
            turn_diff = -TurnMaxAngle;
            break;

        case STATE_LEFT_SMALL:
            turn_diff = TurnMinAngle;
            break;

        case STATE_RIGHT_SMALL:
            turn_diff = -TurnMinAngle;
            break;

        case STATE_STRAIGHT:
            turn_diff = 0.0f;
            break;

        case STATE_LOST:
            if (last_state == STATE_LEFT_SMALL)
            {
                turn_diff = TurnMidAngle;
            }
            else if (last_state == STATE_RIGHT_SMALL)
            {
                turn_diff = -TurnMidAngle;
            }
            else if (last_state == STATE_LEFT_BIG ||
                     last_state == STATE_LEFT_90_A ||
                     last_state == STATE_LEFT_90_B)
            {
                turn_diff = TurnMaxAngle;
            }
            else if (last_state == STATE_RIGHT_BIG ||
                     last_state == STATE_RIGHT_90_A ||
                     last_state == STATE_RIGHT_90_B)
            {
                turn_diff = -TurnMaxAngle;
            }
            else
            {
                turn_diff = 0.0f;
            }
            break;

        default:
            turn_diff = 0.0f;
            break;
    }
}

/*==============================================================
 * 胶囊赛道窄线的加权转向值
 *
 * DH1：+3，DH2：+1，DH3：-1，DH4：-3。
 * 正数为左转，负数为右转。
 *==============================================================*/
static float IR_GetCapsuleLineTurn(int sensor_state)
{
    float effective_turn_max;
    float position_sum = 0.0f;
    float line_position;
    uint32_t black_count;

    black_count = IR_GetBlackCount(sensor_state);

    if ((black_count == 0U) ||
        (black_count >= CAPSULE_MARKER_BLACK_CHANNELS))
    {
        return 0.0f;
    }

    if ((sensor_state & 0x08) == 0)
    {
        position_sum += 3.0f;
    }
    if ((sensor_state & 0x04) == 0)
    {
        position_sum += 1.0f;
    }
    if ((sensor_state & 0x02) == 0)
    {
        position_sum -= 1.0f;
    }
    if ((sensor_state & 0x01) == 0)
    {
        position_sum -= 3.0f;
    }

    line_position = position_sum / (float)black_count;

    /*
     * 低速时按速度同比缩放转向差速。
     * 模式1和模式3减速到120mm/s后，按150mm/s标定值同比
     * 缩小转向差速，避免低速时左右轮差过大；模式3以
     * 140mm/s通过B点前同样使用这套速度比例规则。
     */
    effective_turn_max = TurnMaxAngle;
    if ((BaseSpeed > 0.0f) &&
        (BaseSpeed < CAPSULE_TURN_REFERENCE_SPEED_MM))
    {
        effective_turn_max *=
            BaseSpeed / CAPSULE_TURN_REFERENCE_SPEED_MM;
    }

    return (line_position / 3.0f) * effective_turn_max;
}

/*
 * 只记忆最后一次明确的非零转向。
 * 直线状态不能把方向记忆覆盖为0；胶囊赛道全程顺时针，
 * 即使经过长直线，下一个圆弧的安全搜索方向仍然是右转。
 */
static void IR_RememberCapsuleTurn(float value)
{
    if (IR_AbsFloat(value) >
        CAPSULE_RECOVERY_STRAIGHT_DEADBAND_MM)
    {
        g_capsule_last_valid_turn = value;
    }
}

static float IR_GetCapsuleSearchTurn(void)
{
    float search_turn;

    search_turn = BaseSpeed * CAPSULE_SEARCH_TURN_RATIO;
    if (search_turn > TurnMidAngle)
    {
        search_turn = TurnMidAngle;
    }

    return
        (float)capsule_recovery_direction * search_turn;
}

static float IR_GetClockwisePresetTurn(float ratio)
{
    float value;

    value = BaseSpeed * ratio;
    if (value > TurnMaxAngle)
    {
        value = TurnMaxAngle;
    }

    return (float)CAPSULE_CLOCKWISE_TURN_SIGN * value;
}

static uint32_t IR_IsClockwiseCurveSegment(void)
{
    return ((capsule_marker_count == 1U) ||
            (capsule_marker_count == 3U)) ? 1U : 0U;
}

static float IR_GetClockwiseCurveTurn(void)
{
    return IR_GetClockwisePresetTurn(
        CAPSULE_CURVE_FEEDFORWARD_RATIO
    );
}

static float IR_GetClockwiseLostTurn(void)
{
    return IR_GetClockwisePresetTurn(
        CAPSULE_CURVE_LOST_TURN_RATIO
    );
}

static uint32_t IR_HasRightEntryEvidence(int sensor_state)
{
    float candidate_turn;
    uint32_t black_count;

    black_count = IR_GetBlackCount(sensor_state);

    if ((black_count == 0U) ||
        (black_count >= CAPSULE_MARKER_BLACK_CHANNELS))
    {
        return 1U;
    }

    candidate_turn = IR_GetCapsuleLineTurn(sensor_state);
    return (candidate_turn <
            -CAPSULE_RECOVERY_STRAIGHT_DEADBAND_MM) ? 1U : 0U;
}

/*
 * 三黑/四黑仍是主识别依据。里程兜底只在节点明显漏检时启用：
 * B、D需要连续40ms出现右弯或丢线证据；若仍未触发，到硬里程
 * 上限后强制进入对应阶段。C只使用硬里程兜底，避免圆弧状态
 * 因漏检C而一直保持右转。
 */
static void IR_UpdateCapsuleFallback(int sensor_state)
{
    uint32_t evidence;

    if ((capsule_track_stage != CAPSULE_STAGE_RUNNING) ||
        (capsule_finish_detected != 0U) ||
        (capsule_recovery_active != 0U) ||
        (capsule_marker_latched != 0U))
    {
        g_fallback_evidence_count = 0U;
        return;
    }

    if (capsule_marker_count == 0U)
    {
        if (capsule_distance_mm >= CAPSULE_B_FALLBACK_FORCE_MM)
        {
            IR_StartCapsuleRecovery(1U);
            return;
        }

        if (capsule_distance_mm >= CAPSULE_B_FALLBACK_ARM_MM)
        {
            evidence = IR_HasRightEntryEvidence(sensor_state);
            if (evidence != 0U)
            {
                if (g_fallback_evidence_count <
                    CAPSULE_FALLBACK_EVIDENCE_SAMPLES)
                {
                    g_fallback_evidence_count++;
                }
                if (g_fallback_evidence_count >=
                    CAPSULE_FALLBACK_EVIDENCE_SAMPLES)
                {
                    IR_StartCapsuleRecovery(1U);
                }
            }
            else
            {
                g_fallback_evidence_count = 0U;
            }
        }
        return;
    }

    if (capsule_marker_count == 1U)
    {
        g_fallback_evidence_count = 0U;
        if (capsule_distance_mm >= CAPSULE_C_FALLBACK_FORCE_MM)
        {
            IR_StartCapsuleRecovery(2U);
        }
        return;
    }

    if (capsule_marker_count == 2U)
    {
        /*
         * D点禁止按里程提前强制转弯。
         * 正常情况下只由D点三黑/四黑触发；只有里程已经明显越过
         * D点且连续100ms出现右弯/丢线证据时，才允许兜底进入D弯。
         */
        if (capsule_distance_mm >= CAPSULE_D_FALLBACK_ARM_MM)
        {
            evidence = IR_HasRightEntryEvidence(sensor_state);
            if (evidence != 0U)
            {
                if (g_fallback_evidence_count <
                    CAPSULE_D_FALLBACK_EVIDENCE_SAMPLES)
                {
                    g_fallback_evidence_count++;
                }
                if (g_fallback_evidence_count >=
                    CAPSULE_D_FALLBACK_EVIDENCE_SAMPLES)
                {
                    IR_StartCapsuleRecovery(3U);
                }
            }
            else
            {
                g_fallback_evidence_count = 0U;
            }
        }
        return;
    }

    g_fallback_evidence_count = 0U;
}

static void IR_EndCapsuleRecovery(float accepted_turn)
{
    capsule_recovery_active = 0U;
    capsule_recovery_samples = 0U;
    g_recovery_edge_hold_count = 0U;
    g_recovery_line_confirm_count = 0U;
    g_recovery_node = CAPSULE_RECOVERY_NONE;
    IR_RememberCapsuleTurn(accepted_turn);
}

/*
 * B/D节点恢复：宽黑区内就预置右转；离开后再保持60ms，随后
 * 只要连续20ms读到1~2路黑线，就完全交回普通加权循迹。
 */
static void IR_CalculateBDRecoveryTurn(int sensor_state)
{
    float candidate_turn;
    float curve_turn;
    uint32_t black_count;

    black_count = IR_GetBlackCount(sensor_state);
    curve_turn = IR_GetClockwiseCurveTurn();

    /* 宽黑区和最初250ms始终保持强右转，不能被1001提前解除。 */
    if ((black_count >= CAPSULE_MARKER_BLACK_CHANNELS) ||
        (capsule_recovery_samples <
         CAPSULE_BD_ENTRY_FULL_SAMPLES))
    {
        g_recovery_line_confirm_count = 0U;
        turn_diff =
            IR_GetClockwisePresetTurn(
                CAPSULE_BD_ENTRY_TURN_RATIO
            );
        return;
    }

    /* 全白说明仍未捕获弧线，持续按顺时针强搜索。 */
    if (black_count == 0U)
    {
        g_recovery_line_confirm_count = 0U;
        turn_diff = IR_GetClockwiseLostTurn();
        return;
    }

    /*
     * 看到1~2路黑线后使用“传感器纠偏 + 圆弧前馈”。
     * 即使读到居中1001，仍保留右转量，不会再次直线冲出。
     */
    candidate_turn =
        IR_GetCapsuleLineTurn(sensor_state) + curve_turn;
    turn_diff = candidate_turn;

    /* 至少持续500ms后，才允许普通圆弧循迹接管。 */
    if (capsule_recovery_samples <
        CAPSULE_BD_MIN_RECOVERY_SAMPLES)
    {
        g_recovery_line_confirm_count = 0U;
        return;
    }

    if (g_recovery_line_confirm_count <
        CAPSULE_BD_REACQUIRE_CONFIRM_SAMPLES)
    {
        g_recovery_line_confirm_count++;
    }

    if (g_recovery_line_confirm_count >=
        CAPSULE_BD_REACQUIRE_CONFIRM_SAMPLES)
    {
        IR_EndCapsuleRecovery(candidate_turn);
    }
}

/*
 * C节点恢复：C是圆弧出口，不是新的右弯入口。
 * 宽黑区内只保留小幅右转；离开后80ms内线性回正，随后短暂
 * 直行。窄线一旦连续20ms出现，立即交回普通加权循迹。
 */
static void IR_CalculateCRecoveryTurn(int sensor_state)
{
    float candidate_turn;
    float remain_ratio;
    uint32_t black_count;

    black_count = IR_GetBlackCount(sensor_state);

    if (black_count >= CAPSULE_MARKER_BLACK_CHANNELS)
    {
        g_recovery_edge_hold_count = 0U;
        g_recovery_line_confirm_count = 0U;
        turn_diff =
            IR_GetClockwisePresetTurn(CAPSULE_C_CONTINUE_RATIO);
        return;
    }

    if ((black_count == 1U) || (black_count == 2U))
    {
        candidate_turn = IR_GetCapsuleLineTurn(sensor_state);
        turn_diff = candidate_turn;

        if (g_recovery_line_confirm_count <
            CAPSULE_RECOVERY_LINE_CONFIRM_SAMPLES)
        {
            g_recovery_line_confirm_count++;
        }

        if (g_recovery_line_confirm_count >=
            CAPSULE_RECOVERY_LINE_CONFIRM_SAMPLES)
        {
            IR_EndCapsuleRecovery(candidate_turn);
        }
        return;
    }

    g_recovery_line_confirm_count = 0U;

    if (g_recovery_edge_hold_count < CAPSULE_C_EXIT_DECAY_SAMPLES)
    {
        remain_ratio =
            (float)(CAPSULE_C_EXIT_DECAY_SAMPLES -
                    g_recovery_edge_hold_count) /
            (float)CAPSULE_C_EXIT_DECAY_SAMPLES;
        g_recovery_edge_hold_count++;
        turn_diff =
            IR_GetClockwisePresetTurn(
                CAPSULE_C_CONTINUE_RATIO * remain_ratio
            );
        return;
    }

    if (g_recovery_edge_hold_count <
        (CAPSULE_C_EXIT_DECAY_SAMPLES +
         CAPSULE_C_STRAIGHT_HOLD_SAMPLES))
    {
        g_recovery_edge_hold_count++;
        turn_diff = 0.0f;
        return;
    }

    /* 长时间全白才以很小的顺时针量寻找，不再强制大右转。 */
    turn_diff = IR_GetCapsuleSearchTurn() * 0.60f;
}

static void IR_CalculateCapsuleRecoveryTurn(int sensor_state)
{
    if (capsule_recovery_samples < 0xFFFFFFFFU)
    {
        capsule_recovery_samples++;
    }

    if (g_recovery_node == CAPSULE_RECOVERY_C)
    {
        IR_CalculateCRecoveryTurn(sensor_state);
    }
    else
    {
        IR_CalculateBDRecoveryTurn(sensor_state);
    }

    /* 3秒仍未恢复时退出专用阶段；圆弧前馈仍会继续生效。 */
    if (capsule_recovery_samples >= CAPSULE_RECOVERY_TIMEOUT_SAMPLES)
    {
        IR_EndCapsuleRecovery(turn_diff);
    }
}

/*==============================================================
 * 胶囊赛道普通循迹
 *==============================================================*/
static void IR_CalculateCapsuleTurn(int sensor_state)
{
    float candidate_turn;
    float lost_turn;
    uint32_t black_count;

    black_count = IR_GetBlackCount(sensor_state);

    /*
     * B宽黑刚出现就预置右转；D宽黑先保持直行，连续15ms确认后
     * 才开始专用右转；C宽黑只保持很小右转。
     */
    if (black_count >= CAPSULE_MARKER_BLACK_CHANNELS)
    {
        if (capsule_marker_count == 0U)
        {
            /* B点保持已经通过实车验证的提前入弯。 */
            turn_diff =
                IR_GetClockwisePresetTurn(
                    CAPSULE_BD_ENTRY_TURN_RATIO
                );
        }
        else if (capsule_marker_count == 1U)
        {
            turn_diff =
                IR_GetClockwisePresetTurn(
                    CAPSULE_C_CONTINUE_RATIO
                );
        }
        else if (capsule_marker_count == 2U)
        {
            /*
             * D点前沿刚覆盖到三黑/四黑时先保持直行，避免在圆点
             * 前缘过早切入。连续15ms确认D后，专用D恢复状态才
             * 开始强右转，并继续保持D->A圆弧前馈。
             */
            turn_diff = 0.0f;
        }
        else if (capsule_marker_count == 3U)
        {
            turn_diff = IR_GetClockwiseCurveTurn();
        }
        else
        {
            turn_diff = 0.0f;
        }
        return;
    }

    if (black_count == 0U)
    {
        /* B->C和D->A圆弧丢线时，禁止直行，持续向右寻找。 */
        if (IR_IsClockwiseCurveSegment() != 0U)
        {
            turn_diff = IR_GetClockwiseLostTurn();
            return;
        }

        lost_turn = BaseSpeed * CAPSULE_SEARCH_TURN_RATIO;
        if (lost_turn > TurnMidAngle)
        {
            lost_turn = TurnMidAngle;
        }

        if (g_capsule_last_valid_turn > 0.0f)
        {
            turn_diff = lost_turn;
        }
        else
        {
            turn_diff =
                (float)CAPSULE_CLOCKWISE_TURN_SIGN *
                lost_turn;
        }
        return;
    }

    candidate_turn = IR_GetCapsuleLineTurn(sensor_state);

    /*
     * 整个B->C和D->A圆弧持续叠加曲率前馈。
     * 1001居中时也会继续右转；传感器偏差用于修正前馈，而非
     * 完全替代前馈。这是防止D点“转一点又直走”的关键。
     */
    if (IR_IsClockwiseCurveSegment() != 0U)
    {
        candidate_turn += IR_GetClockwiseCurveTurn();
    }
    else if ((capsule_marker_count == 0U) &&
             (capsule_distance_mm >=
              CAPSULE_B_FALLBACK_ARM_MM))
    {
        /* B前保留已经通过实车验证的小幅右转预瞄。 */
        candidate_turn +=
            IR_GetClockwisePresetTurn(
                CAPSULE_APPROACH_TURN_RATIO
            );
    }

    turn_diff = candidate_turn;
    IR_RememberCapsuleTurn(turn_diff);
}

static void IR_LimitCapsuleTurn(void)
{
    float turn_limit;

    turn_limit = BaseSpeed * CAPSULE_TURN_RATIO_LIMIT;

    if (turn_diff > turn_limit)
    {
        turn_diff = turn_limit;
    }
    else if (turn_diff < -turn_limit)
    {
        turn_diff = -turn_limit;
    }
}

/*==============================================================
 * 四路红外巡线主函数
 *==============================================================*/
void IRDM_line_inspection(void)
{
    static int last_rectangle_state = STATE_STRAIGHT;
    int sensor_state;
    float requested_speed_mm;
    float turn_abs;
    float left_motor_speed;
    float right_motor_speed;

    sensor_state = IR_ReadSensorState();

    if (ACTIVE_TRACK_MODE == TRACK_MODE_RECTANGLE)
    {
        sensor_state = IR_RectangleCornerHandler(sensor_state);
        IR_CalculateRectangleTurn(sensor_state, last_rectangle_state);

        if (sensor_state != STATE_LOST)
        {
            last_rectangle_state = sensor_state;
        }
    }
    else
    {
        IR_UpdateCapsuleMarker(sensor_state);

        /*
         * 第4个有效节点（返回A）确认后，在本次5ms控制周期内停车。
         */
        if (capsule_finish_detected != 0U)
        {
            /*
             * 先保持Flag_Stop=0并给目标速度0，让速度PI进行100ms
             * 闭环制动；随后才关闭PWM，减小冲过A点的惯性距离。
             */
            base_speed_mm = 0.0f;
            turn_diff = 0.0f;
            MotorA.Target_Encoder = 0.0f;
            MotorB.Target_Encoder = 0.0f;

            if (g_finish_brake_count < CAPSULE_FINISH_BRAKE_SAMPLES)
            {
                g_finish_brake_count++;
            }
            else
            {
                Flag_Stop = 1U;
            }
            return;
        }

        if (capsule_recovery_active != 0U)
        {
            IR_CalculateCapsuleRecoveryTurn(sensor_state);
        }
        else
        {
            IR_CalculateCapsuleTurn(sensor_state);
        }
        IR_LimitCapsuleTurn();
    }

    turn_abs = IR_AbsFloat(turn_diff);
    requested_speed_mm = BaseSpeed;

    /*
     * 胶囊赛道采用恒定平均速度差速：
     * 模式1左右轮平均始终为120；模式3在B点前平均140，
     * B点后由本地状态机平滑降到120。转弯只改变左右轮速度差，
     * 不再额外降低平均速度。
     */
    if (ACTIVE_TRACK_MODE == TRACK_MODE_CAPSULE)
    {
        base_speed_mm = requested_speed_mm;
    }
    else if ((ForwardLimit > 0.0f) && (turn_abs < ForwardLimit))
    {
        base_speed_mm =
            requested_speed_mm -
            requested_speed_mm * (turn_abs / ForwardLimit);
    }
    else
    {
        base_speed_mm = 0.0f;
    }

    left_motor_speed =
        0.001f * (base_speed_mm - turn_diff);
    right_motor_speed =
        0.001f * (base_speed_mm + turn_diff);

    /*
     * 胶囊赛道正常循迹不允许任一侧目标速度反向，
     * 防止低速阶段因差速过大原地打转。
     */
    if (ACTIVE_TRACK_MODE == TRACK_MODE_CAPSULE)
    {
        if (left_motor_speed < 0.0f)
        {
            left_motor_speed = 0.0f;
        }
        if (right_motor_speed < 0.0f)
        {
            right_motor_speed = 0.0f;
        }
    }

    MotorA.Target_Encoder = left_motor_speed;
    MotorB.Target_Encoder = right_motor_speed;
}
