/***********************************************
WHEELTEC OLED与上位机显示

独立循迹版诊断：
1. OLED顶部显示当前赛道模式：CAP或REC。
2. 显示胶囊任务阶段：WAIT、TRK、RCV或DONE。
3. N显示已通过的黑色节点数：0、1、2、3、4。
4. S显示当前基础速度：模式1为120，模式3为140、斜坡值或120。
5. 右下角显示STOP、RUN、HIGH、RAMP、SLOW、RCV或DONE。
***********************************************/
#include "show.h"

/* 板载BLS原始电平，完整声明同时保存在Hardware/key.h。 */
extern volatile uint8_t g_bls_raw_level;

/*
 * OLED_ShowString()接收const uint8_t *。
 * 使用统一宏转换字符串类型，消除字符串指针类型警告。
 */
#define OLED_TEXT(x, y, text) \
    OLED_ShowString((x), (y), (const uint8_t *)(text))

static void OLED_ShowTrackMode(void)
{
    if (active_track_mode == TRACK_MODE_CAPSULE)
    {
        OLED_TEXT(48, 0, "CAP");
    }
    else
    {
        OLED_TEXT(48, 0, "REC");
    }
}

static void OLED_ShowCapsuleState(void)
{
    OLED_TEXT(0, 20, "A:");

    if (active_track_mode != TRACK_MODE_CAPSULE)
    {
        OLED_TEXT(16, 20, "N/A ");
    }
    else if (capsule_track_stage == CAPSULE_STAGE_WAIT_LEAVE)
    {
        OLED_TEXT(16, 20, "WAIT");
    }
    else if (capsule_track_stage == CAPSULE_STAGE_RUNNING)
    {
        if (capsule_recovery_active != 0U)
        {
            /* RCV表示正在穿越黑点边缘或重新捕获窄线。 */
            OLED_TEXT(16, 20, "RCV ");
        }
        else
        {
            /* 与右下角通信状态RUN区分：TRK表示普通循迹。 */
            OLED_TEXT(16, 20, "TRK ");
        }
    }
    else if (capsule_track_stage == CAPSULE_STAGE_FINISHED)
    {
        OLED_TEXT(16, 20, "DONE");
    }
    else
    {
        OLED_TEXT(16, 20, "ERR ");
    }

    OLED_TEXT(56, 20, "N:");
    OLED_ShowNumber(72, 20, capsule_marker_count, 1, 12);
    OLED_TEXT(88, 20, "S:");
    OLED_ShowNumber(
        104,
        20,
        (uint32_t)BaseSpeed,
        3,
        12
    );
}

/**************************************************************************
Function: OLED display
Input   : none
Output  : none
**************************************************************************/
void oled_show(void)
{
    memset(OLED_GRAM, 0, 128 * 8 * sizeof(u8));

    if (Car_Mode == 0)
    {
        OLED_TEXT(0, 0, "Mec ");
    }
    else if (Car_Mode == 1)
    {
        OLED_TEXT(0, 0, "Omni");
    }
    else if (Car_Mode == 2)
    {
        OLED_TEXT(0, 0, "AKM ");
    }
    else if (Car_Mode == 3)
    {
        OLED_TEXT(0, 0, "Diff");
    }
    else if (Car_Mode == 4)
    {
        OLED_TEXT(0, 0, "4WD ");
    }
    else if (Car_Mode == 5)
    {
        OLED_TEXT(0, 0, "Tank");
    }

    OLED_ShowTrackMode();

    /*
     * BLS原始输入诊断：
     * K0 = 松开；K1 = 正在按下。
     * 它直接反映PA18电平，不依赖短按/长按识别结果。
     */
    OLED_TEXT(72, 0, "K");
    OLED_ShowNumber(80, 0, g_bls_raw_level, 1, 12);

    if (Run_Mode == RUN_MODE_FIXED_CAPSULE)
    {
        OLED_TEXT(96, 0, "NO.1");
    }
    else if (Run_Mode == RUN_MODE_APP)
    {
        OLED_TEXT(96, 0, "APP ");
    }
    else
    {
        OLED_TEXT(96, 0, "NO.3");
    }

    OLED_ShowNumber(0, 10, ir_dh1_state, 1, 12);
    OLED_ShowNumber(20, 10, ir_dh2_state, 1, 12);
    OLED_ShowNumber(40, 10, ir_dh3_state, 1, 12);
    OLED_ShowNumber(60, 10, ir_dh4_state, 1, 12);

    if ((Run_Mode == RUN_MODE_FIXED_CAPSULE) ||
        (Run_Mode == RUN_MODE_VARIABLE_CAPSULE))
    {
        OLED_ShowCapsuleState();
    }
    else
    {
        OLED_TEXT(0, 20, "VZ");

        if (Move_Z < 0)
        {
            OLED_TEXT(48, 20, "-");
        }
        else
        {
            OLED_TEXT(48, 20, "+");
        }

        OLED_ShowNumber(56, 20, myabs((int)(Move_Z * 1000)), 4, 12);
    }

    OLED_TEXT(0, 30, "L");

    if ((MotorA.Target_Encoder * 1000) < 0)
    {
        OLED_TEXT(16, 30, "-");
    }
    else
    {
        OLED_TEXT(16, 30, "+");
    }

    OLED_ShowNumber(
        26,
        30,
        myabs((int)(MotorA.Target_Encoder * 1000)),
        4,
        12
    );

    if (MotorA.Current_Encoder < 0)
    {
        OLED_TEXT(60, 30, "-");
    }
    else
    {
        OLED_TEXT(60, 30, "+");
    }

    OLED_ShowNumber(
        68,
        30,
        myabs((int)(MotorA.Current_Encoder * 1000)),
        4,
        12
    );
    OLED_TEXT(96, 30, "mm/s");

    OLED_TEXT(0, 40, "R");

    if ((MotorB.Target_Encoder * 1000) < 0)
    {
        OLED_TEXT(16, 40, "-");
    }
    else
    {
        OLED_TEXT(16, 40, "+");
    }

    OLED_ShowNumber(
        26,
        40,
        myabs((int)(MotorB.Target_Encoder * 1000)),
        4,
        12
    );

    if (MotorB.Current_Encoder < 0)
    {
        OLED_TEXT(60, 40, "-");
    }
    else
    {
        OLED_TEXT(60, 40, "+");
    }

    OLED_ShowNumber(
        68,
        40,
        myabs((int)(MotorB.Current_Encoder * 1000)),
        4,
        12
    );
    OLED_TEXT(96, 40, "mm/s");

    OLED_TEXT(0, 50, "V");
    OLED_TEXT(30, 50, ".");
    OLED_TEXT(64, 50, "V");
    OLED_ShowNumber(19, 50, (int)Voltage, 2, 12);
    OLED_ShowNumber(39, 50, (u16)(Voltage * 10) % 10, 2, 12);

    if ((Run_Mode == RUN_MODE_FIXED_CAPSULE) ||
        (Run_Mode == RUN_MODE_VARIABLE_CAPSULE))
    {
        if (capsule_track_stage == CAPSULE_STAGE_FINISHED)
        {
            OLED_TEXT(88, 50, "DONE");
        }
        else if (capsule_recovery_active != 0U)
        {
            OLED_TEXT(88, 50, "RCV ");
        }
        else if (Flag_Stop != 0U)
        {
            OLED_TEXT(88, 50, "STOP");
        }
        else if ((Run_Mode == RUN_MODE_VARIABLE_CAPSULE) &&
                 (g_capsule_speed_state ==
                  CAPSULE_SPEED_STATE_HIGH))
        {
            OLED_TEXT(88, 50, "HIGH");
        }
        else if ((Run_Mode == RUN_MODE_VARIABLE_CAPSULE) &&
                 (g_capsule_speed_state ==
                  CAPSULE_SPEED_STATE_RAMP))
        {
            OLED_TEXT(88, 50, "RAMP");
        }
        else if ((Run_Mode == RUN_MODE_VARIABLE_CAPSULE) &&
                 (g_capsule_speed_state ==
                  CAPSULE_SPEED_STATE_LOW))
        {
            OLED_TEXT(88, 50, "SLOW");
        }
        else
        {
            OLED_TEXT(88, 50, "RUN ");
        }
    }
    else if (Flag_Stop)
    {
        OLED_TEXT(88, 50, "STOP");
    }
    else
    {
        OLED_TEXT(88, 50, "RUN ");
    }

    OLED_Refresh_Gram();
}

/**************************************************************************
Function: Send data to APP
Input   : none
Output  : none
**************************************************************************/
void APP_Show(void)
{
    static u8 flag;
    int Encoder_Left_Show;
    int Encoder_Right_Show;
    int Voltage_Show;

    Voltage_Show = (Voltage - 1000) * 2 / 3;
    if (Voltage_Show < 0)
    {
        Voltage_Show = 0;
    }
    if (Voltage_Show > 100)
    {
        Voltage_Show = 100;
    }

    Encoder_Right_Show = Velocity_Right * 1.1;
    if (Encoder_Right_Show < 0)
    {
        Encoder_Right_Show = -Encoder_Right_Show;
    }

    Encoder_Left_Show = Velocity_Left * 1.1;
    if (Encoder_Left_Show < 0)
    {
        Encoder_Left_Show = -Encoder_Left_Show;
    }

    flag = !flag;

    if (PID_Send == 1)
    {
        printf(
            "{C%d:%d:%d:%d:%d:%d:%d:%d:%d:}$",
            (int)Velocity_KP,
            (int)Velocity_KI,
            (int)BaseSpeed,
            (int)Turn90Angle,
            (int)TurnMaxAngle,
            (int)TurnMidAngle,
            (int)TurnMinAngle,
            (int)ForwardLimit,
            (int)0
        );
        PID_Send = 0;
    }
    else if (flag == 0)
    {
        printf(
            "{A%d:%d:%d:%d}$",
            (int)Encoder_Left_Show,
            (int)Encoder_Right_Show,
            (int)Voltage_Show,
            (int)0
        );
    }
    else
    {
        printf(
            "{B%d:%d:%d}$",
            (int)turn_diff,
            (int)(MotorA.Target_Encoder * 1000),
            (int)base_speed_mm
        );
    }
}

/**************************************************************************
Function: Virtual oscilloscope sends data to upper computer
Input   : none
Output  : none
**************************************************************************/
void DataScope(void)
{
    u8 i;
    unsigned char Send_Count;

    DataScope_Get_Channel_Data(0, 1);
    DataScope_Get_Channel_Data(0, 2);
    DataScope_Get_Channel_Data(0, 3);

    Send_Count = DataScope_Data_Generate(3);

    for (i = 0; i < Send_Count; i++)
    {
        /*
         * 原工程未启用DataScope串口发送，保持不变。
         * uart0_send_char(DataScope_OutPut_Buffer[i]);
         */
    }
}
