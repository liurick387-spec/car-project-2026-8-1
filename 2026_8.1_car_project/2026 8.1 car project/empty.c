#include "board.h"

/* 板载BLS初始化函数，完整声明同时保存在Hardware/key.h。 */
void BLS_Button_Init(void);

u8 Car_Mode = Diff_Car;

int Motor_Left;
int Motor_Right;

/* 定时向调试软件发送数据的控制变量 */
u8 PID_Send;

/* 遥控及运动速度变量 */
float RC_Velocity = 200;
float RC_Turn_Velocity;
float Move_X;
float Move_Y;
float Move_Z;
float PS2_ON_Flag;

/* 左右轮实际速度，单位：mm/s */
float Velocity_Left;
float Velocity_Right;

u16 test_num;
u16 show_cnt;

float Voltage = 0;

int main(void)
{
    /*
     * 独立循迹三模式版本：
     * 1. 模式1：BLS短按后直接以120mm/s定速胶囊巡线；
     * 2. 模式2：保留原APP蓝牙控制；
     * 3. 模式3：BLS短按后直接以140mm/s启动；
     * 4. 模式3确认通过B点并完成关键入弯后，用1秒平滑降到
     *    120mm/s，1750mm里程作为B点漏检兜底；
     * 5. 模式1、3不发送、不接收、也不等待无人机任务指令；
     * 6. 原有红外循迹、B/C/D识别、D点转弯和A点停车逻辑不变。
     */
    SYSCFG_DL_init();

    /* J5的PA8外接LED上电保持熄灭；模式1/3短按BLS启动后点亮。 */
    EXT_LED_OFF();

    /*
     * 直接恢复板载BLS：PA18 / GPIOA.18 / IOMUX_PINCM40。
     * 放在SYSCFG_DL_init()之后，可覆盖此前PA22/PB8按键版本
     * 留下的引脚配置。
     */
    BLS_Button_Init();

    /*
     * 使用此前在实车上验证成功的启动顺序：
     * 系统初始化完成后，首先初始化OLED。
     */
    OLED_Init();

    /* UART1只保留模式2的APP蓝牙接收。模式1、3收到数据直接丢弃。 */
    BT_UART_Init();

    /* 装载当前模式的本地速度并保持停车，等待BLS短按。 */
    CapsuleMode_Init();

    /* 清除左右编码器中断挂起状态 */
    NVIC_ClearPendingIRQ(ENCODERA_INT_IRQN);
    NVIC_ClearPendingIRQ(ENCODERB_INT_IRQN);

    /* 清除5ms控制定时器中断挂起状态 */
    NVIC_ClearPendingIRQ(TIMER_0_INST_INT_IRQN);

    /* 开启左右编码器中断 */
    NVIC_EnableIRQ(ENCODERA_INT_IRQN);
    NVIC_EnableIRQ(ENCODERB_INT_IRQN);

    /* 开启5ms控制定时器中断 */
    NVIC_EnableIRQ(TIMER_0_INST_INT_IRQN);

    /* 开启电池电压ADC中断 */
    NVIC_EnableIRQ(ADC12_VOLTAGE_INST_INT_IRQN);

    while (1)
    {
        /* 获取当前电池电压 */
        Voltage = Get_battery_volt();

        /* 刷新OLED显示 */
        oled_show();

        /*
         * UART1使用RX中断，仅在APP模式解析蓝牙命令，因此不要
         * 再调用旧DMA处理：
         *
         * BTBufferHandler();
         * APP_Show();
         *
         * APP_Show()保持不调用，避免在自动循迹模式产生额外串口输出。
         */
    }
}
