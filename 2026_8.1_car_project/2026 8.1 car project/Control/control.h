/***********************************************
公司：轮趣科技（东莞）有限公司
品牌：WHEELTEC
官网：wheeltec.net
淘宝店铺：shop114407458.taobao.com 
速卖通: https://minibalance.aliexpress.com/store/4455017
版本：5.7
修改时间：2021-04-29

 
Brand: WHEELTEC
Website: wheeltec.net
Taobao shop: shop114407458.taobao.com 
Aliexpress: https://minibalance.aliexpress.com/store/4455017
Version:5.7
Update：2021-04-29

All rights reserved
***********************************************/
#ifndef __CONTROL_H
#define __CONTROL_H
#include "board.h"

extern int Sensor_Left,Sensor_Middle,Sensor_Right,Sensor;
#define EncoderMultiples  2				//编码器倍频数，取决于编码器初始化设置
#define CONTROL_FREQUENCY 200			//编码器数据读取频率
#define	Black_WheelDiameter   0.065f	//轮胎直径
#define Perimeter	0.204203519			//轮子周长(单位:m)
#define MOTOR_GEAR_RATIO       28.0f    // 电机减速比
#define ENCODER_RESOLUTION     13.0f    // 编码器线数
#define Wheelspacing 0.1610f		//主动轮轴距(单位:m)
#define PI 3.1415926
//电机速度控制相关参数结构体
typedef struct  
{
	float Current_Encoder;     	//编码器数值，读取电机实时速度
	float Motor_Pwm;     		//电机PWM数值，控制电机实时速度
	float Target_Encoder;  		//电机目标编码器速度值，控制电机目标速度
	float Velocity; 	 		//电机速度值
}Motor_parameter;

//编码器结构体
typedef struct  
{
  int A;      
  int B;  
}Encoder;
extern float Move_X,Move_Z;						//目标速度和目标转向速度
extern Encoder OriginalEncoder; 					//编码器原始数据   
extern Motor_parameter MotorA,MotorB;				//左右电机相关变量
extern float Voltage_Count,Voltage_All,Voltage;
extern float Velocity_KP,Velocity_KI;	
#define RUN_MODE_FIXED_CAPSULE      1
#define RUN_MODE_APP                2
#define RUN_MODE_VARIABLE_CAPSULE   3

/*
 * 模式1和模式3使用完全相同的150mm/s循迹参数与运行逻辑，
 * 只有OLED模式名称和启动时序不同：
 * - 模式1：BLS短按后保持停车约25秒，再启动；
 * - 模式3：BLS短按后立即启动。
 * 5ms控制周期下：5000个周期约等于25秒。
 */
#define CAPSULE_MODE1_SPEED_MM                 150.0f
#define CAPSULE_MODE3_HIGH_SPEED_MM            CAPSULE_MODE1_SPEED_MM
#define CAPSULE_MODE3_LOW_SPEED_MM             CAPSULE_MODE1_SPEED_MM
#define CAPSULE_START_DELAY_TICKS              5000U

/* 保留状态编号，兼容现有OLED显示代码；当前只使用STOP和FIXED。 */
#define CAPSULE_SPEED_STATE_STOP        0U
#define CAPSULE_SPEED_STATE_FIXED       1U
#define CAPSULE_SPEED_STATE_HIGH        2U
#define CAPSULE_SPEED_STATE_RAMP        3U
#define CAPSULE_SPEED_STATE_LOW         4U

extern volatile int Run_Mode;
extern volatile uint8_t g_capsule_speed_state;

void CapsuleMode_Init(void);
void CapsuleMode_Tick5msFromISR(void);
void CapsuleMode_StartFromISR(void);
void CapsuleMode_StopForModeSwitchFromISR(void);
void TIM6_Init(void); 
void Get_Velocity_From_Encoder(int Encoder1,int Encoder2);
float target_limit_float(float insert,float low,float high);
int target_limit_int(int insert,int low,int high);
void Get_Target_Encoder(float Vx,float Vz);
int Incremental_PI_Left (float Encoder,float Target);
int Incremental_PI_Right (float Encoder,float Target);
void Get_Motor_PWM(void);
void Set_Pwm(int motor_a,int motor_b);
int Turn_Off(void);
int myabs(int a);
void Get_RC(void);
void Key(void);
#endif
