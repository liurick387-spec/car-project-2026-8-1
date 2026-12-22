/***********************************************
��˾����Ȥ�Ƽ�����ݸ�����޹�˾
Ʒ�ƣ�WHEELTEC
������wheeltec.net
�Ա����̣�shop114407458.taobao.com
����ͨ: https://minibalance.aliexpress.com/store/4455017
�汾��5.7
�޸�ʱ�䣺2021-04-29


Brand: WHEELTEC
Website: wheeltec.net
Taobao shop: shop114407458.taobao.com
Aliexpress: https://minibalance.aliexpress.com/store/4455017
Version: 5.7
Update��2021-04-29

All rights reserved
***********************************************/
#include "control.h"

u8 CCD_count,ELE_count;
int Sensor_Left,Sensor_Middle,Sensor_Right,Sensor;

Encoder OriginalEncoder; 					//������ԭʼ����   
Motor_parameter MotorA,MotorB;				//���ҵ����ر���
float Velocity_KP = 933.0f;
float Velocity_KI = 868.0f;
volatile int Run_Mode = RUN_MODE_FIXED_CAPSULE;
/*
 * Flag_Stop由BLS按键、模式切换和终点停车逻辑修改，并在5ms电机
 * 控制中断中读取，因此必须使用volatile，避免优化后保留旧值。
 */
volatile u8 Flag_Stop=1;//小车停止标志位

/*
 * 模式1/3已完全脱离无人机任务通信。
 * 两种模式运行后都使用150mm/s定速循迹；仅启动时序不同：
 * 模式1延时约25秒启动，模式3按下BLS后立即启动。
 */
volatile uint8_t g_capsule_speed_state = CAPSULE_SPEED_STATE_STOP;

/*
 * 模式1和模式3使用完全相同的150mm/s定速循迹逻辑，
 * 仅启动时序不同：模式1延时约25秒，模式3立即启动。
 * 两种模式短按BLS后，PA8外接LED均立即点亮。
 */
static uint32_t g_capsule_start_delay_tick = 0U;
static uint8_t g_capsule_start_pending = 0U;

static void CapsuleMode_LoadStoppedSpeed(void)
{
    g_capsule_start_delay_tick = 0U;
    g_capsule_start_pending = 0U;
    g_capsule_speed_state = CAPSULE_SPEED_STATE_STOP;
    BaseSpeed = CAPSULE_MODE1_SPEED_MM;
}

void CapsuleMode_Init(void)
{
    Flag_Stop = 1U;
    EXT_LED_OFF();
    IR_CapsuleReset();
    CapsuleMode_LoadStoppedSpeed();
}

void CapsuleMode_StartFromISR(void)
{
    if ((Run_Mode != RUN_MODE_FIXED_CAPSULE) &&
        (Run_Mode != RUN_MODE_VARIABLE_CAPSULE))
    {
        return;
    }

    MotorA.Target_Encoder = 0.0f;
    MotorB.Target_Encoder = 0.0f;
    BaseSpeed = CAPSULE_MODE1_SPEED_MM;
    IR_CapsuleReset();

    /* 模式1：BLS短按后保持停车约25秒，再开始巡线。 */
    if (Run_Mode == RUN_MODE_FIXED_CAPSULE)
    {
        Flag_Stop = 1U;
        g_capsule_start_delay_tick = 0U;
        g_capsule_start_pending = 1U;
        g_capsule_speed_state = CAPSULE_SPEED_STATE_STOP;
    }
    else
    {
        /* 模式3：BLS短按后立即以与模式1相同的150mm/s开始巡线。 */
        g_capsule_start_delay_tick = 0U;
        g_capsule_start_pending = 0U;
        g_capsule_speed_state = CAPSULE_SPEED_STATE_FIXED;
        Flag_Stop = 0U;
    }

    /* 模式1/3短按BLS后，PA8外接LED均立即点亮。 */
    EXT_LED_ON();
}

void CapsuleMode_StopForModeSwitchFromISR(void)
{
    Flag_Stop = 1U;
    EXT_LED_OFF();
    MotorA.Target_Encoder = 0.0f;
    MotorB.Target_Encoder = 0.0f;
    CapsuleMode_LoadStoppedSpeed();
}

void CapsuleMode_Tick5msFromISR(void)
{
    if ((Run_Mode != RUN_MODE_FIXED_CAPSULE) &&
        (Run_Mode != RUN_MODE_VARIABLE_CAPSULE))
    {
        return;
    }

    /*
     * 仅模式1使用BLS短按后的25秒等待阶段。
     * 控制周期为5ms，5000个周期约等于25秒。
     * 等待期间不运行巡线状态机、不输出PWM，也不累计赛道里程。
     */
    if ((Run_Mode == RUN_MODE_FIXED_CAPSULE) &&
        (g_capsule_start_pending != 0U))
    {
        Flag_Stop = 1U;
        BaseSpeed = CAPSULE_MODE1_SPEED_MM;
        MotorA.Target_Encoder = 0.0f;
        MotorB.Target_Encoder = 0.0f;

        if (g_capsule_start_delay_tick < CAPSULE_START_DELAY_TICKS)
        {
            g_capsule_start_delay_tick++;
        }

        if (g_capsule_start_delay_tick >= CAPSULE_START_DELAY_TICKS)
        {
            g_capsule_start_delay_tick = 0U;
            g_capsule_start_pending = 0U;

            /* 真正起步前再次清空节点、里程和终点状态。 */
            IR_CapsuleReset();
            BaseSpeed = CAPSULE_MODE1_SPEED_MM;
            g_capsule_speed_state = CAPSULE_SPEED_STATE_FIXED;
            Flag_Stop = 0U;
        }
        return;
    }

    if (Flag_Stop != 0U)
    {
        return;
    }

    /* 模式1延时结束后、模式3立即启动后，均以150mm/s定速巡线。 */
    BaseSpeed = CAPSULE_MODE1_SPEED_MM;
    if (capsule_track_stage != CAPSULE_STAGE_FINISHED)
    {
        g_capsule_speed_state = CAPSULE_SPEED_STATE_FIXED;
    }
}

void TIMER_0_INST_IRQHandler(void)
{
    if(DL_TimerA_getPendingInterrupt(TIMER_0_INST))
    {
        if(DL_TIMER_IIDX_ZERO)
        {
			
			CapsuleMode_Tick5msFromISR();
			Key();
			LED_Flash(100);
			Get_Velocity_From_Encoder(-Get_Encoder_countA,-Get_Encoder_countB);
			Get_Encoder_countA=Get_Encoder_countB=0;
			if(Run_Mode == RUN_MODE_APP)
			{
				Get_RC();         //Handle the APP remote commands //����APPң������
			}
			else if(Flag_Stop == 0U)
			{
				/*
				 * 模式1/3只有在BLS启动后才更新巡线、节点和里程；
				 * 停车时禁止状态机空跑。
				 */
				IRDM_line_inspection();
			}
			else
			{
				MotorA.Target_Encoder = 0.0f;
				MotorB.Target_Encoder = 0.0f;
			}
//			//�������ҵ����Ӧ��PWM
			MotorA.Motor_Pwm = Incremental_PI_Left(MotorA.Current_Encoder,MotorA.Target_Encoder);	
			MotorB.Motor_Pwm = Incremental_PI_Right(MotorB.Current_Encoder,MotorB.Target_Encoder);
			if(!Flag_Stop)
			{
				Set_PWM(-MotorA.Motor_Pwm,MotorB.Motor_Pwm);
			}else Set_PWM(0,0);
		}
    }
}

/**************************************************************************
Function: Get_Velocity_From_Encoder
Input   : none
Output  : none
�������ܣ���ȡ��������ת�����ٶ�
��ڲ���: �� 
����  ֵ����
**************************************************************************/	 	
void Get_Velocity_From_Encoder(int Encoder1,int Encoder2)
{
	
	//Retrieves the original data of the encoder
	//��ȡ��������ԭʼ����
	float Encoder_A_pr,Encoder_B_pr; 
	OriginalEncoder.A=-Encoder1;	
	OriginalEncoder.B=-Encoder2;	
	Encoder_A_pr=OriginalEncoder.A; Encoder_B_pr=-OriginalEncoder.B;
	//������ԭʼ����ת��Ϊ�����ٶȣ���λm/s
	MotorA.Current_Encoder= Encoder_A_pr*CONTROL_FREQUENCY*Perimeter/(EncoderMultiples*ENCODER_RESOLUTION*MOTOR_GEAR_RATIO);  
	MotorB.Current_Encoder= Encoder_B_pr*CONTROL_FREQUENCY*Perimeter/(EncoderMultiples*ENCODER_RESOLUTION*MOTOR_GEAR_RATIO);  
}
//�˶�ѧ��⣬��x��y���ٶȵõ����������ٶ�,Vx��m/s,Vz��λ�Ƕ�/s(�Ƕ���)
void Get_Target_Encoder(float Vx,float Vz)
{
	float amplitude=3.5f; //Wheel target speed limit //����Ŀ���ٶ��޷�
	if(Vx<0) Vz=-Vz;
	else     Vz=Vz;
	//Inverse kinematics //�˶�ѧ���
	 MotorA.Target_Encoder = Vx - Vz * Wheelspacing / 2.0f; //��������ֵ�Ŀ���ٶ�
	 MotorB.Target_Encoder = Vx + Vz * Wheelspacing / 2.0f; //��������ֵ�Ŀ���ٶ�
}


/**************************************************************************
Function: Absolute value function
Input   : a��Number to be converted
Output  : unsigned int
�������ܣ�����ֵ����
��ڲ�����a����Ҫ�������ֵ����
����  ֵ���޷�������
**************************************************************************/
int myabs(int a)
{
	int temp;
	if(a<0)  temp=-a;
	else temp=a;
	return temp;
}

int Turn_Off(void)
{
	u8 temp = 0;
//	if(Voltage>700&&EN==0)//��ѹ����7V��ʹ�ܿ��ش�
//	{
//		temp = 1;
//	}
	return temp;			
}
/**************************************************************************
Function: PWM_Limit
Input   : IN;max;min
Output  : OUT
�������ܣ�����PWM��ֵ
��ڲ���: IN���������  max���޷����ֵ  min���޷���Сֵ 
����  ֵ���޷����ֵ
**************************************************************************/	 	
float PWM_Limit(float IN,float max,float min)
{
	float OUT = IN;
	if(OUT>max) OUT = max;
	if(OUT<min) OUT = min;
	return OUT;
}
/**************************************************************************
�������ܣ�����PI������
��ڲ���������������ֵ��Ŀ���ٶ�
����  ֵ�����PWM
��������ʽ��ɢPID��ʽ 
pwm+=Kp[e��k��-e(k-1)]+Ki*e(k)+Kd[e(k)-2e(k-1)+e(k-2)]
e(k)��������ƫ�� 
e(k-1)������һ�ε�ƫ��  �Դ����� 
pwm�����������
�����ǵ��ٶȿ��Ʊջ�ϵͳ���棬ֻʹ��PI����
pwm+=Kp[e��k��-e(k-1)]+Ki*e(k)
**************************************************************************/
int Incremental_PI_Left (float Encoder,float Target)
{ 	
	 static float Bias,Pwm,Last_bias;
	 Bias=Target-Encoder;                					//����ƫ��
	 Pwm+=Velocity_KP*(Bias-Last_bias)+Velocity_KI*Bias;   	//����ʽPI������
	if(Flag_Stop) Pwm=0;
	 if(Pwm>7800)Pwm=7800;
	 if(Pwm<-7800)Pwm=-7800;
	 Last_bias=Bias;	                   					//������һ��ƫ�� 
	 return Pwm;                         					//�������
}


int Incremental_PI_Right (float Encoder,float Target)
{ 	
	 static float Bias,Pwm,Last_bias;
	 Bias=Target-Encoder;                					//����ƫ��
	 Pwm+=Velocity_KP*(Bias-Last_bias)+Velocity_KI*Bias;   	//����ʽPI������
	if(Flag_Stop) Pwm=0;
	 if(Pwm>7800)Pwm=7800;
	 if(Pwm<-7800)Pwm=-7800;
	 Last_bias=Bias;	                   					//������һ��ƫ�� 
	 return Pwm;                         					//�������
}
/**************************************************************************
Function: Processes the command sent by APP through usart 2
Input   : none
Output  : none
�������ܣ���APPͨ������2���͹�����������д���
��ڲ�������
����  ֵ����
**************************************************************************/
void Get_RC(void)
{
	u8 Flag_Move=1;
	 switch(Flag_Direction) //Handle direction control commands //���������������
	 { 
			case 1:      Move_X=+RC_Velocity;  	 Move_Z=0;         break;
			case 2:      Move_X=+RC_Velocity;  	 Move_Z=-PI/2;   	 break;
			case 3:      Move_X=0;      				 Move_Z=-PI/2;   	 break;	 
			case 4:      Move_X=-RC_Velocity;  	 Move_Z=-PI/2;     break;		 
			case 5:      Move_X=-RC_Velocity;  	 Move_Z=0;         break;	 
			case 6:      Move_X=-RC_Velocity;  	 Move_Z=+PI/2;     break;	 
			case 7:      Move_X=0;     	 			 	 Move_Z=+PI/2;     break;
			case 8:      Move_X=+RC_Velocity; 	 Move_Z=+PI/2;     break; 
			default:     Move_X=0;               Move_Z=0;         break;
	 }
	 if     (Flag_Left ==1)  Move_Z= PI/2; //left rotation  //����ת 
	 else if(Flag_Right==1)  Move_Z=-PI/2; //right rotation //����ת	
//	}
	
//	//Z-axis data conversion //Z������ת��
	if(Car_Mode==Akm_Car)
	{
		//Ackermann structure car is converted to the front wheel steering Angle system target value, and kinematics analysis is pearformed
		//�������ṹС��ת��Ϊǰ��ת��Ƕ�
		Move_Z=Move_Z*2/9; 
	}
	else if(Car_Mode==Diff_Car||Car_Mode==Tank_Car||Car_Mode==FourWheel_Car)
	{
//	  if(Move_X<0) Move_Z=-Move_Z; //The differential control principle series requires this treatment //���ٿ���ԭ��ϵ����Ҫ�˴���
		Move_Z=Move_Z*RC_Velocity/200;
	}		
	
	//Unit conversion, mm/s -> m/s
  //��λת����mm/s -> m/s	
	Move_X=Move_X/1000;       Move_Y=Move_Y/1000;         Move_Z=Move_Z;
	
	//Control target value is obtained and kinematics analysis is performed
	//�õ�����Ŀ��ֵ�������˶�ѧ����
	Get_Target_Encoder(Move_X,Move_Z);
}

/**************************************************************************
Function: Press the key to modify the car running state
Input   : none
Output  : none
�������ܣ������޸�С������״̬
��ڲ�������
����  ֵ����
**************************************************************************/
void Key(void)
{
    UserKeyState_t key_event;

    key_event = key_scan(CONTROL_FREQUENCY);

    if (key_event == USEKEY_single_click)
    {
        /*
         * 短按松开：执行当前模式。
         * 模式1/3直接启动本地循迹；模式2保持原APP启停功能。
         */
        if (Run_Mode == RUN_MODE_APP)
        {
            Flag_Stop = !Flag_Stop;
        }
        else
        {
            CapsuleMode_StartFromISR();
        }
    }
    else if (key_event == USEKEY_long_click)
    {
        /*
         * 按住约1秒：切换模式。
         * NO.1 -> APP -> NO.3 -> NO.1
         */
        Run_Mode++;
        if (Run_Mode > RUN_MODE_VARIABLE_CAPSULE)
        {
            Run_Mode = RUN_MODE_FIXED_CAPSULE;
        }

        IR_CapsuleReset();
        CapsuleMode_StopForModeSwitchFromISR();
    }
}
