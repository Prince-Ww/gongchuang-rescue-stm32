#include "sys.h"
#include "delay.h"
#include "usart.h"
#include "led.h"
#include "KEY.h"
#include "timer.h"
#include "motor.h"
#include "encoder.h"
#include "oled.h"
#include "system.h"

void Init_Catch(uint8_t mode);


//修改
//出发程序：Init_Catch
//找球：BallPusher在爪子闭合前降下
//step = 7：改为第一次抓，黑黄球，其他球分开
//step = 11：改为靠近停止，张开爪子，next_step为19
//串口中断：只有第一个球会持续检查杂球
//OpenTotally
//抓球后舵机断电
	
int main(void)
{ 
	
	
  NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);  // 配置中断优先级分组：全部用于抢占优先级
  SysTick_Init();  // 初始化 SysTick，供微秒、毫秒延时使用
  V1_0_LED_Init();  // 初始化 PE8 状态指示灯
  KEY_Init();  // 初始化启动、红蓝方选择等按键
  uart2_init(115200);  // 初始化光流串口 USART2，波特率 115200
  uart4_init(115200);  // 初始化 K230 视觉串口 UART4，波特率 115200
  uart5_init(115200);  // 初始化 HWT101 陀螺仪串口 UART5，波特率 115200
  I2C_GPIOInit();  // 初始化保留 IMU 驱动使用的软件 I2C 引脚
	
  TIM1_PWM_Init(16799,0);  // 初始化电机 C、D 的 PWM 通道
  TIM9_PWM_Init(16799,0);  // 初始化电机 B 的 PWM 通道
  TIM10_PWM_Init(16799,0);  // 初始化电机 A 的第一路 PWM 通道
  TIM11_PWM_Init(16799,0);  // 初始化电机 A 的第二路 PWM 通道
	
  Encoder_Init_TIM2();  // 初始化电机 A 的编码器接口
  Encoder_Init_TIM3();  // 初始化电机 B 的编码器接口
  Encoder_Init_TIM4();  // 初始化电机 C 的编码器接口
  Encoder_Init_TIM5();  // 初始化电机 D 的编码器接口
	
  TIM7_Int_Init(100-1,8400-1);   // 10 ms 定时中断，周期执行编码器读取和电机闭环控制
  TIM6_Int_Init(1000-1,8400-1);  // 100 ms 定时中断，更新流程计时并刷新 OLED

  OLED_Init();  // 初始化 OLED 调试显示屏
  //	MPU6050_initialize();	
  HWT101_Init();  // 配置 HWT101，完成航向归零、输出频率及波特率设置
	
	
  // 舵机 PWM：TIM12 控制收拢机构和摄像头，TIM8 控制推送机构
  TIM12_SERVO_Init(20000-1,84-1);    // 初始化 TIM12 舵机 PWM，50 Hz；CH1 为收拢机构，CH2 为摄像头
  TIM8_SERVO_Init(20000-1,84-1);  // 初始化 TIM8 舵机 PWM，CH4 用于推送机构
	
  // 初始里程与控制模式
  MOTOR_A.Position = 0;  // 清零电机 A 的累计里程，单位 mm
  MOTOR_B.Position = 0;  // 清零电机 B 的累计里程，单位 mm
  MOTOR_C.Position = 0;  // 清零电机 C 的累计里程，单位 mm
  MOTOR_D.Position = 0;   // 清零电机 D 的累计里程，单位 mm
	
  P_Control = 0;  // 关闭位置环，默认采用速度控制
  V_Control = 1;   // 开启速度环；P_Control、V_Control 同为 1 时执行位置、速度串级控制
	
  Auto_ON_Flag = 0;  // 暂不运行自动比赛流程，等待启动按键
	
  Seek_Save = 0;  // 清除搜索安全区阶段标志
  Seek_Ball = 0;  // 清除搜索目标阶段标志
  Angle = 0;  // 清零旧 MPU6050 累计角度，当前主流程未使用此角度

  Vision_Up();  // 将摄像头设为抬起姿态
  Arm_Open();  // 张开收拢机构
  delay_ms(300);  // 等待舵机动作完成
  BallPusher_Lowest();  // 将推送机构设为最低预设位置
	

  red = 0,blue = 0,yellow = 0,black = 0;  // 清零各颜色目标的处理计数
  yellow_flag = 0,red_flag = 0,black_flag = 0,blue_flag = 0;  // 清除本轮目标颜色选择
	
  BLUE = 0;   // 取消蓝方选择，默认使用红方
  RED = 1;  // 选择红方作为默认阵营，可在主循环中通过按键切换
  Double_Get_En = 0;  // 关闭双黑目标功能，当前决赛版本未启用
  DeadZone_Catch_En = 1;  // 开启抓取过程中的死区判断与绕行处理
  BackWard_Check_En = 1;  // 开启退出安全区后的航向检查
  Avoid_Collision_En = 0;  // 关闭靠近安全区时的降速处理
	
  Timer_Count = -4;   // 停止通用流程计时，-4 为停计标记
  Timer_Count_2_6 = -4;  // 停止靠近、收拢阶段的总计时，-4 为停计标记
	
  if(BLUE == 1)  // 蓝方：首次选择己方蓝色普通目标
  {
    yellow_flag = 0,red_flag = 0,black_flag = 0,blue_flag = 1;  // 选择蓝色目标，清除其余颜色选择
    usart4_send(0x04);  // 向 K230 发送蓝色目标选择命令 0x04
  }
  else if(RED == 1)  // 红方：首次选择己方红色普通目标
  {
    yellow_flag = 0,red_flag = 1,black_flag = 0,blue_flag = 0;  // 选择红色目标，清除其余颜色选择
    usart4_send(0x03);  // 向 K230 发送红色目标选择命令 0x03
  }
	
	
	
  //Arm_Mid_First!!!
  //BallPusher_Low
	


  while(1)
  {
    if(RED_KEY == 0)
    {
      RED = 1;
      BLUE = 0;
      yellow_flag = 0,red_flag = 1,black_flag = 0,blue_flag = 0;
      usart4_send(0x03);
    }
		
    if(BLUE_KEY == 0)
    {
      RED = 0;
      BLUE = 1;
      yellow_flag = 0,red_flag = 0,black_flag = 0,blue_flag = 1;
      usart4_send(0x04);
    }

    if(KEY == 0 || START_KEY== 0)   
    {
      P_Control = 0;
      V_Control = 1;
      Auto_ON_Flag = 1;
			
			
			
      Init_Catch(0);
    } 
		
		//主体控制函数
    Classic_Move_Auto();
		

		

    //      printf("samples:%d, %d\n",step,Move_Error_Flag);
	
      		
  }
	
}



void Init_Catch(uint8_t mode)
{
  Arm_Close();
	
	
  if(mode == 0)
  {
    Move_Z = -3;
    delay_ms(450);
    Velocity_Set_Zero();
    Move_X = 1.4;
    delay_ms(900);
    Velocity_Set_Zero();
    delay_ms(900);
    Before_Seek_Ball();
    step = 2;
  }
  else
  {
    Move_X = 1.5;
    delay_ms(850);
    Move_X = -1.5;
    delay_ms(600);
    Velocity_Set_Zero();
		
    Before_Seek_Ball();
    step = 2;
  }
	
  Stupid_Normal = 1;
  Move_Error_Flag = 7;
	
}
