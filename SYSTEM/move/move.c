#include "stm32f4xx.h"                  // Device header
#include "system.h"
#include "move.h"
#include <math.h>

#define Time_Limit 100
#define Time_Limit_Catch 70
#define Time_Limit_Catch_All 210
#define Time_Limit_Save 70
#define Time_Limit_Seek 120




//========== PWM清除使用变量 ==========//
u8 start_check_flag = 0;//标记是否需要清空PWM
u8 wait_clear_times = 0;
u8 start_clear = 0;     //标记开始清除PWM
void auto_pwm_clear(void);
volatile u8 clear_state = 0x00;
/*------------------------------------*/

uint8_t Flag_5 = 0;
uint8_t Internal_Flag = 0;


/**************************************************************************
Function: Floating-point data calculates the absolute value
Input   : float
Output  : The absolute value of the input number
函数功能：浮点型数据计算绝对值
入口参数：浮点数
返回  值：输入数的绝对值
**************************************************************************/
float float_abs(float insert)
{
  if(insert>=0)
    return insert;
  else
    return -insert;
}

u32 int_abs(int a)
{
  u32 temp;
  if(a<0)
    temp=-a;
  else
    temp = a;
  return temp;
}
/**************************************************************************
Function: Limiting function
Input   : Value
Output  : none
函数功能：限幅函数
入口参数：幅值
返回  值：无
**************************************************************************/
float target_limit_float(float insert,float low,float high)
{
  if (insert < low)
    return low;
  else if (insert > high)
    return high;
  else
    return insert;	
}
int target_limit_int(int insert,int low,int high)
{
  if (insert < low)
    return low;
  else if (insert > high)
    return high;
  else
    return insert;	
}

/**************************************************************************
Function: Limit PWM value
Input   : Value
Output  : none
函数功能：限制PWM值 
入口参数：幅值
返回  值：无
**************************************************************************/
void Limit_Pwm(int amplitude)
{	
  MOTOR_A.Motor_Pwm=target_limit_float(MOTOR_A.Motor_Pwm,-amplitude,amplitude);
  MOTOR_B.Motor_Pwm=target_limit_float(MOTOR_B.Motor_Pwm,-amplitude,amplitude);
  MOTOR_C.Motor_Pwm=target_limit_float(MOTOR_C.Motor_Pwm,-amplitude,amplitude);
  MOTOR_D.Motor_Pwm=target_limit_float(MOTOR_D.Motor_Pwm,-amplitude,amplitude);
}	    







/**************************************************************************
Function: Incremental PI controller
Input   : Encoder measured value (actual speed), target speed
Output  : Motor PWM
According to the incremental discrete PID formula
pwm+=Kp[e（k）-e(k-1)]+Ki*e(k)+Kd[e(k)-2e(k-1)+e(k-2)]
e(k) represents the current deviation
e(k-1) is the last deviation and so on
PWM stands for incremental output
In our speed control closed loop system, only PI control is used
pwm+=Kp[e（k）-e(k-1)]+Ki*e(k)

函数功能：增量式PI控制器
入口参数：编码器测量值(实际速度)，目标速度
返回  值：电机PWM
根据增量式离散PID公式 
pwm+=Kp[e（k）-e(k-1)]+Ki*e(k)+Kd[e(k)-2e(k-1)+e(k-2)]
e(k)代表本次偏差 
e(k-1)代表上一次的偏差  以此类推 
pwm代表增量输出
在我们的速度控制闭环系统里面，只使用PI控制
pwm+=Kp[e（k）-e(k-1)]+Ki*e(k)
**************************************************************************/
int Incremental_PI_A (float Encoder,float Target)
{ 	
  static float Bias,Pwm,Last_bias;
  Bias=Target-Encoder; //Calculate the deviation //计算偏差
  Pwm+=Velocity_KP*(Bias-Last_bias)+Velocity_KI*Bias; 
  if(Pwm>16700)
    Pwm=16700;
  if(Pwm<-16700)
    Pwm=-16700;
  Last_bias=Bias; //Save the last deviation //保存上一次偏差 
	
  //清除PWM标志位，该位为1时代表需要清除PWM
  if( start_clear )
  {		
    Pwm=0;
    clear_state ++;
  }
	
  return Pwm;    
}
int Incremental_PI_B (float Encoder,float Target)
{  
  static float Bias,Pwm,Last_bias;
  Bias=Target-Encoder; //Calculate the deviation //计算偏差
  Pwm+=Velocity_KP*(Bias-Last_bias)+Velocity_KI*Bias;  
  if(Pwm>16700)
    Pwm=16700;
  if(Pwm<-16700)
    Pwm=-16700;
  Last_bias=Bias; //Save the last deviation //保存上一次偏差 
	
  if( start_clear ) 
  {
    Pwm=0;
    clear_state ++;
  }
  return Pwm;
}
int Incremental_PI_C (float Encoder,float Target)
{  
  static float Bias,Pwm,Last_bias;
  Bias=Target-Encoder; //Calculate the deviation //计算偏差
  Pwm+=Velocity_KP*(Bias-Last_bias)+Velocity_KI*Bias; 
  if(Pwm>16700)
    Pwm=16700;
  if(Pwm<-16700)
    Pwm=-16700;
  Last_bias=Bias; //Save the last deviation //保存上一次偏差 
	
  if( start_clear ) 
  {
    Pwm=0;
    clear_state ++;
  }
  return Pwm; 
}
int Incremental_PI_D (float Encoder,float Target)
{  
  static float Bias,Pwm,Last_bias;
	
  Bias=Target-Encoder; //Calculate the deviation //计算偏差
  Pwm+=Velocity_KP*(Bias-Last_bias)+Velocity_KI*Bias;  
  if(Pwm>16700)
    Pwm=16700;
  if(Pwm<-16700)
    Pwm=-16700;
  Last_bias=Bias; //Save the last deviation //保存上一次偏差 
	
	
  if( start_clear ) 
  {
    Pwm=0;
    clear_state ++;
		
    //4个电机均清除完毕，则关闭清除任务
    if( clear_state == 4 ) 
    {
      start_clear = 0;
      clear_state=0;
      //			MOTOR_A.Target_Position = 0;
      //			MOTOR_A.Position = 0;
      //			MOTOR_B.Target_Position = 0;
      //			MOTOR_B.Position = 0;
      //			MOTOR_C.Target_Position = 0;
      //			MOTOR_C.Position = 0;
      //			MOTOR_D.Target_Position = 0;
      //			MOTOR_D.Position = 0;
			
    }
  }
  return Pwm; 
}





//位置控制的位置式PID

float Position_FeedbackControl_A(float Current_P,float Target_P)
{
  float Bias, ControlVelocity; 
  static float Last_Bias,Integral_Bias;
  
  Bias = Target_P - Current_P;
  if(Bias<100&&Bias>-100)
  {
    Motor_Move_Finish_Flag = 1;
    ControlVelocity=0; //死区
  }
  else 
  {
    Integral_Bias += Bias; 
    if(Integral_Bias> 50)
      Integral_Bias= 50;	//积分限幅
    if(Integral_Bias<-50)
      Integral_Bias=-50;	
	
    ControlVelocity=Position_KP*Bias + Position_KI*Integral_Bias + Position_KD*(Bias - Last_Bias); //位置式PID计算
		
    Last_Bias = Bias;
  }
	
  if(ControlVelocity > 650)
    ControlVelocity = 650;
  if(ControlVelocity < -650)
    ControlVelocity = -650;
	
  ControlVelocity = ControlVelocity/1000; //mm/s 转 m/s
  return ControlVelocity;
}


float Position_FeedbackControl_B(float Current_P,float Target_P)
{
  float Bias, ControlVelocity; 
  static float Last_Bias,Integral_Bias;
  
  Bias = Target_P - Current_P;
  if(Bias<100&&Bias>-100)
  {
    ControlVelocity=0; //死区
  }
  else 
  {
    Integral_Bias += Bias; 
    if(Integral_Bias> 500)
      Integral_Bias= 500;	//积分限幅
    if(Integral_Bias<-500)
      Integral_Bias=-500;	
	
    ControlVelocity=Position_KP*Bias + Position_KI*Integral_Bias + Position_KD*(Bias - Last_Bias); //位置式PID计算
		
    Last_Bias = Bias;
  }
	
  if(ControlVelocity > 650)
    ControlVelocity = 650;
  if(ControlVelocity < -650)
    ControlVelocity = -650;

  ControlVelocity = ControlVelocity/1000; //mm/s 转 m/s
  return ControlVelocity;
}


float Position_FeedbackControl_C(float Current_P,float Target_P)
{
  float Bias, ControlVelocity; 
  static float Last_Bias,Integral_Bias;
  
  Bias = Target_P - Current_P;
  if(Bias<100&&Bias>-100)
  {
    ControlVelocity=0; //死区
  }
  else 
  {
    Integral_Bias += Bias; 
    if(Integral_Bias> 500)
      Integral_Bias= 500;	//积分限幅
    if(Integral_Bias<-500)
      Integral_Bias=-500;	
	
    ControlVelocity=Position_KP*Bias + Position_KI*Integral_Bias + Position_KD*(Bias - Last_Bias); //位置式PID计算
		
    Last_Bias = Bias;
  }
	
  if(ControlVelocity > 650)
    ControlVelocity = 650;
  if(ControlVelocity < -650)
    ControlVelocity = -650;
	
  ControlVelocity = ControlVelocity/1000; //mm/s 转 m/s
  return ControlVelocity;
}




float Position_FeedbackControl_D(float Current_P,float Target_P)
{
  float Bias, ControlVelocity; 
  static float Last_Bias,Integral_Bias;
  
  Bias = Target_P - Current_P;
  if(Bias<100&&Bias>-100)
  {
    ControlVelocity=0; //死区
  }
  else 
  {
    Integral_Bias += Bias; 
    if(Integral_Bias> 500)
      Integral_Bias= 500;	//积分限幅
    if(Integral_Bias<-500)
      Integral_Bias=-500;	
	
    ControlVelocity=Position_KP*Bias + Position_KI*Integral_Bias + Position_KD*(Bias - Last_Bias); //位置式PID计算
		
    Last_Bias = Bias;
  }

  if(ControlVelocity > 650)
    ControlVelocity = 650;
  if(ControlVelocity < -650)
    ControlVelocity = -650;
	
  ControlVelocity = ControlVelocity/1000; //mm/s 转 m/s
  return ControlVelocity;
}










float SeekTarget_FeedbackControl_Test(float Current_P,float Target_P)
{
  static int dead_zone;
  float Bias, ControlVelocity; 
  static float Last_Bias,Integral_Bias;
	
  dead_zone = 70;
  Bias = Target_P - Current_P;
	
  if(Bias<dead_zone&&Bias>-dead_zone)
  {
    PID_Finish_Flag = 1;
    ControlVelocity=0; //死区
  }
  else 
  {
    PID_Finish_Flag = 0;
    Integral_Bias += Bias; 
    if(Integral_Bias> 500)
      Integral_Bias= 500;	//积分限幅
    if(Integral_Bias<-500)
      Integral_Bias=-500;	
	
    ControlVelocity=Seek_KP_Test*Bias + Seek_KI_Test*Integral_Bias + Seek_KD_Test*(Bias - Last_Bias); //位置式PID计算
    Last_Bias = Bias;
  }
	

  if(ControlVelocity > 3500)
    ControlVelocity = 3500;
  if(ControlVelocity < -3500)
    ControlVelocity = -3500;

			
  return ControlVelocity/1000; //量纲转换
}



//转圈寻找目标的PID
float SeekTarget_FeedbackControl(float Current_P,float Target_P,uint8_t S_K)
{
  float Bias, ControlVelocity; 
  static float Last_Bias,Integral_Bias;

  Bias = Target_P - Current_P;
	

  if(S_K == 1)
  {
    if(Bias < 40&&Bias > -40)
    {
      PID_Finish_Flag = 1;
      ControlVelocity=0; //死区
    }
    else 
    {
      if(Current_P < Target_P)
      {
        ControlVelocity = 1100;
      }
      else
      {
        ControlVelocity = -1100;
      }
    }
  }
  else
  {
		
		
    if( Vision_Y_Current < 150)   //较远距离的找球
    {
			
      if(Bias < 40 && Bias > -40)
      {
        PID_Finish_Flag = 1;
        ControlVelocity=0; //死区
      }
      else 
      {
        PID_Finish_Flag = 0;
        Integral_Bias += Bias; 
        if(Integral_Bias> 200)
          Integral_Bias= 200;	//积分限幅
        if(Integral_Bias<-200)
          Integral_Bias=-200;	
			
        ControlVelocity=Seek_KP_2*Bias + Seek_KI_2*Integral_Bias + Seek_KD_2*(Bias - Last_Bias); //位置式PID计算
        Last_Bias = Bias;
      }
			
      if(Current_P == 0)
      {
        ControlVelocity = 3500;
      }
      else
      {
        if(ControlVelocity > 2800)
          ControlVelocity = 2800;
        if(ControlVelocity < -2800)
          ControlVelocity = -2800;
      }
			
			
    }
    else                            //较近距离找球
    {
			
      if(Bias < 40 && Bias > -40)
      {
        PID_Finish_Flag = 1;
        ControlVelocity=0; //死区
      }
      else 
      {
        PID_Finish_Flag = 0;
        Integral_Bias += Bias; 
        if(Integral_Bias> 200)
          Integral_Bias= 200;	//积分限幅
        if(Integral_Bias<-200)
          Integral_Bias=-200;	
			
        ControlVelocity=Seek_KP_1*Bias + Seek_KI_1*Integral_Bias + Seek_KD_1*(Bias - Last_Bias); //位置式PID计算
        Last_Bias = Bias;
      }
			
      if(ControlVelocity > 3500)
        ControlVelocity = 3500;
      if(ControlVelocity < -3500)
        ControlVelocity = -3500;
    }
		
		
  }
	
  if(Stupid_Normal == 1)
  {
    if(ControlVelocity > 2000)
      ControlVelocity = 2000;
    if(ControlVelocity < -2000)
      ControlVelocity = -2000;
  }
	
  if(Zigzag_Flag == 1 && Current_P == 0)
  {
    if( Temp_Angle >= 0 && Temp_Angle <= 90.0f  )
    {
      ControlVelocity = - ControlVelocity;
    }
    else if(  Temp_Angle < -90.0f && Temp_Angle >= -180.0f )
    {
      ControlVelocity = - ControlVelocity;
    }
    else
    {
      ControlVelocity = ControlVelocity;
    }
  }
	
  return ControlVelocity/1000; //量纲转换
}





//转圈寻找目标的PID
float SeekTarget_FeedbackControl_Close(float Current_P,float Target_P,uint8_t S_K)
{
  static int dead_zone;
  float Bias, ControlVelocity; 
  static float Last_Bias,Integral_Bias;
	
  dead_zone = 40;
  Bias = Target_P - Current_P;
	
  if(S_K == 1)
  {
    if(Bias < 40&&Bias > -40)
    {
      PID_Finish_Flag = 1;
      ControlVelocity=0; //死区
    }
    else 
    {
      if(Current_P < Target_P)
      {
        ControlVelocity = 900;
      }
      else
      {
        ControlVelocity = -900;
      }
    }
  }
  else
  {
    if(Bias < dead_zone&&Bias > -dead_zone)
    {
      PID_Finish_Flag = 1;
      ControlVelocity=0; //死区
    }
    else 
    {
      PID_Finish_Flag = 0;
      Integral_Bias += Bias; 
      if(Integral_Bias> 200)
        Integral_Bias= 200;	//积分限幅
      if(Integral_Bias<-200)
        Integral_Bias=-200;	
		
      ControlVelocity=Seek_C_KP*Bias + Seek_C_KI*Integral_Bias + Seek_C_KD*(Bias - Last_Bias); //位置式PID计算
      Last_Bias = Bias;
    }
    if(ControlVelocity > 2500)
      ControlVelocity = 2500;
    if(ControlVelocity < -2500)
      ControlVelocity = -2500;
  }
	
	
  return ControlVelocity/1000; //量纲转换
}



//抓球专用
float SeekTarget_FeedbackControl_Get(float Current_P,float Target_P) 
{
  float Bias, ControlVelocity; 
  static float Last_Bias,Integral_Bias;
  static int deadzone = 10;
	
	
  
  Bias = Target_P - Current_P;
	
  if(Bias < deadzone && Bias > -deadzone)
  {
    ControlVelocity=0; //死区
  }
  else 
  {
		
    Integral_Bias += Bias; 
    if(Integral_Bias> 200)
      Integral_Bias= 200;	//积分限幅
    if(Integral_Bias<-200)
      Integral_Bias=-200;	
	  
    ControlVelocity=Seek_G_KP*Bias + Seek_G_KI*Integral_Bias + Seek_G_KD*(Bias - Last_Bias); //位置式PID计算
		
    Last_Bias = Bias;
  }
	
  if(ControlVelocity > 1000)
    ControlVelocity = 1000;
  if(ControlVelocity < -1000)
    ControlVelocity = -1000;

	
  return ControlVelocity/1000; //量纲转换
}





float SeekTarget_FeedbackControl_Save(float Current_P,float Target_P)
{
  static int dead_zone;
  float Bias, ControlVelocity; 
  static float Last_Bias,Integral_Bias;
	
  dead_zone = 80;
  Bias = Target_P - Current_P;
	
  if(Bias<dead_zone&&Bias>-dead_zone)
  {
    PID_Finish_Flag = 1;
    ControlVelocity=0; //死区
  }
  else 
  {
    PID_Finish_Flag = 0;
    Integral_Bias += Bias; 
    if(Integral_Bias> 200)
      Integral_Bias= 200;	//积分限幅
    if(Integral_Bias<-200)
      Integral_Bias=-200;	
	
    ControlVelocity=Seek_S_KP*Bias + Seek_S_KI*Integral_Bias + Seek_S_KD*(Bias - Last_Bias); //位置式PID计算
    Last_Bias = Bias;
  }
	
  //		if(ControlVelocity > 2800) ControlVelocity = 2800;
  //	  if(ControlVelocity < -2800) ControlVelocity = -2800;
	
  if(ControlVelocity > 3800)
    ControlVelocity = 3800;
  if(ControlVelocity < -3800)
    ControlVelocity = -3800;

	
	
  if(Current_P == 0)
  {
    if(Temp_Angle >= -90.0f && Temp_Angle <= 90.0f)
    {
      if(step == 10)
      {
        ControlVelocity = -ControlVelocity;
      }
      else
      {
        ControlVelocity = ControlVelocity;
      }
    }
    else
    {
      if(step == 10)
      {
        ControlVelocity = ControlVelocity;
      }
      else
      {
        ControlVelocity = -ControlVelocity;
      }
    }
  }
	
	
  return ControlVelocity/1000; //量纲转换
}



float SeekTarget_FeedbackControl_Start(float Current_P,float Target_P)
{
  static int dead_zone;
  float Bias, ControlVelocity; 
  static float Last_Bias,Integral_Bias;
	
  dead_zone = 50;
  Bias = Target_P - Current_P;
	
  if(Bias<dead_zone&&Bias>-dead_zone)
  {
    PID_Finish_Flag = 1;
    ControlVelocity=0; //死区
  }
  else 
  {
    PID_Finish_Flag = 0;
    Integral_Bias += Bias; 
    if(Integral_Bias> 200)
      Integral_Bias= 200;	//积分限幅
    if(Integral_Bias<-200)
      Integral_Bias=-200;	
	
    ControlVelocity=Seek_S_KP*Bias + Seek_S_KI*Integral_Bias + Seek_S_KD*(Bias - Last_Bias); //位置式PID计算
    Last_Bias = Bias;
  }
	

	

  if(ControlVelocity > 1000)
    ControlVelocity = 1000;
  if(ControlVelocity < -1000)
    ControlVelocity = -1000;
 
  if(Current_P == 0)
  {
    if(step == 20)
    {
      ControlVelocity = -ControlVelocity;
    }
    else if(step == 18)
    {
      ControlVelocity = -ControlVelocity;
    }
  }

	
	

	
	
  return ControlVelocity/1000; //量纲转换
}



float SeekTarget_FeedbackControl_Save_Get(float Current_P,float Target_P) 
{
  float Bias, ControlVelocity; 
  static float Last_Bias,Integral_Bias;
  
  Bias = Target_P - Current_P;
	
  if(Bias<20&&Bias>-20)
  {
    ControlVelocity=0; //死区
  }
  else 
  {
    Integral_Bias += Bias; 
    if(Integral_Bias> 200)
      Integral_Bias= 200;	//积分限幅
    if(Integral_Bias<-200)
      Integral_Bias=-200;	
	  
    ControlVelocity=Seek_G_KP*Bias + Seek_G_KI*Integral_Bias + Seek_G_KD*(Bias - Last_Bias); //位置式PID计算
		
    Last_Bias = Bias;
  }
	
  if(ControlVelocity > 800)
    ControlVelocity = 800;
  if(ControlVelocity < -800)
    ControlVelocity = -800;

	
  return ControlVelocity/1000; //量纲转换
}


//前进抓取目标PID
float GetTarget_FeedbackControl(float Current_P,float Target_P)
{
  float Bias, ControlVelocity; 
  static float Last_Bias,Integral_Bias;
  
  Bias = Target_P - Current_P;
	
  if(Bias < 80) //40
  {
    ControlVelocity=350; //死区  //200
    PID_Finish_Flag = 1;
  }
  else 
  {
    PID_Finish_Flag = 0;
    Integral_Bias += Bias; 
    if(Integral_Bias> 200)
      Integral_Bias= 200;	//积分限幅
    if(Integral_Bias<-200)
      Integral_Bias=-200;	
	
    if(Vision_Y_Current <= 100)
    {
      ControlVelocity=Get_KP_2*Bias + Get_KI_2*Integral_Bias + Get_KD_2*(Bias - Last_Bias); //距离较远时
    }
    else
    {
      ControlVelocity=Get_KP_1*Bias + Get_KI_1*Integral_Bias + Get_KD_1*(Bias - Last_Bias); //距离较近时
    }
		
    Last_Bias = Bias;
  }

  if(ControlVelocity > 1000)
    ControlVelocity = 1000;
  if(ControlVelocity < -1000)
    ControlVelocity = -1000;
	

	
  return ControlVelocity/1000;
}



float GetTarget_FeedbackControl_Close(float Current_P,float Target_P)
{
	
  float Bias, ControlVelocity; 
  static float Last_Bias,Integral_Bias;
  
  Bias = Target_P - Current_P;
	
  if(Bias < 25)
  {
    ControlVelocity=0; //死区
    PID_Finish_Flag = 1;
  }
  else 
  {
    PID_Finish_Flag = 0;
    Integral_Bias += Bias; 
    if(Integral_Bias> 200)
      Integral_Bias= 200;	//积分限幅
    if(Integral_Bias<-200)
      Integral_Bias=-200;	
	
    ControlVelocity=Get_C_KP*Bias + Get_C_KI*Integral_Bias + Get_C_KD*(Bias - Last_Bias); //位置式PID计算
		
    Last_Bias = Bias;
  }
	
  if(ControlVelocity > 500)
    ControlVelocity = 500;  
  if(ControlVelocity < -500)
    ControlVelocity = -500;
	
  if(Stupid_Normal == 1)
  {
    if(ControlVelocity > 200)
      ControlVelocity = 200;  
    if(ControlVelocity < -200)
      ControlVelocity = -200;
  }

	
  return ControlVelocity/1000;
}



float GetTarget_FeedbackControl_Save(float Current_P,float Target_P)
{
  float Bias, ControlVelocity; 
  static float Last_Bias,Integral_Bias;
  
  Bias = Target_P - Current_P;
  if(Bias < 25)
  {
    ControlVelocity=200; //死区  //!!!
    PID_Finish_Flag = 1;
  }
  else 
  {
    PID_Finish_Flag = 0;
    Integral_Bias += Bias; 
    if(Integral_Bias> 200)
      Integral_Bias= 200;	//积分限幅
    if(Integral_Bias<-200)
      Integral_Bias=-200;	
	
    ControlVelocity=Get_S_KP*Bias + Get_S_KI*Integral_Bias + Get_S_KD*(Bias - Last_Bias); //位置式PID计算
		
    Last_Bias = Bias;
  }
  
  if(global_angle <= 40 || global_angle >= 140)
  {
    if(ControlVelocity > 800)
      ControlVelocity = 800;
    if(ControlVelocity < -800)
      ControlVelocity = -800;  
  }
  else
  {
    if(ControlVelocity > 1200)
      ControlVelocity = 1200;
    if(ControlVelocity < -1200)
      ControlVelocity = -1200;  
  }
		 
	
	
  if(Stupid_Normal == 1 && Avoid_Collision_En == 1 && step == 11 )
  {
    if(ControlVelocity > 250)
      ControlVelocity = 250;
    if(ControlVelocity < -250)
      ControlVelocity = -250;
  }
	
  if(yellow_flag == 1 && Avoid_Collision_En == 1 && step == 11)
  {
    if(ControlVelocity > 400)
      ControlVelocity = 400;
    if(ControlVelocity < -400)
      ControlVelocity = -400;
  }
	

	
  return ControlVelocity/1000;
}






float Angle_FeedBack_Control(float A_Current, float A_Target)
{
  float Bias, ControlVelocity; 
  static float Last_Bias,Integral_Bias;
	
  if(A_Target >= 120.0f)
  {
    if(A_Current <= -90.0f)
    {
      Bias =  A_Target - 180 - (180 + A_Current);
    }
    else
    {
      Bias = A_Target - A_Current ;
    }
  }
  else if(A_Target <= -120.0f)
  {
    if(A_Current >= 90.0f)
    {
      Bias = 180 + A_Target + (180 - A_Current);
    }
    else
    {
      Bias = A_Target - A_Current ;
    }
  }
  else
  {
    Bias = A_Target - A_Current ;
  }
	


  if(fabs(Bias) < 2)
  {
    PID_Finish_Flag = 1;
    ControlVelocity=0; 	
  }
  else 
  {
    PID_Finish_Flag = 0;
    Integral_Bias += Bias; 
    if(Integral_Bias> 200)
      Integral_Bias= 200;	//积分限幅
    if(Integral_Bias<-200)
      Integral_Bias=-200;	
	
    ControlVelocity=Angle_KP*Bias + Angle_KI*Integral_Bias + Angle_KD*(Bias - Last_Bias); //位置式PID计算
		
    Last_Bias = Bias;
  }

  if(ControlVelocity > 2000)
    ControlVelocity = 2000;
  if(ControlVelocity < -2000)
    ControlVelocity = -2000;
	
  return ControlVelocity/1000;
}

















//PWM消除函数
//将全部的diff > 8.8f改为1，默认水平面
void auto_pwm_clear(void)
{

  //PWM消除检测
  if( MOTOR_A.Target !=0.0f || MOTOR_B.Target != 0.0f || MOTOR_C.Target != 0.0f || MOTOR_D.Target != 0.0f )
  {
    start_check_flag = 1;//标记需要清空PWM
    wait_clear_times = 0;//复位清空计时
    start_clear = 0;     //复位清除标志
  }
  else //当目标速度由非0变0时，开始计时 50ms ,清空pwm
  {
    if( start_check_flag==1 )
    {
      wait_clear_times++;
      if( wait_clear_times >= 5 )
      {
        start_clear = 1;
        clear_state = 0;//开启清除pwm
        start_check_flag = 0;
      }
    }
    else
    {
      wait_clear_times = 0;
    }
  }


}











/**************************************************************************
Function: The inverse kinematics solution is used to calculate the target speed of each wheel according to the target speed of three axes
Input   : X and Y, Z axis direction of the target movement speed
Output  : none
函数功能：运动学逆解，根据三轴目标速度计算各车轮目标转速
入口参数：X和Y、Z轴方向的目标运动速度
返回  值：无
**************************************************************************/
void Drive_Motor(float Vx,float Vz)
{
  float amplitude=3.5; //Wheel target speed limit //车轮目标速度限幅

  Vx=target_limit_float(Vx,-amplitude,amplitude);
  Vz=target_limit_float(Vz,-amplitude,amplitude);
	


  //Inverse kinematics //运动学逆解
  MOTOR_A.Target   = Vx-Vz*(Wheel_spacing);
  MOTOR_B.Target   = Vx-Vz*(Wheel_spacing);
  MOTOR_C.Target   = Vx+Vz*(Wheel_spacing);
  MOTOR_D.Target   = Vx+Vz*(Wheel_spacing);

  //Wheel (motor) target speed limit //车轮(电机)目标速度限幅
  MOTOR_A.Target=target_limit_float(MOTOR_A.Target,-amplitude,amplitude); 
  MOTOR_B.Target=target_limit_float(MOTOR_B.Target,-amplitude,amplitude); 
  MOTOR_C.Target=target_limit_float(MOTOR_C.Target,-amplitude,amplitude); 
  MOTOR_D.Target=target_limit_float(MOTOR_D.Target,-amplitude,amplitude); 

}








void balance(void)
{
	

	
  Get_Velocity_Form_Encoder();
	
  Drive_Motor(Move_X,Move_Z);
	

  if(P_Control == 1&&V_Control == 1) //速度环位置环串级控制
  {
    MOTOR_A.Target = Position_FeedbackControl_A(MOTOR_A.Position,MOTOR_A.Target_Position);
    MOTOR_B.Target = Position_FeedbackControl_B(MOTOR_B.Position,MOTOR_B.Target_Position);
    MOTOR_C.Target = Position_FeedbackControl_C(MOTOR_C.Position,MOTOR_C.Target_Position);
    MOTOR_D.Target = Position_FeedbackControl_D(MOTOR_D.Position,MOTOR_D.Target_Position);

	 
    //PWM represents the actual wheel speed					 
    //速度闭环控制计算各电机PWM值，PWM代表车轮实际转速
    MOTOR_A.Motor_Pwm=Incremental_PI_A(MOTOR_A.Encoder, MOTOR_A.Target);
    MOTOR_C.Motor_Pwm=Incremental_PI_C(MOTOR_C.Encoder, MOTOR_C.Target);
  }
  else if(P_Control == 0&&V_Control ==1)//速度环单环控制
  {
    MOTOR_A.Motor_Pwm = Incremental_PI_A(MOTOR_A.Encoder, MOTOR_A.Target);
    MOTOR_C.Motor_Pwm = Incremental_PI_C(MOTOR_C.Encoder, MOTOR_C.Target);
  }  

  Limit_Pwm(16700);

  //检测是否需要清除PWM并自动执行清理
  auto_pwm_clear();

  Set_Pwm( MOTOR_A.Motor_Pwm, -MOTOR_B.Motor_Pwm, -MOTOR_C.Motor_Pwm, MOTOR_D.Motor_Pwm);  //四驱车 
	
  //	      printf("samples:%f, %f, %f, %f, %f, %f\n",MOTOR_A.Encoder , MOTOR_C.Encoder, MOTOR_D.Encoder,MOTOR_A.Motor_Pwm,MOTOR_C.Motor_Pwm);
		
}


void oled_show_test()
{
  //			OLED_ShowString(0,10,"A");
  //				if( MOTOR_A.Target<0)	OLED_ShowString(15,10,"-"),
  //															OLED_ShowNumber(20,10,-MOTOR_A.Motor_Pwm,5,12);
  //				else                 	OLED_ShowString(15,10,"+"),
  //															OLED_ShowNumber(20,10, MOTOR_A.Motor_Pwm,5,12); 
  //				
  //				if( MOTOR_A.Encoder<0)OLED_ShowString(60,10,"-"),
  //															OLED_ShowNumber(75,10,-MOTOR_A.Encoder*1000,5,12);
  //				else                 	OLED_ShowString(60,10,"+"),
  //															OLED_ShowNumber(75,10, MOTOR_A.Encoder*1000,5,12);
  //				
  //				
  //				
  //				OLED_ShowString(0,20,"B");		
  //				if( MOTOR_B.Target<0)	OLED_ShowString(15,20,"-"),
  //															OLED_ShowNumber(20,20,-MOTOR_B.Motor_Pwm,5,12);
  //				else                 	OLED_ShowString(15,20,"+"),
  //															OLED_ShowNumber(20,20, MOTOR_B.Motor_Pwm,5,12); 
  //				
  //				if( MOTOR_B.Encoder<0)OLED_ShowString(60,20,"-"),
  //															OLED_ShowNumber(75,20,-MOTOR_B.Encoder*1000,5,12);
  //				else                 	OLED_ShowString(60,20,"+"),
  //															OLED_ShowNumber(75,20, MOTOR_B.Encoder*1000,5,12);
  //				
  //				
  //				OLED_ShowString(0,30,"C");
  //				if( MOTOR_C.Target<0)	OLED_ShowString(15,30,"-"),
  //															OLED_ShowNumber(20,30,- MOTOR_C.Motor_Pwm,5,12);
  //				else                 	OLED_ShowString(15,30,"+"),
  //															OLED_ShowNumber(20,30,  MOTOR_C.Motor_Pwm,5,12); 
  //					
  //				if( MOTOR_C.Encoder<0)OLED_ShowString(60,30,"-"),
  //															OLED_ShowNumber(75,30,-MOTOR_C.Encoder*1000,5,12);
  //				else                 	OLED_ShowString(60,30,"+"),
  //															OLED_ShowNumber(75,30, MOTOR_C.Encoder*1000,5,12);
  //				
  //				
  //				OLED_ShowString(0,40,"D");
  //					if( MOTOR_D.Target<0)	OLED_ShowString(15,40,"-"),
  //																OLED_ShowNumber(20,40,- MOTOR_D.Motor_Pwm,5,12);
  //					else                 	OLED_ShowString(15,40,"+"),
  //																OLED_ShowNumber(20,40,  MOTOR_D.Motor_Pwm,5,12); 			
  //					if( MOTOR_D.Encoder<0)	OLED_ShowString(60,40,"-"),
  //																OLED_ShowNumber(75,40,-MOTOR_D.Encoder*1000,5,12);
  //					else                 	OLED_ShowString(60,40,"+"),
  //																OLED_ShowNumber(75,40, MOTOR_D.Encoder*1000,5,12);
  //					
  //					

  if( global_angle < 0)
    OLED_ShowString(0,50,"-"),OLED_ShowNumber(20,50,-global_angle,5,12);
  else
    OLED_ShowString(0,50,"+"),OLED_ShowNumber(20,50, global_angle,5,12);		



  OLED_ShowString(0,10,"X");
  OLED_ShowNumber(20,10,Vision_X_Current,5,12);
  OLED_ShowString(0,20,"Y");
  OLED_ShowNumber(20,20,Vision_Y_Current,5,12);
  OLED_ShowString(0,30,"XS");
  OLED_ShowNumber(20,30,Vision_XS_Current,5,12);
  OLED_ShowString(0,40,"YS");
  OLED_ShowNumber(20,40,Vision_YS_Current,5,12);
			
  OLED_ShowNumber(75,15,Vision_XSs_Current,5,12);
  OLED_ShowNumber(75,25, Vision_YSs_Current,5,12);
			
  OLED_ShowString(80,50,"E");
  OLED_ShowNumber(90,50,Move_Error_Flag,5,12);
  OLED_ShowString(80,40,"S");
  OLED_ShowNumber(90,40,step,5,12);


      
			
  OLED_Refresh_Gram();
}















void Move_Position_mm(int Position)
{
  P_Control = 1;
  V_Control = 1;

  Encoder_Flag = 1;

  Motor_Move_Finish_Flag = 0;
  MOTOR_A.Target_Position = Position;
  MOTOR_B.Target_Position = Position;
  MOTOR_C.Target_Position = Position;
  MOTOR_D.Target_Position = Position;
	
  while(Motor_Move_Finish_Flag != 1)
  {
  }
  Motor_Move_Finish_Flag = 0;
  Encoder_Flag = 0;
}


void Move_Velocity_X_mm(int Velocity)
{
  P_Control = 0;
  V_Control = 1;

	
  Move_X = Velocity/1000.0;
	 
}


void Move_Velocity_Z_Rad(float Velocity)
{
  P_Control = 0;
  V_Control = 1;

	
  Move_Z = Velocity;
	 
}




void Next_Ball(void)
{
	
  Zigzag_Flag = 0;  
	
  if(RED == 1)
  {
    if(red_flag == 1)           //决定下次抓球的颜色
    {
      red = 5;
    }
    else if(yellow_flag == 1)
    {
      yellow = 5;
    }
    else if(black_flag == 1)
    {
      black = 5;
    }
  }
  else if(BLUE == 1)
  {
    if(blue_flag == 1)           //决定下次抓球的颜色
    {
      blue = 5;
    }
    else if(yellow_flag == 1)
    {
      yellow = 5;
    }
    else if(black_flag == 1)
    {
      black = 5;
    }
  }
}



void With_Next_Ball(void)
{
  if(red_flag == 1)
  {
    usart4_send(0x03);
  }
  else if(black_flag == 1)
  {
    usart4_send(0x02);
  }
  else if(blue_flag == 1)
  {
    usart4_send(0x04);
  }
  else if(yellow_flag == 1)
  {
    usart4_send(0x01);
  }
}









void Ball_select(void)
{
  uint8_t Normal_Count = 4;
  uint8_t Yellow_Count = 4;
  uint8_t Black_Count = 4;
	
  if(RED == 1)
  {
    if(red_flag == 1)           //决定下次抓球的颜色
    {
      red++;
      red_flag = 0;
    }
    else if(yellow_flag == 1)
    {
      yellow++;
      yellow_flag = 0;
    }
    else if(black_flag == 1)
    {
      black++;
				
      if(Double_Confirm_Flag == 1)
      {
        black++;
      }
				
      black_flag = 0;
    }
			
			
			

    if(red < 2)
    {
      red_flag = 1;
      blue_flag = 0;
      black_flag = 0;
      yellow_flag = 0;
    }
    else if(yellow<Yellow_Count)
    {
      red_flag = 0;
      blue_flag = 0;
      black_flag = 0;
      yellow_flag = 1;
    }
    else if(black<Black_Count)
    {
      red_flag = 0;
      blue_flag = 0;
      black_flag = 1;
      yellow_flag = 0;
    }
    else if(red < Normal_Count)
    {
      red_flag = 1;
      blue_flag = 0;
      black_flag = 0;
      yellow_flag = 0;
    }
    else
    {
      red = 0,black = 0,yellow = 0;
      red_flag = 0;
      blue_flag = 0;
      black_flag = 1;
      yellow_flag = 0;
    }
  }
	
  else if(BLUE == 1)
  {
    if(blue_flag == 1)           //决定下次抓球的颜色
    {
      blue++;
      blue_flag = 0;
    }
    else if(yellow_flag == 1)
    {
      yellow++;
      yellow_flag = 0;
    }
    else if(black_flag == 1)
    {
      black++;
				
      if(Double_Confirm_Flag == 1)
      {
        black++;
      }
				
      black_flag = 0;
    }
			
			
    if(blue < 2)
    {
      red_flag = 0;
      blue_flag = 1;
      black_flag = 0;
      yellow_flag = 0;			
    }
    else if(yellow<Yellow_Count)
    {
      red_flag = 0;
      blue_flag = 0;
      black_flag = 0;
      yellow_flag = 1;
    }
    else if(black<Black_Count)
    {
      red_flag = 0;
      blue_flag = 0;
      black_flag = 1;
      yellow_flag = 0;			
    }
    else if(blue < Normal_Count)
    {
      red_flag = 0;
      blue_flag = 1;
      black_flag = 0;
      yellow_flag = 0;			
    }
    else 
    {
      blue = 0,black = 0,yellow = 0;
      red_flag = 0;
      blue_flag = 0;
      black_flag = 1;
      yellow_flag = 0;
    }
  }

  //  usart4_send(0x06);
	
  Double_Confirm_Flag = 0;
  Double_Get_Flag = 0;
  Double_Catch_Flag = 0;
	
  Stupid_Normal = 0;
	
  Zigzag_Flag = 0;  
}



void Velocity_Set_Zero(void)
{
  Move_X = 0;
  Move_Z = 0;
	
  while(MOTOR_A.Motor_Pwm != 0 || MOTOR_B.Motor_Pwm != 0 || MOTOR_C.Motor_Pwm != 0 || MOTOR_D.Motor_Pwm != 0)
  {
    start_check_flag = 1;
  }
	
  start_check_flag = 0;
}





void Timer_Count_En(void)
{
  if(Timer_Count == -4)
  {
    Timer_Count = 0;
  }
}

void Timer_Count26_En(void)
{
  if(Timer_Count_2_6 == -4)
  {
    Timer_Count_2_6 = 0;
  }
}

void Timer_Count_Lock_Catch(void)
{
  if(Timer_Count >= Time_Limit_Catch)
  {
    step = 0;
    Move_Error_Flag = 5;
  }
	
  if(Timer_Count_2_6 >= Time_Limit_Catch_All)
  {
    step = 0;
    Move_Error_Flag = 5;
  }
}

void Timer_Count_Lock_Seek(void)
{
  if(Timer_Count >= Time_Limit_Seek)
  {	
		
    if(Stupid_Normal == 0)
    {
      Next_Ball();       
      Ball_select();     
      With_Next_Ball();
    }
		
    Move_Z = 0;
    delay_ms(200);
		
    Timer_Count = -4;
		
    MOTOR_A.Position = 0;
    MOTOR_B.Position = 0;
    MOTOR_C.Position = 0;
    MOTOR_D.Position = 0;
  }
}


void Timer_Count_Lock_Save(void)
{
  if(Timer_Count >= Time_Limit_Save)   //前往安全区超时则倒一下车后重新找安全区
  {
    Velocity_Set_Zero();
    Move_X = -1.5;
    delay_ms(500);
    Velocity_Set_Zero();
		
    MOTOR_A.Position = 0;
    MOTOR_B.Position = 0;
    MOTOR_C.Position = 0;
    MOTOR_D.Position = 0;
    Encoder_Flag = 0;
    Timer_Count  =-4;
		
    step = 10;
  }
	
}

//void Dead_Zone_Judge(void)
//{
//	if(-150 <= global_angle && global_angle <= -30)
//	{
//		if(Vision_YS_Current >= 290 && Vision_Y_Current <= Vision_YS_Current && Vision_XS_Current >= 150 && Vision_XS_Current <= 700)
//		{
//			Move_X = -3;
//			delay_ms(400);
//			step = 0;
//			Move_Error_Flag = 4;
//			Zigzag_Flag  = 1;
//		}
//	}
//	else if(30 <= global_angle && global_angle <= 150)
//	{
//		if(Vision_YSs_Current >= 290 && Vision_Y_Current <= Vision_YSs_Current && Vision_XSs_Current >= 150 && Vision_XSs_Current <= 700)
//		{
//			Move_X = -3;
//			delay_ms(400);
//			step = 0;
//			Move_Error_Flag = 4;
//			Zigzag_Flag = 1;
//		}
//	}

//}



void Dead_Zone_Judge(void)
{
  if(yellow_flag == 1 || black_flag == 1)
  {
    if(-90 <= global_angle && global_angle <= -30)
    {
      if(Vision_YS_Current >= 290 && Vision_Y_Current <= Vision_YS_Current && Vision_XS_Current >= 150 && Vision_XS_Current <= 700 && Vision_X_Current < Vision_XS_Current && Vision_Y_Current <= 180)
      {
        Velocity_Set_Zero();
        Move_X = -1;
        delay_ms(500);
        step = 0;
        Move_Error_Flag = 4;
        Zigzag_Flag  = 1;
      }
    }
    else if(-150 <= global_angle && global_angle <= -90)
    {
      if(Vision_YS_Current >= 290 && Vision_Y_Current <= Vision_YS_Current && Vision_XS_Current >= 150 && Vision_XS_Current <= 700 && Vision_X_Current > Vision_XS_Current && Vision_Y_Current <= 180)
      {
        Velocity_Set_Zero();
        Move_X = -1;
        delay_ms(500);
        step = 0;
        Move_Error_Flag = 4;
        Zigzag_Flag  = 1;
      }
    }
    else if(30 <= global_angle && global_angle <= 90)
    {
      if(Vision_YSs_Current >= 290 && Vision_Y_Current <= Vision_YSs_Current && Vision_XSs_Current >= 150 && Vision_XSs_Current <= 700 && Vision_X_Current > Vision_XSs_Current && Vision_Y_Current <= 180)
      {
        Velocity_Set_Zero();
        Move_X = -1;
        delay_ms(500);
        step = 0;
        Move_Error_Flag = 4;
        Zigzag_Flag = 1;
      }
    }
    else if(90 <= global_angle && global_angle <= 150)
    {
      if(Vision_YSs_Current >= 290 && Vision_Y_Current <= Vision_YSs_Current && Vision_XSs_Current >= 150 && Vision_XSs_Current <= 700 && Vision_X_Current < Vision_XSs_Current && Vision_Y_Current <= 180)
      {
        Velocity_Set_Zero();
        Move_X = -1;
        delay_ms(500);
        step = 0;
        Move_Error_Flag = 4;
        Zigzag_Flag = 1;
      }
    }
  }
  else
  {
    if(-90 <= global_angle && global_angle <= -20)
    {
      if(Vision_YS_Current >= 290 && Vision_Y_Current <= Vision_YS_Current && Vision_XS_Current >= 150 && Vision_XS_Current <= 700 && Vision_X_Current < Vision_XS_Current && Vision_Y_Current <= 180)
      {
        Velocity_Set_Zero();
        Move_X = -1;
        delay_ms(500);
        step = 0;
        Move_Error_Flag = 4;
        Zigzag_Flag  = 1;
      }
    }
    else if(-160 <= global_angle && global_angle <= -90)
    {
      if(Vision_YS_Current >= 290 && Vision_Y_Current <= Vision_YS_Current && Vision_XS_Current >= 150 && Vision_XS_Current <= 700 && Vision_X_Current > Vision_XS_Current && Vision_Y_Current <= 180)
      {
        Velocity_Set_Zero();
        Move_X = -1;
        delay_ms(500);
        step = 0;
        Move_Error_Flag = 4;
        Zigzag_Flag  = 1;
      }
    }
    else if(20 <= global_angle && global_angle <= 90)
    {
      if(Vision_YSs_Current >= 290 && Vision_Y_Current <= Vision_YSs_Current && Vision_XSs_Current >= 150 && Vision_XSs_Current <= 700 && Vision_X_Current > Vision_XSs_Current && Vision_Y_Current <= 180)
      {
        Velocity_Set_Zero();
        Move_X = -1;
        delay_ms(500);
        step = 0;
        Move_Error_Flag = 4;
        Zigzag_Flag = 1;
      }
    }
    else if(90 <= global_angle && global_angle <= 160)
    {
      if(Vision_YSs_Current >= 290 && Vision_Y_Current <= Vision_YSs_Current && Vision_XSs_Current >= 150 && Vision_XSs_Current <= 700 && Vision_X_Current < Vision_XSs_Current && Vision_Y_Current <= 180)
      {
        Velocity_Set_Zero();
        Move_X = -1;
        delay_ms(500);
        step = 0;
        Move_Error_Flag = 4;
        Zigzag_Flag = 1;
      }
    }
  }
	

}





void BackWard_Check(void)
{
  if( (fabs( fabs(global_angle) - 0 ) <= 30) )
  {
    step = 30;
  }
  else if( (fabs( fabs(global_angle) - 180 ) <= 30) )
  {
    step = 31;
  }
  else
  {
    step = 0;
  }
}






void Before_Seek_Ball(void)
{
  if(Vision_X_Current >= 250 && Vision_X_Current <= 550 && Vision_Y_Current >= 150 )
  {
    Seek_Type = 1;
  }
  else 
  {
    Seek_Type = 0;
  }
}




void Before_Dead_Zone_Catch(void)
{
  if(global_angle <= 0)  //己方安全区死区
  {
    if(Vision_X_Current <= Vision_XS_Current)  //左死区
    {
      target_angle = 30.0f;
    }
    else                                       //右死区
    {
      target_angle = 150.0f;
    }
  }
  else
  {
    if(Vision_X_Current <= Vision_XSs_Current)  //左死区
    {
      target_angle = -150.0f;
    }
    else                                       //右死区
    {
      target_angle = -30.0f;
    }
  }
}




void Classic_Move_Auto(void)
{ 

  if(Auto_ON_Flag == 1)
  {
		
    switch (step) 
    {
      // 按 Move_Error_Flag 处理异常并准备重新搜索。
      case 0:
        Velocity_Set_Zero();
		
        Timer_Count = -4; 
        Timer_Count_2_6 = -4;
		
        Encoder_Flag = 0;  //关闭编码器
			
		
        //ERROR = 0 正常；  1 抓球一半找不到球;  2 有杂球 ;  3：预留  4 zigzag； 5 程序卡死；6 两个黑球  7 抓球后未检测到球 和 初始抓球   
        if(Move_Error_Flag == 0) //暂时不管怎么样都进入
        {
          step = 2; //直接原地找球
        }
        else if(Move_Error_Flag == 1)//抓球的一半丢失了球      
        {
          Arm_Open();
          TIM_Cmd(TIM8, ENABLE);
          BallPusher_Lowest();
          Move_X = -0.7;
          delay_ms(500);
          Velocity_Set_Zero();
				
          if(Double_Get_Flag == 1)   //抓两个黑球时
          {
            step = 10;
          }
          else if(Stupid_Normal == 1)  //初始抓球时
          {
            step = 2;
          }
          else                   //正常抓球时
          {
            Next_Ball();
            Ball_select();
            With_Next_Ball();
					
            step = 2;
          }
        }
        else if(Move_Error_Flag == 2)  //有杂球 ， 撞一下重新抓
        {
          Arm_Open_Totally();
          delay_ms(100);
          Move_X = -0.4;
          delay_ms(500);
          Arm_Close();
          delay_ms(100);
          Move_X = 0.7;
          delay_ms(750);
          Velocity_Set_Zero();
				
          step = 2;
          Move_Error_Flag = 1;  
        }
        else if(Move_Error_Flag == 4)    //zigzag
        {
          Before_Dead_Zone_Catch();   //设定目标角度
				
          step = 1;
          Move_Error_Flag = 0;        
        }
        else if(Move_Error_Flag == 5)    //抓球超时 后退一下重新找
        {
          Move_X = -1;
          delay_ms(500);
          Velocity_Set_Zero();
				
          if(Double_Get_Flag == 1)
          {
            step = 10;
            Move_Error_Flag = 1;
          }
          else if(Stupid_Normal == 1)  //初始抓球时
          {
            step = 2;
            Move_Error_Flag = 1;
          }
          else
          {
            Next_Ball();
            Ball_select();
            With_Next_Ball();
					
            step = 2;
            Move_Error_Flag = 1;
          }
        }
        else if(Move_Error_Flag == 6)    //两个黑球  
        {
          Double_Get_Flag = 1;
          Double_Catch_Flag = 0;
          step = 2;
          Move_Error_Flag = 0;
        }
        else if(Move_Error_Flag == 7)   //爪子闭合后没找到球
        { 
          step = 2;
          Move_Error_Flag = 1;
        }
        else
        {
          step = 2;
          Move_Error_Flag = 1;
        }
			
        Before_Seek_Ball();
			
        MOTOR_A.Position = 0;
        MOTOR_B.Position = 0;
        MOTOR_C.Position = 0;
        MOTOR_D.Position = 0;
        Left_Position	= 0;
        Right_Position	= 0;	
			
        break;

      // 用 global_angle 调整航向并前进绕开死区。
      case 1:
			
        if( HWT101_Copy == 1 )
        {
          Move_X = 0;
          Move_Z = Angle_FeedBack_Control(global_angle,target_angle);	
				
          if(PID_Finish_Flag == 1)
          {
            Velocity_Set_Zero();  //先停稳，再前进一段距离
					
            Move_X = 1;
            delay_ms(700);
					
					
            Velocity_Set_Zero();
					
            Temp_Angle = global_angle;
					
            MOTOR_A.Position = 0;
            MOTOR_B.Position = 0;
            MOTOR_C.Position = 0;
            MOTOR_D.Position = 0;
					
            step = 2;             //开始正常找球
            Before_Seek_Ball();
					
          }
				
          HWT101_Copy = 0;
        }
        break;
			
        //case2 - case6,抓球的完整流程
			
      // 用 Vision_X_Current 旋转搜索并对准目标。
      case 2:                       
			
        Timer_Count_En();
		
        Seek_Ball = 1;
        Seek_Save = 0;
        Vision_X_Target = 420;
		
		
        if(Vision_Copy == 1)
        {
          Move_Z = SeekTarget_FeedbackControl(Vision_X_Current,Vision_X_Target,Seek_Type);
				
          if(PID_Finish_Flag == 1) //PID运算结束，开始下一步
          {
            TIM_Cmd(TIM8, ENABLE);
						
            BallPusher_Lowest();
            delay_ms(200);
            Arm_Close();

            Velocity_Set_Zero();
						
						
            MOTOR_A.Position = 0;
            MOTOR_B.Position = 0;
            MOTOR_C.Position = 0;
            MOTOR_D.Position = 0;
            Encoder_Flag = 1;
						
            step = 3;            //开始前进抓球
						
            Timer_Count_2_6 = -4;
            Timer_Count = -4;
						
          }
					
					
          Vision_Copy = 0;
        }
			
			
        Timer_Count_Lock_Seek();   //找的时间过长了就找下一个（第一个除外）
			
        if(fabs(MOTOR_A.Position) >= 730 && fabs(MOTOR_C.Position) >= 730)  //转一圈找不到球就抓下一个（第一个除外）
        {
          if(Double_Get_Flag == 1)
          {
            step = 10;
          }
          else if(Stupid_Normal == 1)
          {
            step = 2;
          }
          else
          {
            Next_Ball();       
            Ball_select();     
            With_Next_Ball();
          }
				
          Move_Z = 0;
          delay_ms(200);
				
          MOTOR_A.Position = 0;
          MOTOR_B.Position = 0;
          MOTOR_C.Position = 0;
          MOTOR_D.Position = 0;
        }
        else
        {
          Encoder_Flag = 1;
        }
			
			
			
		
        break;
		 
      // 用 Vision_X_Current、Vision_Y_Current 边对准边靠近目标。
      case 3:                       
			
        Timer_Count_En();
        Timer_Count26_En();
		
        Vision_Y_Target = 260;
			
        if(Vision_Copy == 1)
        {
          //				if(Vision_Y_Current >= 185)
          //				{
          //					Arm_Open();
          //				}

          Move_Z = SeekTarget_FeedbackControl_Get(Vision_X_Current,420);		
				
          if(fabs(Move_Z) <=0.3)
          {
            Move_X = GetTarget_FeedbackControl(Vision_Y_Current,Vision_Y_Target);
          }
          else
          {
            Move_X = GetTarget_FeedbackControl(Vision_Y_Current,Vision_Y_Target);
            Move_X = Move_X*(1 - fabs(Move_Z))/0.7;
          }
					
					
          if(PID_Finish_Flag == 1) //PID运算结束，开始下一步,且无卡死
          {
            Timer_Count = -4;
            step = 4;            //进入判断
          }
          else if(Zigzag_Flag == 0 && DeadZone_Catch_En == 1)
          {
            Dead_Zone_Judge();
          }
				
				
				
          Vision_Copy = 0;
				
        }
			
        Timer_Count_Lock_Catch();
			
        break;
		
			
			
      // 根据目标横向偏差选择二次对准或直接进入慢速收拢。
      case 4:      

		    
        if( int_abs(Vision_X_Current - 425) >= 55 )
        {
          Arm_Mid();
          step = 5;
					
          if(int_abs(Vision_X_Current - 425) >= 90)
          {
            Velocity_Set_Zero();
          }
          else
          {
            Move_X = 0;
          }
					
          Before_Seek_Ball();
        }
        else
        {
          step = 6;
          Arm_Mid();
        }
				
        if(Stupid_Normal == 1)
        {
          Arm_Mid_First();
        }
        else if(yellow_flag == 1)
        {
          Arm_Yellow_Mid();
        }
				
				
        break;
				
				
		
      // 用 Vision_X_Current 近距离调整车体朝向。
      case 5:                      

        Timer_Count_En();
			
        Vision_X_Target = 420;
			
        if(Vision_Copy == 1)
        {
          Move_Z = SeekTarget_FeedbackControl_Close(Vision_X_Current,Vision_X_Target,Seek_Type);
				
          if(PID_Finish_Flag == 1) //PID运算结束，开始下一步
          {
            Velocity_Set_Zero(); //等待PWM完全清零，防止电机不同时启动
            step = 6;            //开始前进抓球
            Timer_Count = -4;
          }
          else if(Zigzag_Flag == 0 && DeadZone_Catch_En == 1)
          {
            Dead_Zone_Judge();
          }
					
          Vision_Copy = 0;
        }
			
        Timer_Count_Lock_Catch();
			
			
        break;
		
			
      // 慢速靠近并闭合收拢机构，记录左右行驶距离。
      case 6:                     
		
        Timer_Count_En();
		
        if(Stupid_Normal == 1)
        {
          Vision_Y_Target = 405;
        }
        else if(black_flag == 1 || yellow_flag == 1)
        {
          Vision_Y_Target = 405;
        }
        else
        {
          Vision_Y_Target = 415;
        }
		  
		
        if(Vision_Copy == 1)
        {
          Move_Z = SeekTarget_FeedbackControl_Get(Vision_X_Current,420);
				
          if(fabs(Move_Z) <=0.3)
          {
            Move_X = GetTarget_FeedbackControl_Close(Vision_Y_Current,Vision_Y_Target);
          }
          else
          {
            Move_X = GetTarget_FeedbackControl_Close(Vision_Y_Current,Vision_Y_Target);
            Move_X = Move_X*(1 - fabs(Move_Z))/0.7;
          }
					
					
          if(PID_Finish_Flag == 1) //PID运算结束，开始下一步
          {
            Velocity_Set_Zero();
						
            Arm_Close();
            delay_ms(400);
						
            if(yellow_flag == 1)
            {
              BallPusher_Low();
              delay_ms(100);
            }
						
						
						
            Left_Position = MOTOR_C.Position;
            Right_Position = MOTOR_A.Position;
								
            Encoder_Flag = 0;         //编码器功能停止并清空数值
            MOTOR_A.Position = 0;
            MOTOR_B.Position = 0;
            MOTOR_C.Position = 0;
            MOTOR_D.Position = 0;
						
            step = 7;
            Timer_Count = -4;
            Timer_Count_2_6 = -4;
						
						
          }
          else if(Zigzag_Flag == 0 && DeadZone_Catch_En == 1)
          {
            Dead_Zone_Judge();
          }
					
          Vision_Copy = 0;
        }
			
			
        Timer_Count_Lock_Catch();
			

			
        break;
			
			
      // 判断收拢结果并选择返回安全区的路线。
      case 7:
        if(Stupid_Normal == 1)   //抓第一个球
        {
          if( (Vision_X_Current <= 510 && Vision_X_Current >= 330 && Vision_Y_Current >= 370 && Vision_Y_Current <= 480) ) //成功抓到球
                                                                                                                          //				if(1)
          {
					
            if( Vision_Finish_Flag == 1 )  
            {
              Move_Error_Flag = 2;  
              step = 0;
            }                                    
            else if(Vision_Finish_Flag == 0)
            {
              if(Double_Get_Flag == 1 && Double_Get_En == 1)
              {
                Double_Confirm_Flag = 1;
              }
						
              if(Move_Error_Flag == 0)  //运动无异常 倒车回出发点
              {
                P_Control = 1;  
                V_Control = 1;
					
                if(fabs(Right_Position - Left_Position) <=120)
                {
                  if(Left_Position >= 1000)
                    Left_Position =1000;		
                  if(Right_Position >= 1000)
                    Right_Position =1000;
								
                  MOTOR_A.Target_Position = -Right_Position;
                  MOTOR_B.Target_Position = -Right_Position;
                  MOTOR_C.Target_Position = -Left_Position;
                  MOTOR_D.Target_Position = -Left_Position;
                  step = 9;           
                }
                else
                {
                  static float temp;
                  temp = Left_Position - Right_Position;
                  MOTOR_A.Target_Position = temp/2;
                  MOTOR_B.Target_Position = temp/2;
                  MOTOR_C.Target_Position = -temp/2;
                  MOTOR_D.Target_Position = -temp/2;
								
                  Left_Position = Left_Position - temp/2;
                  Right_Position = Right_Position + temp/2;
								
                  if(Left_Position >= 1000)
                    Left_Position =1000;		
                  if(Right_Position >= 1000)
                    Right_Position =1000;
                  step = 8;
                }
						
                Motor_Move_Finish_Flag = 0;  
                Encoder_Flag = 1;
						
              }
              else if(Move_Error_Flag == 1)  //运动存在异常，采用定位对方安全区回到我方安全区
              {
                Left_Position = 0;
                Right_Position = 0;
                MOTOR_A.Position = 0;
                MOTOR_B.Position = 0;
                MOTOR_C.Position = 0;
                MOTOR_D.Position = 0;
							
                Temp_Angle = global_angle;
                step = 15;
              }
              else if(Move_Error_Flag == 7)  //初始抓球，直接找安全区
              {
                MOTOR_A.Position = 0;
                MOTOR_B.Position = 0;
                MOTOR_C.Position = 0;
                MOTOR_D.Position = 0;
                Encoder_Flag = 0;
							
                step = 17;
              }
						
            }
          }
          else
          {
            step = 0;
            Move_Error_Flag = 7;
          }
        }				
        else if(yellow_flag == 1 || black_flag == 1)
        {
					
          if( Vision_Finish_Flag == 1 )  //抓黄球 或者 初始抓球 时有杂球，重新抓
          {
            Move_Error_Flag = 2;  
            step = 0;
          }                                    
          else if(Vision_Finish_Flag == 0)
          {
            if(Double_Get_Flag == 1 && Double_Get_En == 1)
            {
              Double_Confirm_Flag = 1;
            }
						
            if(Move_Error_Flag == 0)  //运动无异常 倒车回出发点
            {
              P_Control = 1;  
              V_Control = 1;
					
              if(fabs(Right_Position - Left_Position) <=120)
              {
                if(Left_Position >= 1000)
                  Left_Position =1000;		
                if(Right_Position >= 1000)
                  Right_Position =1000;
								
                MOTOR_A.Target_Position = -Right_Position;
                MOTOR_B.Target_Position = -Right_Position;
                MOTOR_C.Target_Position = -Left_Position;
                MOTOR_D.Target_Position = -Left_Position;
                step = 9;           
              }
              else
              {
                static float temp;
                temp = Left_Position - Right_Position;
                MOTOR_A.Target_Position = temp/2;
                MOTOR_B.Target_Position = temp/2;
                MOTOR_C.Target_Position = -temp/2;
                MOTOR_D.Target_Position = -temp/2;
								
                Left_Position = Left_Position - temp/2;
                Right_Position = Right_Position + temp/2;
								
                if(Left_Position >= 1000)
                  Left_Position =1000;		
                if(Right_Position >= 1000)
                  Right_Position =1000;
                step = 8;
              }
						
              Motor_Move_Finish_Flag = 0;  
              Encoder_Flag = 1;
						
            }
            else if(Move_Error_Flag == 1)  //运动存在异常，采用定位对方安全区回到我方安全区
            {
              Left_Position = 0;
              Right_Position = 0;
              MOTOR_A.Position = 0;
              MOTOR_B.Position = 0;
              MOTOR_C.Position = 0;
              MOTOR_D.Position = 0;
							
              Temp_Angle = global_angle;
              step = 15;
            }
            else if(Move_Error_Flag == 7)  //初始抓球，直接找安全区
            {
              MOTOR_A.Position = 0;
              MOTOR_B.Position = 0;
              MOTOR_C.Position = 0;
              MOTOR_D.Position = 0;
              Encoder_Flag = 0;
							
              step = 17;
            }
						
          }
        }
        else
        {
          if( (Vision_X_Current <= 510 && Vision_X_Current >= 330 && Vision_Y_Current >= 370 && Vision_Y_Current <= 480) ) //成功抓到球
                                                                                                                          //				if(1)
          {
            if( Vision_Finish_Flag == 1 )  //抓黄球 或者 初始抓球 时有杂球，重新抓
            {
              Move_Error_Flag = 2;  
              step = 0;
            }                                    
            else if(Vision_Finish_Flag == 0)
            {
              if(Double_Get_Flag == 1 && Double_Get_En == 1)
              {
                Double_Confirm_Flag = 1;
              }
						
              if(Move_Error_Flag == 0)  //运动无异常 倒车回出发点
              {
                P_Control = 1;  
                V_Control = 1;
					
                if(fabs(Right_Position - Left_Position) <=120)
                {
                  if(Left_Position >= 1000)
                    Left_Position =1000;		
                  if(Right_Position >= 1000)
                    Right_Position =1000;
								
                  MOTOR_A.Target_Position = -Right_Position;
                  MOTOR_B.Target_Position = -Right_Position;
                  MOTOR_C.Target_Position = -Left_Position;
                  MOTOR_D.Target_Position = -Left_Position;
                  step = 9;           
                }
                else
                {
                  static float temp;
                  temp = Left_Position - Right_Position;
                  MOTOR_A.Target_Position = temp/2;
                  MOTOR_B.Target_Position = temp/2;
                  MOTOR_C.Target_Position = -temp/2;
                  MOTOR_D.Target_Position = -temp/2;
								
                  Left_Position = Left_Position - temp/2;
                  Right_Position = Right_Position + temp/2;
								
                  if(Left_Position >= 1000)
                    Left_Position =1000;		
                  if(Right_Position >= 1000)
                    Right_Position =1000;
                  step = 8;
                }
						
                Motor_Move_Finish_Flag = 0;  
                Encoder_Flag = 1;
						
              }
              else if(Move_Error_Flag == 1)  //运动存在异常，采用定位对方安全区回到我方安全区
              {
                Left_Position = 0;
                Right_Position = 0;
                MOTOR_A.Position = 0;
                MOTOR_B.Position = 0;
                MOTOR_C.Position = 0;
                MOTOR_D.Position = 0;
							
                Temp_Angle = global_angle;
                step = 15;
              }
              else if(Move_Error_Flag == 7)  //初始抓球，直接找安全区
              {
                MOTOR_A.Position = 0;
                MOTOR_B.Position = 0;
                MOTOR_C.Position = 0;
                MOTOR_D.Position = 0;
                Encoder_Flag = 0;
							
                step = 17;
              }
						
            }
          }
          else
          {
            step = 0;
            Move_Error_Flag = 7;
          }
        }
			

			

        break;
			
			
        //case8 - case9 位置环回初始点
      // 等待补偿转向完成，再下发倒退里程目标。
      case 8:

        //位置环回到出发点的转向微调
        if(Motor_Move_Finish_Flag == 1)  
        {
          MOTOR_A.Position = 0;
          MOTOR_B.Position = 0;
          MOTOR_C.Position = 0;
          MOTOR_D.Position = 0;
				
          Motor_Move_Finish_Flag = 0;
				
          MOTOR_A.Target_Position = -Right_Position ;
          MOTOR_B.Target_Position = -Right_Position ;
          MOTOR_C.Target_Position = -Left_Position;
          MOTOR_D.Target_Position = -Left_Position;
				
          step = 9;
        }
			
			
        break;	
		
		
      // 等待倒退到位，再开始寻找己方安全区。
      case 9:


        //位置环回到出发点
        if(Motor_Move_Finish_Flag == 1)
        {
          MOTOR_A.Position = 0;
          MOTOR_B.Position = 0;
          MOTOR_C.Position = 0;
          MOTOR_D.Position = 0;
				
          Motor_Move_Finish_Flag = 0;
          Encoder_Flag = 0;
				
          P_Control = 0;
          V_Control = 1;
				
          Temp_Angle = global_angle;
          step = 10;
        }
			
        break;		
			
			
			
        //case10 - case12 当前位置寻找我方
      // 用 Vision_XS_Current 旋转寻找己方安全区。
      case 10:     
			
        if(fabs(MOTOR_A.Position) >= 1500 && fabs(MOTOR_C.Position) >= 1500 )  //一直找不到安全区就抓下一个球
        {
          Velocity_Set_Zero();
				
          if(Stupid_Normal == 0)
          {
            Next_Ball();       
            Ball_select();     
            With_Next_Ball();
          }
				
          MOTOR_A.Position = 0;
          MOTOR_B.Position = 0;
          MOTOR_C.Position = 0;
          MOTOR_D.Position = 0;
          Encoder_Flag = 0;
				
          step = 0;
          Move_Error_Flag = 1;
        }
        else
        {
          Encoder_Flag = 1;
        }  
			
			
        Seek_Ball = 0;
        Seek_Save = 1;
		
        if(Vision_Copy == 1)
        {
          Move_X = 0;
          Move_Z = SeekTarget_FeedbackControl_Save(Vision_XS_Current,420);
				
          if(PID_Finish_Flag == 1) //PID运算结束，开始下一步
          {
            Velocity_Set_Zero();
            step = 11;
            Timer_Count = -4;
						
            Temp_Angle = global_angle;
          }
					
          Vision_Copy = 0;
        }
			
			
			
			
        break;
			
      // 靠近己方安全区，并按目标类型选择推送流程。
      case 11:

        if( Stupid_Normal == 1 || (RED == 1 && red_flag == 1) || (BLUE == 1 && blue_flag == 1) )
        {
          Vision_YS_Target = 200;
        }
        else
        {
          Vision_YS_Target = 210;
        }
			
			
        Timer_Count_En();
		
        if(Vision_Copy == 1)
        {
				
          Move_Z = SeekTarget_FeedbackControl_Save_Get(Vision_XS_Current,420);
          Move_X = GetTarget_FeedbackControl_Save(Vision_YS_Current,Vision_YS_Target);
				
          if(PID_Finish_Flag == 1) //PID运算结束，开始下一步
          {
					
					
					
            if( Stupid_Normal == 1 || (RED == 1 && red_flag == 1) || (BLUE == 1 && blue_flag == 1) )  //抓球
            {
              Velocity_Set_Zero();
              TIM_Cmd(TIM8, ENABLE);
              //						BallPusher_Low();	
              TIM8->CCR4=1850;
              step = 12;            
              Timer_Count = -4;      
            }
            else
            {
              Velocity_Set_Zero();
              TIM_Cmd(TIM8, ENABLE);
              BallPusher_Low();	
						
              delay_ms(800);
						
              Arm_Open();
              step = 19;
            }
					
            Temp_Angle = global_angle;
					
					
            Timer_Count = -4;      
          }
				
          Vision_Copy = 0;

        }
			
        Timer_Count_Lock_Save();
			
			
        break;
			
      // 推送普通目标，选择下一目标后退离安全区。
      case 12:

        if(Timer_Count == -4) 
        {
          Timer_Count = 0; //开启防卡死计时
        }
        Move_X = 0.4;
			
        if(Vision_Flag == 1 || Timer_Count >=60)
        {
          Move_X = 0.4;
          delay_ms(1000);

          Velocity_Set_Zero();
				
          Ball_select();     //切换成下一个球
          With_Next_Ball();
						
          Timer_Count = -4;  //停止计时
          Arm_Open_Totally();
          delay_ms(100);
          Move_X = -1;
          delay_ms(600);
          Velocity_Set_Zero();
				
          MOTOR_A.Position = 0;
          MOTOR_B.Position = 0;
          MOTOR_C.Position = 0;
          MOTOR_D.Position = 0;
          Left_Position	= 0;
          Right_Position	= 0;
				
          Move_Error_Flag = 0;
          Encoder_Flag = 0;
				
          if(BackWard_Check_En == 1)
          {
            BackWard_Check();
          }
          else
          {
            step = 0;
          }
				
        }
        break;
			
			
			


			
			
      // 用 Vision_XSs_Current 旋转寻找对方安全区作为定位参照。
      case 15:    
			
        if(fabs(MOTOR_A.Position) >= 750 && fabs(MOTOR_C.Position) >= 750 )  
        {
          Velocity_Set_Zero();
          step = 10;
				
          MOTOR_A.Position = 0;
          MOTOR_B.Position = 0;
          MOTOR_C.Position = 0;
          MOTOR_D.Position = 0;
          Encoder_Flag = 0;
          Timer_Count = -4;
        }
        else
        {
          Encoder_Flag = 1;
        }
			
			
        if(Vision_Copy == 1)
        {
          Move_X = 0;
          Move_Z = SeekTarget_FeedbackControl_Save(Vision_XSs_Current,420);
				
          if(PID_Finish_Flag == 1) //PID运算结束，开始下一步
          {
            step = 16;            //开始前进抓球
            Timer_Count = -4;
						
            MOTOR_A.Position = 0;
            MOTOR_B.Position = 0;
            MOTOR_C.Position = 0;
            MOTOR_D.Position = 0;
            Encoder_Flag = 0;
						
          }
          Vision_Copy = 0;
        }
			
			
			

			
        break;
		
      // 靠近对方安全区调整位置，再寻找己方安全区。
      case 16:

        Timer_Count_En();
		
        if(Vision_Copy == 1)
        {
          Move_Z = SeekTarget_FeedbackControl_Save_Get(Vision_XSs_Current,420);
          Move_X = GetTarget_FeedbackControl_Save(Vision_YSs_Current,90);

				
          if(PID_Finish_Flag == 1) //PID运算结束，开始下一步
          {
            Velocity_Set_Zero(); //等待PWM完全清零，防止电机不同时启动
            Move_Error_Flag = 0;
						
            Temp_Angle = global_angle;
						
            MOTOR_A.Position = 0;
            MOTOR_B.Position = 0;
            MOTOR_C.Position = 0;
            MOTOR_D.Position = 0;
            Encoder_Flag = 0;
						
            step = 10;  
            Timer_Count = -4;		

            						
          }
          Vision_Copy = 0;
        }
			
        Timer_Count_Lock_Save();
			

			
        break;
			
			
      // 初始抓取后停车，清零返回距离并记录航向。
      case 17:
        //			Move_X = 0.6;
        //			delay_ms(500);
        //			Velocity_Set_Zero();
        //		Move_X = -0.7;
        //		delay_ms(500);
        Velocity_Set_Zero();

			
        Left_Position = 0;
        Right_Position = 0;
        Temp_Angle = global_angle;
		
        step = 18;
        break;
		
      // 复查杂目标，正常时开始寻找己方安全区。
      case 18:
			
        if( Vision_Finish_Flag == 1 )
        {
          Move_Error_Flag = 2;  
          step = 0;
        }
        else
        {
          MOTOR_A.Position = 0;
          MOTOR_B.Position = 0;
          MOTOR_C.Position = 0;
          MOTOR_D.Position = 0;
          Encoder_Flag = 0;
				
          Move_Error_Flag = 0;
          step = 10;
        }
        break;
			
			
			
			
			
      // 慢速前推黑黄目标，执行第一段推送。
      case 19:
			
        Timer_Count_En();
		
        Move_X = 0.1;
        TIM_Cmd(TIM8, DISABLE);   //先给舵机掉电
		
        if( Timer_Count >= 40)   //往前推
        {
          Timer_Count = -4;
          Velocity_Set_Zero();
					
          step = 20;
					
          Arm_Open_Totally();
          if(yellow_flag == 1)
          {
            TIM_Cmd(TIM8, ENABLE);
            BallPusher_High();
          }
        }

        break;
			
      // 慢速后退并重新设置推杆姿态。
      case 20:
		
        Move_X = -0.06;   //极慢速度后退
        delay_ms(3000);

				
        Timer_Count = -4;
        Velocity_Set_Zero();
		
        TIM_Cmd(TIM8, ENABLE);  //舵机上电准备推
        TIM8->CCR4=1850;

        step = 21;
		
        break;
			
      // 再次前推黑黄目标，切换下一目标并后退。
      case 21:
        Timer_Count_En();
		
        Move_X = 0.2;
		
        if( Timer_Count >= 30 )
        {
          Timer_Count = -4;
          Velocity_Set_Zero();
				
          Ball_select();     //切换成下一个球
          With_Next_Ball();
				
          Move_X = -1;
          delay_ms(600);
				
          if(BackWard_Check_En == 1)
          {
            BackWard_Check();
          }
          else
          {
            step = 0;
          }
				
          Move_Error_Flag = 0;
        }
        break;
			
			
			
			
			
      // 顺时针转向后前进，调整下一轮搜索位置。
      case 30:
        Move_Z = 2.5;
        if(global_angle >= 64)
        {
          Velocity_Set_Zero();
          Move_X = 0.8;
          delay_ms(1400);
          Velocity_Set_Zero();
          step = 0;
        }
        break;
			
			
      // 逆时针转向后前进，调整下一轮搜索位置。
      case 31:
        Move_Z = -2.5;
        if(global_angle <= 116)
        {
          Velocity_Set_Zero();
          Move_X = 0.8;
          delay_ms(1400);
          Velocity_Set_Zero();
          step = 0;
        }
        break;
    }
  }
}



void Vision_Up(void)
{
  TIM12->CCR2=1850;//摄像头抬起 	//7.29  1850   2030
}

void Vision_Mid(void)
{
  TIM12->CCR2=1800;//摄像头降下
}


void Vision_Down(void)
{
  TIM12->CCR2=1170;//摄像头降下
}




void Arm_Close(void)
{
  TIM12->CCR1=1930; //Arm_close  1930
}


void Arm_Open(void)
{
  TIM12->CCR1=1200;  //Arm_Open  1300
}

void Arm_Mid(void)
{
  TIM12->CCR1=1650;  //Arm_Open
}

void Arm_Mid_First(void)
{
  TIM12->CCR1=1700;  //Arm_Open  //1700
}

void Arm_Yellow_Mid(void)
{
  TIM12->CCR1=1750;//摄像头降下
}

void Arm_Open_Totally(void)
{
  TIM12->CCR1=1200;  //Arm_Open_t 1000
}


void BallPusher_Low(void)
{
  TIM8->CCR4=2400;             //2400
}


void BallPusher_Lowest(void)
{
  TIM8->CCR4=2700;     //2700
}

void BallPusher_High(void)
{
  TIM8->CCR4=900;    
}

