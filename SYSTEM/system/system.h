#ifndef __SYSTEMM_H
#define __SYSTEMM_H
#include "stdio.h"	
#include "stm32f4xx_conf.h"
#include "sys.h" 
#include "delay.h"
#include "usart.h"
#include "usartx.h"
#include "led.h"
#include "KEY.h"
#include "timer.h"
#include "motor.h"
#include "encoder.h"
#include "oled.h"
#include "move.h"
#include "ICM20948.h"
#include "I2C.h"
#include "MPU6050.h"
#include "HWT101.h"

//The encoder octave depends on the encoder initialization Settings
//编码器倍频数，取决于编码器初始化设置
#define   EncoderMultiples  4
//编码器数据读取频率
#define   CONTROL_FREQUENCY 100
//编码器精度(编码器线数)
#define   EncoderAccuracy 500
//电机减速比
#define   GearRatio 30

//电机(车轮)转1圈对应的编码器数值
// Encoder_precision=EncoderMultiples*EncoderAccuracy*GearRatio;
#define Encoder_precision 60000   


//轮子周长，单位：m
#define Wheel_perimeter 0.3;

#define PI               3.14159265358979f



//编码器结构体
typedef struct  
{
  int A;      
  int B; 
  int C; 
  int D; 
}Encoder;



//Motor speed control related parameters of the structure
//电机速度控制相关参数结构体
typedef struct  
{
  float Encoder;     //Read the real time speed of the motor by encoder //编码器数值，读取电机实时速度  m/s
  float Motor_Pwm;   //Motor PWM value, control the real-time speed of the motor //电机PWM数值，控制电机实时速度
  float Target;      //Control the target speed of the motor //电机目标速度值，控制电机目标速度  m/s
  float Position;
  float Target_Position;

	
}Motor_parameter;







extern Motor_parameter MOTOR_A, MOTOR_B, MOTOR_C, MOTOR_D;
extern Encoder OriginalEncoder;  //编码器原始数据     
extern float Velocity_KP ;
extern float Velocity_KI ;
extern float Position_KP ;
extern float Position_KI ;
extern float Position_KD ;
extern float  Seek_KP_1; 
extern float	Seek_KI_1; 
extern float	Seek_KD_1; 
extern float  Seek_KP_2; 
extern float	Seek_KI_2; 
extern float	Seek_KD_2; 
extern float  Seek_KP_Test; 
extern float	Seek_KI_Test; 
extern float	Seek_KD_Test;
extern float  Seek_C_KP; 
extern float	Seek_C_KI; 
extern float	Seek_C_KD; 
extern float  Seek_G_KP; 
extern float	Seek_G_KI; 
extern float	Seek_G_KD; 
extern float  Seek_S_KP; 
extern float	Seek_S_KI; 
extern float	Seek_S_KD; 
extern float  Get_KP_1; 
extern float	Get_KI_1; 
extern float	Get_KD_1; 
extern float  Get_KP_2; 
extern float	Get_KI_2; 
extern float	Get_KD_2;
extern float  Get_C_KP; 
extern float	Get_C_KI; 
extern float	Get_C_KD; 
extern float  Get_S_KP; 
extern float	Get_S_KI; 
extern float	Get_S_KD; 
extern float  Angle_KP; 
extern float	Angle_KI; 
extern float	Angle_KD;

extern uint8_t P_Control;
extern uint8_t V_Control;

extern float Wheel_spacing; 
extern float Axle_spacing; 
extern float RC_Velocity;
extern float Move_X,Move_Z; 
extern uint8_t Encoder_Flag;
extern uint8_t Motor_Move_Finish_Flag;
extern uint8_t PID_Finish_Flag;
extern int Vision_X_Current,Vision_Y_Current,Vision_X_Target,Vision_Y_Target,Vision_XS_Current,Vision_YS_Current,Vision_XSs_Current,Vision_YSs_Current,Vision_XSs_Target,Vision_XS_Target,Vision_YS_Target;
extern uint8_t Vision_Copy;
extern uint8_t Auto_ON_Flag;
extern uint8_t step,move_num,Vision_Flag,Seek_Ball,Seek_Save,Vision_Finish_Flag;
extern float Angle;
extern uint8_t yellow,red,black,blue,yellow_flag,red_flag,black_flag,blue_flag,RED,BLUE;
extern volatile float global_angle;
extern volatile uint8_t new_data_received;
extern volatile float angular_velocity_y;
extern volatile float angular_velocity_z;
extern float target_angle;
extern uint8_t HWT101_Copy ;
extern uint8_t received_data_packet[11];
extern float Left_Position,Right_Position;
extern uint8_t Move_Error_Flag;
extern uint8_t Double_Get_Flag;
extern uint8_t Double_Catch_Flag;
extern uint8_t Double_Confirm_Flag;
extern uint8_t Double_Get_En;
extern uint8_t Seek_Type;
extern int Timer_Count;
extern int Timer_Count_2_6;
extern uint8_t Zigzag_Flag;
extern uint8_t DeadZone_Catch_En;
extern uint8_t BackWard_Check_En;
extern uint8_t Avoid_Collision_En;
extern float Temp_Angle;
extern uint8_t Stupid_Normal;
extern int16_t flow_x_integral;
extern int16_t flow_y_integral;
extern uint16_t integration_timespan ;
extern uint8_t data_valid ;
extern uint8_t module_version ;
extern uint8_t Flow_Copy;
extern int Distance_X ;
extern int Distance_Y ;
extern float Frame_X ;
extern float Frame_Y ;



#endif


