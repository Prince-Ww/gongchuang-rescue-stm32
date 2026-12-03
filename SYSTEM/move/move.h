#ifndef __MOVE_H
#define __MOVE_H
#include "stdio.h"	
#include "stm32f4xx_conf.h"
#include "sys.h" 
#include "delay.h"
#include "system.h"


void balance(void);
void oled_show_test(void);
void Move_Position_mm(int Position);
void Move_Velocity_X_mm(int Velocity);
void Move_Velocity_Z_Rad(float Velocity);
void Drive_Motor(float Vx,float Vz);
void Velocity_Set_Zero(void);
void Classic_Move_Auto(void);
float SeekTarget_FeedbackControl(float Current_P,float Target_P,uint8_t S_K);
float SeekTarget_FeedbackControl_Test(float Current_P,float Target_P);
float GetTarget_FeedbackControl(float Current_P,float Target_P);
float SeekTarget_FeedbackControl_Get(float Current_P,float Target_P);
float SeekTarget_FeedbackControl_Close(float Current_P,float Target_P,uint8_t S_K);
float SeekTarget_FeedbackControl_Save(float Current_P,float Target_P);
float SeekTarget_FeedbackControl_Save_Get(float Current_P,float Target_P);
float GetTarget_FeedbackControl_Close(float Current_P,float Target_P);
float GetTarget_FeedbackControl_Save(float Current_P,float Target_P);
float Angle_FeedBack_Control(float A_Current, float A_Target);
void With_Next_Ball(void);
void Before_Seek_Ball(void);


void Vision_Up(void);
void Vision_Down(void);
void Vision_Mid(void);

void Arm_Open(void);
void Arm_Close(void);
void Arm_Mid(void);
void Arm_Mid_First(void);
void Arm_Yellow_Mid(void);
void Arm_Open_Totally(void);

void BallPusher_Low(void);
void BallPusher_Lowest(void);
void BallPusher_High(void);





void Next_Ball(void);
void Ball_select(void);





#endif


