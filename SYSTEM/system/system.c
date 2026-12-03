#include "stm32f4xx.h"                  // Device header
#include "system.h"





//Half wheel track, unit: m
//半轮距，用于差速运动解算，单位：m
float Wheel_spacing = 0.17/2;  // 差速解算使用的半轮距，单位 m



//电机状态与编码器数据
Motor_parameter MOTOR_A,MOTOR_B,MOTOR_C,MOTOR_D;  // 四路电机状态（轮速、PWM、目标及位置）；当前闭环使用 A、C

Encoder OriginalEncoder;    // 四路编码器本周期的原始脉冲计数


float Velocity_KP = 300;  // 电机速度环 P（比例）
float Velocity_KI = 300;  // 电机速度环 I（积分）
float Position_KP = 2;   // 电机里程位置环 P
float	Position_KI = 0.002;   // 电机里程位置环 I
float	Position_KD = 10;   // 电机里程位置环 D（微分）

float Seek_KP_Test = 11;   // 测试用转向 P（当前未调用）
float	Seek_KI_Test = 0;   // 测试用转向 I（当前未调用）
float	Seek_KD_Test = 75;   // 测试用转向 D（当前未调用）

float Seek_KP_1 = 10;   // 近距离搜索目标的转向 P
float	Seek_KI_1 = 0;   // 近距离搜索目标的转向 I
float	Seek_KD_1 = 55;   // 近距离搜索目标的转向 D

float Seek_KP_2 = 8;     // 远距离搜索目标的转向 P
float	Seek_KI_2 = 0;   // 远距离搜索目标的转向 I
float	Seek_KD_2 = 60;   // 远距离搜索目标的转向 D

float Seek_C_KP = 10;   // 靠近目标后的转向调整 P
float	Seek_C_KI = 0;   // 靠近目标后的转向调整 I
float	Seek_C_KD = 55;  // 靠近目标后的转向调整 D

float Seek_G_KP = 8;   // 行进中微调对准方向的 P
float	Seek_G_KI = 0;   // 行进中微调对准方向的 I
float	Seek_G_KD = 40;  // 行进中微调对准方向的 D

float Seek_S_KP = 11;   // 搜索安全区的转向 P
float	Seek_S_KI = 0;   // 搜索安全区的转向 I
float	Seek_S_KD = 65;  // 搜索安全区的转向 D

float Get_KP_1 = 4.4;      // 近距离靠近目标的前进 P；原记录：4.4
float	Get_KI_1 = 0;   // 近距离靠近目标的前进 I
float	Get_KD_1 = 15;       // 近距离靠近目标的前进 D；原记录：15

float Get_KP_2 = 5.5;      // 远距离靠近目标的前进 P
float	Get_KI_2 = 0;   // 远距离靠近目标的前进 I
float	Get_KD_2 = 35;       // 远距离靠近目标的前进 D

float Get_C_KP = 5;     // 最后慢速收拢阶段的前进 P；原调参记录：3.5、4
float	Get_C_KI = 0;   // 最后慢速收拢阶段的前进 I
float	Get_C_KD = 15;   // 最后慢速收拢阶段的前进 D

float Get_S_KP = 8;      // 靠近安全区的前进 P；原调参记录：8、9
float	Get_S_KI = 0;   // 靠近安全区的前进 I
float	Get_S_KD = 35;     // 靠近安全区的前进 D；原调参记录：35、30

float Angle_KP = 30;   // 陀螺仪航向控制 P
float	Angle_KI = 0;   // 陀螺仪航向控制 I
float	Angle_KD = 100;  // 陀螺仪航向控制 D

float Left_Position = 0;  // 收拢结束时保存的左侧行驶距离，mm，用于倒退返回
float Right_Position = 0;  // 收拢结束时保存的右侧行驶距离，mm，用于倒退返回

uint8_t P_Control;  // 位置环使能；与 V_Control 同为 1 时执行位置、速度串级控制
uint8_t V_Control;  // 速度环运算使能，1 为使能
uint8_t APP_ON_Flag;  // 预留标志，当前未使用
uint8_t Motor_Move_Finish_Flag;  // 位置环到位标志，由 A 通道进入位置死区时置 1
uint8_t PID_Finish_Flag;  // 当前视觉或航向控制阶段的到位标志
uint8_t Move_Error_Flag = 0;  // 流程处理编号，用于丢目标、杂目标、死区、超时等分支
uint8_t Double_Get_Flag = 0;  // 双黑目标流程分支标志
uint8_t Double_Catch_Flag = 0;  // 双目标视觉屏蔽标志（当前仅清零）
uint8_t Double_Confirm_Flag = 0;  // 双目标确认标志，用于黑色目标的额外计数
uint8_t Double_Get_En = 0;  // 双目标功能使能（主函数当前设为 0）
uint8_t Seek_Type = 0;  // 搜索转向方式：0 为反馈控制，1 为定速转向
uint8_t Zigzag_Flag = 0;  // 死区绕行标志，同时影响搜索转向方向
uint8_t DeadZone_Catch_En = 0;  // 抓取过程中的死区判断使能
uint8_t BackWard_Check_En = 0;  // 退出安全区后的航向检查使能
uint8_t Avoid_Collision_En = 0;  // 靠近安全区时的降速功能使能



//视觉目标与安全区坐标（像素），以及流程同步标志
int Vision_X_Current;  // 当前目标的图像 X 坐标，像素
int Vision_Y_Current;  // 当前目标的图像 Y 坐标，像素
int Vision_XS_Current;  // 己方安全区的图像 X 坐标，像素
int Vision_YS_Current;  // 己方安全区的图像 Y 坐标，像素
int Vision_XSs_Current;  // 对方安全区的图像 X 坐标，像素
int Vision_YSs_Current;  // 对方安全区的图像 Y 坐标，像素
int Vision_X_Target;  // 搜索目标时的期望 X 坐标，像素
int Vision_Y_Target;  // 靠近目标时的期望 Y 坐标，按阶段设置，像素
int Vision_XS_Target;  // 己方安全区期望 X 坐标（当前未使用）
int Vision_YS_Target;  // 靠近己方安全区时的期望 Y 坐标，像素
int Vision_XSs_Target;  // 对方安全区期望 X 坐标（当前未使用）

int Save_Place;  // 预留变量，当前未使用
uint8_t Vision_Copy = 0;  // 视觉数据待处理标志：串口置 1，控制处理后清 0
uint8_t Encoder_Flag = 0;  // 里程累计开关：1 累计位置，0 清零位置；轮速仍正常读取
uint8_t Auto_ON_Flag;   // 自动比赛流程使能：为 1 时执行 Classic_Move_Auto 状态机
int Timer_Count = 0;  // 通用流程计时，100 ms/次，负数停止计数
int Timer_Count_2_6 = 0;  // 靠近及收拢阶段的总计时，100 ms/次，负数停止计数



//Default speed of remote control car, unit: mm/s
//遥控小车的默认速度，单位：mm/s
float RC_Velocity=300;  // 预留遥控默认速度，mm/s（当前未使用）

//Vehicle target forward and angular velocity
//车体目标速度：X 为前进，Z 为转向
float Move_X, Move_Z;    // Move_X 为前进线速度（m/s）；Move_Z 为转向角速度（rad/s），顺时针为正



uint8_t step;  // 自动比赛状态机的步骤编号
uint8_t Vision_Flag;  // 视觉反馈标志，为 1 时触发普通目标推送收尾
uint8_t Vision_Finish_Flag;  // 杂目标视觉标志，为 1 时触发重新收拢处理
uint8_t Seek_Ball;  // 搜索目标阶段标志（当前仅写入，未读取）
uint8_t Seek_Save;  // 搜索安全区阶段标志（当前仅写入，未读取）
float Angle;  // 旧 MPU6050 累计航向角，单位度；当前主流程未使用
// yellow/red/black/blue：各颜色处理计数，兼作跳过标记。
// *_flag：本轮选中的目标颜色；RED/BLUE：己方阵营选择。
uint8_t yellow,red,black,blue,yellow_flag,red_flag,black_flag,blue_flag,RED,BLUE;  // 颜色处理计数、目标颜色选择标志及红蓝阵营标志，见上方说明
uint8_t Stupid_Yellow = 0;  // 预留标志，当前未使用
uint8_t Stupid_Normal = 0;  // 首次普通目标流程标志，推送完成后清零


//HWT101 航向与角速度数据
float Temp_Angle = 0.0;  // 阶段切换时保存的航向角，单位度，用于选择搜索方向
volatile float global_angle = 0.0;  // HWT101 当前航向角，单位度，范围约 -180 至 180
volatile float angular_velocity_y = 0.0;  // HWT101 的 Y 轴角速度，度/s（当前仅接收）
volatile float angular_velocity_z = 0.0;  // HWT101 的 Z 轴角速度，度/s（当前仅接收）
volatile uint8_t new_data_received = 0;  // 陀螺仪数据接收标志（当前仅置 1，未读取）
uint8_t received_data_packet[11] = {0};  // 预留 11 字节接收缓冲区（当前未使用）
float target_angle = 0;  // 航向控制的目标角度，单位度
uint8_t HWT101_Copy = 0;  // 航向数据待处理标志：新角度置 1，控制处理后清 0


//光流接收数据（原始量，尚未接入运动控制）
int16_t flow_x_integral = 0;  // 光流帧 X 原始增量，供 Distance_X 累计
int16_t flow_y_integral = 0;  // 光流帧 Y 原始增量（当前仅接收）
uint16_t integration_timespan = 0;  // 光流帧的积分时间字段（当前仅接收）
uint8_t data_valid = 0;  // 光流有效性字段，0xF5 为有效数据标记
uint8_t module_version = 0;  // 光流模块版本字段（当前仅接收）
uint8_t Flow_Copy = 0;  // 有效 X 增量接收标志（当前仅置 1，未读取）
int Distance_X = 0;  // 光流 X 原始增量累计值，尚未接入运动控制
int Distance_Y = 0;  // 预留光流 Y 累计值（当前未使用）

//预留建图坐标
float Frame_X = 0;  // 预留建图 X 坐标（当前未使用）
float Frame_Y = 0;  // 预留建图 Y 坐标（当前未使用）

