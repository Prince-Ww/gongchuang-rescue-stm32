#include "stm32f4xx.h"                  // Device header

#include "timer.h"
#include "system.h"
#include "move.h"

extern  void balance(void);

void TIM6_Int_Init(uint16_t arr,uint16_t psc)
{
  TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
  NVIC_InitTypeDef NVIC_InitStructure;
	
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM6,ENABLE);  ///使能TIM3时钟
	
  TIM_TimeBaseInitStructure.TIM_Period = arr; 	//自动重装载值
  TIM_TimeBaseInitStructure.TIM_Prescaler=psc;  //定时器分频
	
  TIM_TimeBaseInit(TIM6,&TIM_TimeBaseInitStructure);//初始化TIM3
	
  TIM_ITConfig(TIM6,TIM_IT_Update,ENABLE); //允许定时器3更新中断
  TIM_Cmd(TIM6,ENABLE); //使能定时器3
	
  NVIC_InitStructure.NVIC_IRQChannel=TIM6_DAC_IRQn; //定时器3中断
  NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority=0x02; //抢占优先级1
  NVIC_InitStructure.NVIC_IRQChannelSubPriority=0x03; //子优先级3
  NVIC_InitStructure.NVIC_IRQChannelCmd=ENABLE;
  NVIC_Init(&NVIC_InitStructure);
	
}


void TIM7_Int_Init(uint16_t arr,uint16_t psc)
{
  TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
  NVIC_InitTypeDef NVIC_InitStructure;
	
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM7,ENABLE);  ///使能TIM3时钟
	
  TIM_TimeBaseInitStructure.TIM_Period = arr; 	//自动重装载值
  TIM_TimeBaseInitStructure.TIM_Prescaler=psc;  //定时器分频
	
  TIM_TimeBaseInit(TIM7,&TIM_TimeBaseInitStructure);//初始化TIM3
	
  TIM_ITConfig(TIM7,TIM_IT_Update,ENABLE); //允许定时器3更新中断
  TIM_Cmd(TIM7,ENABLE); //使能定时器3
	
  NVIC_InitStructure.NVIC_IRQChannel=TIM7_IRQn; //定时器3中断
  NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority=0x01; //抢占优先级1
  NVIC_InitStructure.NVIC_IRQChannelSubPriority=0x02; //子优先级3
  NVIC_InitStructure.NVIC_IRQChannelCmd=ENABLE;
  NVIC_Init(&NVIC_InitStructure);
	
}


void TIM8_SERVO_Init(u16 arr,u16 psc)
{
  GPIO_InitTypeDef GPIO_InitStructure;           //IO??????
  TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure; //?????????
  TIM_OCInitTypeDef  TIM_OCInitStructure;        //PWM????????
	
  // ??:TIM8???APB2???,???RCC_APB2PeriphClockCmd
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM8, ENABLE);  	//TIM8????    
  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE); 	//??GPIOC??	
		
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF; 
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7 | GPIO_Pin_8 | GPIO_Pin_9;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz; 	
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
  GPIO_Init(GPIOC, &GPIO_InitStructure);
	
  // ???????TIM8
  GPIO_PinAFConfig(GPIOC, GPIO_PinSource6, GPIO_AF_TIM8); 
  GPIO_PinAFConfig(GPIOC, GPIO_PinSource7, GPIO_AF_TIM8);
  GPIO_PinAFConfig(GPIOC, GPIO_PinSource8, GPIO_AF_TIM8); 
  GPIO_PinAFConfig(GPIOC, GPIO_PinSource9, GPIO_AF_TIM8);	


  /*** ??????8 ***/
  TIM_TimeBaseStructure.TIM_Period = arr;              //??????????
  TIM_TimeBaseStructure.TIM_Prescaler = psc;           //????
  TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1; //??????
  TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up; //TIM??????
  TIM_TimeBaseInit(TIM8, &TIM_TimeBaseStructure);      //???TIM8???????


  //-----------PWM????-----------//
  TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;    //??PWM??1
  TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable; //??????
  TIM_OCInitStructure.TIM_Pulse = 0;                   //???????
  TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High; //????:?
  TIM_OCInitStructure.TIM_OCIdleState = TIM_OCIdleState_Reset;   
	
  // ?????????(????????????)
  TIM_OC1Init(TIM8, &TIM_OCInitStructure); 
  TIM_OC2Init(TIM8, &TIM_OCInitStructure); 
  TIM_OC3Init(TIM8, &TIM_OCInitStructure);  //??:?????3
  TIM_OC4Init(TIM8, &TIM_OCInitStructure);  //??:?????4
	
  // ??????????
  TIM_OC1PreloadConfig(TIM8, TIM_OCPreload_Enable);
  TIM_OC2PreloadConfig(TIM8, TIM_OCPreload_Enable);
  TIM_OC3PreloadConfig(TIM8, TIM_OCPreload_Enable);  //??:????3???
  TIM_OC4PreloadConfig(TIM8, TIM_OCPreload_Enable);  //??:????4???
  //-----------PWM????-----------//


  // ??????????
  TIM_ARRPreloadConfig(TIM8, ENABLE);
	
  // ??PWM??(?????????)
  TIM_CtrlPWMOutputs(TIM8, ENABLE); 	
		
  // ?????
  TIM_Cmd(TIM8, ENABLE); 		 

  // ???????1500,??????
  TIM8->CCR1 = 1500;
  TIM8->CCR2 = 1500;
  TIM8->CCR3 = 1500;  // ?????
  TIM8->CCR4 = 1500;  // ?????
}


void TIM12_SERVO_Init(u16 arr,u16 psc)
{
  GPIO_InitTypeDef GPIO_InitStructure;           //IO
  TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure; //定时器
  TIM_OCInitTypeDef  TIM_OCInitStructure;        //PWM输出
	
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM12,ENABLE);  	//TIM1时钟使能    
  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE); 	//使能PORTE时钟	
		
  GPIO_InitStructure.GPIO_Mode=GPIO_Mode_AF; 
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_14|GPIO_Pin_15;
  GPIO_InitStructure.GPIO_Speed=GPIO_Speed_100MHz; 	
  GPIO_InitStructure.GPIO_OType=GPIO_OType_PP;
  GPIO_InitStructure.GPIO_PuPd=GPIO_PuPd_UP;
  GPIO_Init(GPIOB, &GPIO_InitStructure);
	
  GPIO_PinAFConfig(GPIOB,GPIO_PinSource14,GPIO_AF_TIM12); 
  GPIO_PinAFConfig(GPIOB,GPIO_PinSource15,GPIO_AF_TIM12); 


  /*** Initialize timer 1 || 初始化定时器1 ***/
  //Set the counter to automatically reload //设定计数器自动重装值 
  TIM_TimeBaseStructure.TIM_Period = arr; 
  //Pre-divider //预分频器 
  TIM_TimeBaseStructure.TIM_Prescaler = psc; 	
  //Set the clock split: TDTS = Tck_tim //设置时钟分割:TDTS = Tck_tim
  TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1; 
  //TIM up count mode //TIM向上计数模式	
  TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up; 
  //Initializes the timebase unit for TIMX based on the parameter specified in TIM_TimeBaseInitStruct
  //根据TIM_TimeBaseInitStruct中指定的参数初始化TIMx的时间基数单位
  TIM_TimeBaseInit(TIM12, &TIM_TimeBaseStructure); 


  //-----------舵机初始化-----------//
  //Select Timer mode :TIM Pulse Width Modulation mode 1
  //选择定时器模式:TIM脉冲宽度调制模式1
  TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1; 
  //Compare output enablement
  //比较输出使能
  TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable; 
  //Set the pulse value of the capture comparison register to be loaded
  //设置待装入捕获比较寄存器的脉冲值
  TIM_OCInitStructure.TIM_Pulse = 0; 
  //Output polarity :TIM output polarity is higher	
  //输出极性:TIM输出比较极性高	
  TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;   
  TIM_OCInitStructure.TIM_OCIdleState = TIM_OCIdleState_Reset;   
	
  //Initialize the peripheral TIMX based on the parameter specified in TIM_OCINITSTRUCT
  //根据TIM_OCInitStruct中指定的参数初始化外设TIMx	
  TIM_OC1Init(TIM12, &TIM_OCInitStructure); 
  TIM_OC2Init(TIM12, &TIM_OCInitStructure); 
  //Channel preload enable
  //通道预装载使能	 
  TIM_OC1PreloadConfig(TIM12, TIM_OCPreload_Enable);
  TIM_OC2PreloadConfig(TIM12, TIM_OCPreload_Enable);
  //-----------舵机初始化-----------//


  TIM_CtrlPWMOutputs(TIM12,ENABLE); 	
  //Enable timer //使能定时器
  TIM_Cmd(TIM12, ENABLE); 		 

  //The channel value is initialized to 1500, corresponding to the steering gear zero
  //通道值初始化为1500，舵机零点对应值
  TIM12->CCR2=1500;
  TIM12->CCR1=1500;

}





//定时器3中断服务函数
void TIM7_IRQHandler(void)
{
  if(TIM_GetITStatus(TIM7,TIM_IT_Update)==SET) //溢出中断
  {
    //		PS2_Read();
    //		  Move_Z = SeekTarget_FeedbackControl(Vision_X_Current,400);
    //		MPU6050_Get_Accelscope();
    //    MPU6050_Get_Gyroscope(); //得到陀螺仪数据
		
    balance();
    //		printf("samples:%d, %d\n",Vision_X_Target,Vision_X_Current);
  }
  TIM_ClearITPendingBit(TIM7,TIM_IT_Update);  //清除中断标志位
}

void TIM6_DAC_IRQHandler(void)
{
  if(TIM_GetITStatus(TIM6,TIM_IT_Update)==SET) //溢出中断
  {
    if(Timer_Count >= 0)
    {
      Timer_Count++;
    }
		
    if(Timer_Count_2_6 >= 0)
    {
      Timer_Count_2_6++;
    }
		
    oled_show_test();
  }
  TIM_ClearITPendingBit(TIM6,TIM_IT_Update);  //清除中断标志位
}
