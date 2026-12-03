#include "stm32f4xx.h"                  // Device header

#include "led.h" 
#include <stm32f4xx_conf.h> 
 

//初始化PF9和PF10为输出口.并使能这两个口的时钟		    
//LED IO初始化
//void LED_Init(void)
//{    	 
//  GPIO_InitTypeDef  GPIO_InitStructure;

//  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);//使能GPIOF时钟

//  //GPIOF9,F10初始化设置
//  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8;//LED0和LED1对应IO口
//  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;//普通输出模式
//  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;//推挽输出
//  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;//100MHz
//  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;//上拉
//  GPIO_Init(GPIOE, &GPIO_InitStructure);//初始化GPIO
//	
//	

//}

void V1_0_LED_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStructure;
  // 使能GPIOE时钟
  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);
  // 配置GPIO_InitStructure结构体
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8; // PE8对应IO口
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT; // 普通输出模式
  GPIO_InitStructure.GPIO_OType = GPIO_OType_PP; // 推挽输出
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz; // 100MHz
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL; // 不使用上下拉
  // 初始化GPIOE
  GPIO_Init(GPIOE, &GPIO_InitStructure);
  GPIO_SetBits(GPIOE, GPIO_Pin_8);
}

void LED_ON()
{
  GPIO_ResetBits(GPIOE,GPIO_Pin_8);
}

void LED_OFF()
{
  GPIO_SetBits(GPIOE,GPIO_Pin_8);
}




