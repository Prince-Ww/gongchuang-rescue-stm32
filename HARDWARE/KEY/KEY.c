#include "stm32f4xx.h"                  // Device header

#include "KEY.h" 
#include <stm32f4xx_conf.h> 




void KEY_Init(void)
{
  GPIO_InitTypeDef  GPIO_InitStructure;
  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE|RCC_AHB1Periph_GPIOA, ENABLE);//使能GPIOB时钟
	
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0; //KEY对应引脚
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;//普通输入模式
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;//100M
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
  GPIO_Init(GPIOE, &GPIO_InitStructure);
	
  GPIO_InitStructure.GPIO_Pin=GPIO_Pin_2|GPIO_Pin_3|GPIO_Pin_6|GPIO_Pin_7; 
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
  GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
  GPIO_Init(GPIOA, &GPIO_InitStructure);
	
  
} 



uint8_t Key_Scan(GPIO_TypeDef* GPIOx,uint16_t GPIO_Pin)
{
    
  if (GPIO_ReadInputDataBit(GPIOE,GPIO_Pin_0) == 1 )
  {
     
    while (GPIO_ReadInputDataBit(GPIOE,GPIO_Pin_0) == 1)
      ;
    return  1;
  }
  else
    return 0;
}

uint8_t key_press(void)
{
  return Key_Scan(GPIOE,GPIO_Pin_0);
}
