#ifndef __KEY_H
#define __KEY_H
#include "sys.h"

#define KEY GPIO_ReadInputDataBit(GPIOE,GPIO_Pin_0)
#define BLUE_KEY GPIO_ReadInputDataBit(GPIOA,GPIO_Pin_3)
#define RED_KEY GPIO_ReadInputDataBit(GPIOA,GPIO_Pin_6)
#define TEST_KEY GPIO_ReadInputDataBit(GPIOA,GPIO_Pin_2)
#define START_KEY GPIO_ReadInputDataBit(GPIOA,GPIO_Pin_7)

uint8_t key_press(void);
void KEY_Init(void);
#endif
