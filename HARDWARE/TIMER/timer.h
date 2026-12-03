#ifndef __TIMER_H
#define __TIMER_H
#include "sys.h"
#include "system.h"

void TIM6_Int_Init(uint16_t arr,uint16_t psc);
void TIM7_Int_Init(uint16_t arr,uint16_t psc);
void TIM12_SERVO_Init(u16 arr,u16 psc);
void TIM8_SERVO_Init(u16 arr,u16 psc);

#endif























