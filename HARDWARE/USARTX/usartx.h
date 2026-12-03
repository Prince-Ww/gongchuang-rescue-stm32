#ifndef __USARTX_H
#define __USARTX_H
#include "stdio.h"	
#include "stm32f4xx_conf.h"
#include "sys.h" 

void uart2_init(uint32_t bound);
void uart3_init(uint32_t bound);
void uart4_init(uint32_t bound);
void uart5_init(uint32_t bound);
void uart6_init(uint32_t bound);

void usart2_send(uint8_t data);
void usart3_send(uint8_t data);
void usart4_send(uint8_t data);
void usart5_send(uint8_t data);
void usart6_send(uint8_t data);
void Usart5_SendArray(uint8_t *array, uint16_t length);


extern uint8_t USART4_RX_BUF[30];

#endif


