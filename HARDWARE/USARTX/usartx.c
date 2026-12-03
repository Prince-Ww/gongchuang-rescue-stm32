#include "stm32f4xx.h"                  // Device header
#include <stdio.h>
#include "sys.h"
#include "usartx.h"	
#include "system.h"
#include "move.h"
#include <math.h>


//串口2光流
uint8_t rxBuffer_U2[14];


//串口4视觉
uint8_t USART4_RX_BUF[30];


//HWT101
uint8_t CalculateChecksum(uint8_t *data, uint16_t length, uint8_t type) 
{
  uint8_t checksum = 0;
  for (uint16_t i = 0; i < length; i++)
  {
    checksum += data[i];
  }
  return checksum;
}


void ParseAndPrintData(uint8_t *data, uint16_t length)
{
  if (length == 11)
  {
    uint8_t checksum = CalculateChecksum(data, length - 1, data[1]);
    if (checksum != data[length - 1])
    {
      return;
    }
 
    if (data[0] == 0x55 && data[1] == 0x53)
    {
      uint8_t yaw_l = data[6];
      uint8_t yaw_h = data[7];
      int16_t yaw = (int16_t)((yaw_h << 8) | yaw_l);
 
      float angle = ((float)yaw / 32768.0f) * 180.0f;
      global_angle = angle;
					
      HWT101_Copy = 1;
					
      new_data_received = 1;
    }
    else if (data[0] == 0x55 && data[1] == 0x52)
    {
      uint8_t wy_l = data[4];
      uint8_t wy_h = data[5];
      int16_t wy = (int16_t)((wy_h << 8) | wy_l);
      angular_velocity_y = ((float)wy / 32768.0f) * 2000.0f;
 
      uint8_t wz_l = data[6];
      uint8_t wz_h = data[7];
      int16_t wz = (int16_t)((wz_h << 8) | wz_l);
      angular_velocity_z = ((float)wz / 32768.0f) * 2000.0f;
 
      new_data_received = 1;
    }
  }
}










/**************************************************************************
Function: Serial port 2 initialization
Input   : none
Output  : none
函数功能：串口2初始化
入口参数：无
返回  值：无
**************************************************************************/
void uart2_init(uint32_t bound)//用于蓝牙通信
{  	 
  GPIO_InitTypeDef GPIO_InitStructure;
  USART_InitTypeDef USART_InitStructure;
  NVIC_InitTypeDef NVIC_InitStructure;

  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);	 //Enable the gpio clock  //使能GPIO时钟
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE); //Enable the Usart clock //使能USART时钟
	
  GPIO_PinAFConfig(GPIOD,GPIO_PinSource5,GPIO_AF_USART2);	
  GPIO_PinAFConfig(GPIOD,GPIO_PinSource6 ,GPIO_AF_USART2);	 
	
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5|GPIO_Pin_6;
  GPIO_InitStructure.GPIO_Mode=GPIO_Mode_AF;            //输出模式
  GPIO_InitStructure.GPIO_OType=GPIO_OType_PP;          //推挽输出
  GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;       //高速50MHZ
  GPIO_InitStructure.GPIO_PuPd=GPIO_PuPd_UP;            //上拉
  GPIO_Init(GPIOD, &GPIO_InitStructure);  		          //初始化
	
  //UsartNVIC configuration //UsartNVIC配置
  NVIC_InitStructure.NVIC_IRQChannel = USART2_IRQn;
  //Preempt priority //抢占优先级
  NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority=0;
  //Subpriority //子优先级
  NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;	
  //Enable the IRQ channel //IRQ通道使能	
  NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
  //Initialize the VIC register with the specified parameters 
  //根据指定的参数初始化VIC寄存器		
  NVIC_Init(&NVIC_InitStructure);	
	
  //USART Initialization Settings 初始化设置
  USART_InitStructure.USART_BaudRate = bound; //Port rate //串口波特率
  USART_InitStructure.USART_WordLength = USART_WordLength_8b; //The word length is 8 bit data format //字长为8位数据格式
  USART_InitStructure.USART_StopBits = USART_StopBits_1; //A stop bit //一个停止
  USART_InitStructure.USART_Parity = USART_Parity_No; //Prosaic parity bits //无奇偶校验位
  USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None; //No hardware data flow control //无硬件数据流控制
  USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	//Sending and receiving mode //收发模式
  USART_Init(USART2, &USART_InitStructure);      //Initialize serial port 2 //初始化串口2
	
  USART_ITConfig(USART2, USART_IT_RXNE, ENABLE); //Open the serial port to accept interrupts //开启串口接受中断
  USART_Cmd(USART2, ENABLE);                     //Enable serial port 2 //使能串口2 
}


/**************************************************************************
Function: Serial port 3 initialization
Input   : none
Output  : none
函数功能：串口3初始化
入口参数：无
返回  值：无
**************************************************************************/
void uart3_init(u32 bound)//TYPEC接口
{  	 
  GPIO_InitTypeDef GPIO_InitStructure;
  USART_InitTypeDef USART_InitStructure;
  NVIC_InitTypeDef NVIC_InitStructure;
	
  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);	 //Enable the gpio clock  //使能GPIO时钟
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE); //Enable the Usart clock //使能USART时钟
	
  GPIO_PinAFConfig(GPIOD,GPIO_PinSource8,GPIO_AF_USART3);	
  GPIO_PinAFConfig(GPIOD,GPIO_PinSource9,GPIO_AF_USART3);	 
	
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8|GPIO_Pin_9;
  GPIO_InitStructure.GPIO_Mode=GPIO_Mode_AF;            //输出模式
  GPIO_InitStructure.GPIO_OType=GPIO_OType_PP;          //推挽输出
  GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;       //高速50MHZ
  GPIO_InitStructure.GPIO_PuPd=GPIO_PuPd_UP;            //上拉
  GPIO_Init(GPIOD, &GPIO_InitStructure);  		          //初始化
	
  //UsartNVIC configuration //UsartNVIC配置
  NVIC_InitStructure.NVIC_IRQChannel = USART3_IRQn;
  //Preempt priority //抢占优先级
  NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority=2 ;
  //Preempt priority //抢占优先级
  NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;		
  //Enable the IRQ channel //IRQ通道使能	
  NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;	
  //Initialize the VIC register with the specified parameters 
  //根据指定的参数初始化VIC寄存器		
  NVIC_Init(&NVIC_InitStructure);
	
  //USART Initialization Settings 初始化设置
  USART_InitStructure.USART_BaudRate = bound; //Port rate //串口波特率
  USART_InitStructure.USART_WordLength = USART_WordLength_8b; //The word length is 8 bit data format //字长为8位数据格式
  USART_InitStructure.USART_StopBits = USART_StopBits_1; //A stop bit //一个停止
  USART_InitStructure.USART_Parity = USART_Parity_No; //Prosaic parity bits //无奇偶校验位
  USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None; //No hardware data flow control //无硬件数据流控制
  USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	//Sending and receiving mode //收发模式
  USART_Init(USART3, &USART_InitStructure);      //Initialize serial port 3 //初始化串口3
	
  USART_ITConfig(USART3, USART_IT_RXNE, ENABLE); //Open the serial port to accept interrupts //开启串口接受中断
  USART_Cmd(USART3, ENABLE);                     //Enable serial port 3 //使能串口3 
}







//可用通信串口 TX PC10    RX PC11
void uart4_init(uint32_t bound)
{  	 
  GPIO_InitTypeDef GPIO_InitStructure;
  USART_InitTypeDef USART_InitStructure;
  NVIC_InitTypeDef NVIC_InitStructure;
	
	
  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);	 //Enable the gpio clock  //使能GPIO时钟
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART4, ENABLE); //Enable the Usart clock //使能USART时钟

  GPIO_PinAFConfig(GPIOC,GPIO_PinSource11,GPIO_AF_UART4);	
  GPIO_PinAFConfig(GPIOC,GPIO_PinSource10,GPIO_AF_UART4);	 
	
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11|GPIO_Pin_10;
  GPIO_InitStructure.GPIO_Mode=GPIO_Mode_AF;            //输出模式
  GPIO_InitStructure.GPIO_OType=GPIO_OType_PP;          //推挽输出
  GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;       //高速50MHZ
  GPIO_InitStructure.GPIO_PuPd=GPIO_PuPd_UP;            //上拉
  GPIO_Init(GPIOC, &GPIO_InitStructure);  		          //初始化
	
  //UsartNVIC configuration //UsartNVIC配置
  NVIC_InitStructure.NVIC_IRQChannel = UART4_IRQn;
  //Preempt priority //抢占优先级
  NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority=0;
  //Preempt priority //抢占优先级
  NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;		
  //Enable the IRQ channel //IRQ通道使能	
  NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;	
  //Initialize the VIC register with the specified parameters 
  //根据指定的参数初始化VIC寄存器		
  NVIC_Init(&NVIC_InitStructure);


	
  //USART Initialization Settings 初始化设置
  USART_InitStructure.USART_BaudRate = bound; //Port rate //串口波特率
  USART_InitStructure.USART_WordLength = USART_WordLength_8b; //The word length is 8 bit data format //字长为8位数据格式
  USART_InitStructure.USART_StopBits = USART_StopBits_1; //A stop bit //一个停止
  USART_InitStructure.USART_Parity = USART_Parity_No; //Prosaic parity bits //无奇偶校验位
  USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None; //No hardware data flow control //无硬件数据流控制
  USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	//Sending and receiving mode //收发模式
  USART_Init(UART4, &USART_InitStructure);      //Initialize serial port 5 //初始化串口5
  USART_ITConfig(UART4, USART_IT_RXNE, ENABLE); //Open the serial port to accept interrupts //开启串口接受中断
  USART_Cmd(UART4, ENABLE);                     //Enable serial port 5 //使能串口5
}


/**************************************************************************
Function: Serial port 5 initialization
Input   : none
Output  : none
函数功能：串口5初始化
入口参数：无
返回  值：无
**************************************************************************/

//可用通信串口 TX PC12    RX PD2
void uart5_init(u32 bound)
{  	 
  GPIO_InitTypeDef GPIO_InitStructure;
  USART_InitTypeDef USART_InitStructure;
  NVIC_InitTypeDef NVIC_InitStructure;
	
  //PC12 TX
  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);	 //Enable the gpio clock  //使能GPIO时钟
                                                        //PD2 RX
  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);	 //Enable the gpio clock  //使能GPIO时钟
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART5, ENABLE); //Enable the Usart clock //使能USART时钟

  GPIO_PinAFConfig(GPIOC,GPIO_PinSource12,GPIO_AF_UART5);	
  GPIO_PinAFConfig(GPIOD,GPIO_PinSource2 ,GPIO_AF_UART5);	 
	
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12;
  GPIO_InitStructure.GPIO_Mode=GPIO_Mode_AF;            //输出模式
  GPIO_InitStructure.GPIO_OType=GPIO_OType_PP;          //推挽输出
  GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;       //高速50MHZ
  GPIO_InitStructure.GPIO_PuPd=GPIO_PuPd_UP;            //上拉
  GPIO_Init(GPIOC, &GPIO_InitStructure);  		          //初始化

  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;
  GPIO_InitStructure.GPIO_Mode=GPIO_Mode_AF;            //输出模式
  GPIO_InitStructure.GPIO_OType=GPIO_OType_PP;          //推挽输出
  GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;       //高速50MHZ
  GPIO_InitStructure.GPIO_PuPd=GPIO_PuPd_UP;            //上拉
  GPIO_Init(GPIOD, &GPIO_InitStructure);  		          //初始化
	
  //UsartNVIC configuration //UsartNVIC配置
  NVIC_InitStructure.NVIC_IRQChannel = UART5_IRQn;
  //Preempt priority //抢占优先级
  NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority=2 ;
  //Preempt priority //抢占优先级
  NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;		
  //Enable the IRQ channel //IRQ通道使能	
  NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;	
  //Initialize the VIC register with the specified parameters 
  //根据指定的参数初始化VIC寄存器		
  NVIC_Init(&NVIC_InitStructure);
	
  //USART Initialization Settings 初始化设置
  USART_InitStructure.USART_BaudRate = bound; //Port rate //串口波特率
  USART_InitStructure.USART_WordLength = USART_WordLength_8b; //The word length is 8 bit data format //字长为8位数据格式
  USART_InitStructure.USART_StopBits = USART_StopBits_1; //A stop bit //一个停止
  USART_InitStructure.USART_Parity = USART_Parity_No; //Prosaic parity bits //无奇偶校验位
  USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None; //No hardware data flow control //无硬件数据流控制
  USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	//Sending and receiving mode //收发模式
  USART_Init(UART5, &USART_InitStructure);      //Initialize serial port 5 //初始化串口5
  USART_ITConfig(UART5, USART_IT_RXNE, ENABLE); //Open the serial port to accept interrupts //开启串口接受中断
  USART_Cmd(UART5, ENABLE);                     //Enable serial port 5 //使能串口5
}


//可用通信串口 TX PC12    RX PD2
void uart6_init(u32 bound)
{  	 
  GPIO_InitTypeDef GPIO_InitStructure;
  USART_InitTypeDef USART_InitStructure;
  NVIC_InitTypeDef NVIC_InitStructure;
	
  RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);	 //Enable the gpio clock  //使能GPIO时钟
  RCC_APB1PeriphClockCmd(RCC_APB2Periph_USART6, ENABLE); //Enable the Usart clock //使能USART时钟
	
  GPIO_PinAFConfig(GPIOC,GPIO_PinSource6,GPIO_AF_USART6);	
  GPIO_PinAFConfig(GPIOC,GPIO_PinSource7,GPIO_AF_USART6);	 
	
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6|GPIO_Pin_7;
  GPIO_InitStructure.GPIO_Mode=GPIO_Mode_AF;            //输出模式
  GPIO_InitStructure.GPIO_OType=GPIO_OType_PP;          //推挽输出
  GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;       //高速50MHZ
  GPIO_InitStructure.GPIO_PuPd=GPIO_PuPd_UP;            //上拉
  GPIO_Init(GPIOC, &GPIO_InitStructure);  		          //初始化
	
  //UsartNVIC configuration //UsartNVIC配置
  NVIC_InitStructure.NVIC_IRQChannel = USART6_IRQn;
  //Preempt priority //抢占优先级
  NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority=2 ;
  //Preempt priority //抢占优先级
  NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;		
  //Enable the IRQ channel //IRQ通道使能	
  NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;	
  //Initialize the VIC register with the specified parameters 
  //根据指定的参数初始化VIC寄存器		
  NVIC_Init(&NVIC_InitStructure);
	
  //USART Initialization Settings 初始化设置
  USART_InitStructure.USART_BaudRate = bound; //Port rate //串口波特率
  USART_InitStructure.USART_WordLength = USART_WordLength_8b; //The word length is 8 bit data format //字长为8位数据格式
  USART_InitStructure.USART_StopBits = USART_StopBits_1; //A stop bit //一个停止
  USART_InitStructure.USART_Parity = USART_Parity_No; //Prosaic parity bits //无奇偶校验位
  USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None; //No hardware data flow control //无硬件数据流控制
  USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	//Sending and receiving mode //收发模式
  USART_Init(USART6, &USART_InitStructure);      //Initialize serial port 5 //初始化串口5
  USART_ITConfig(USART6, USART_IT_RXNE, ENABLE); //Open the serial port to accept interrupts //开启串口接受中断
  USART_Cmd(USART6, ENABLE);                     //Enable serial port 5 //使能串口5
}



void usart2_send(u8 data)
{
  USART2->DR = data;
  while((USART2->SR&0x40)==0)
    ;	
}

void usart3_send(uint8_t data)
{
  USART3->DR = data;
  while((USART3->SR&0x40)==0)
    ;	
}

void usart4_send(uint8_t data)
{
  UART4->DR = data;
  while((UART4->SR&0x40)==0)
    ;	
}

void usart5_send(u8 data)
{
  UART5->DR = data;
  while((UART5->SR&0x40)==0)
    ;	
}

void usart6_send(u8 data)
{
  USART6->DR = data;
  while((USART6->SR&0x40)==0)
    ;	
}

//printf
int fputc(int ch, FILE *f)
{
  usart2_send(ch);			
  return ch;
}



void Usart5_SendArray(uint8_t *array, uint16_t length) 
{
  for (uint16_t i = 0; i < length; i++)
  {
    usart5_send(array[i]);
  }
  usart5_send(0x0D); 
  usart5_send(0x0A); 
  delay_ms(200);
	
}


/**************************************************************************
Function: Refresh the OLED screen
Input   : none
Output  : none
函数功能：串口2接收中断
入口参数：无
返回  值：无
**************************************************************************/
void USART2_IRQHandler(void)
{
  static uint8_t rxIndex = 0;

  if(USART_GetITStatus(USART2, USART_IT_RXNE) != RESET)
  {
    uint8_t receivedByte = USART_ReceiveData(USART2);
        
    if(rxIndex == 0 && receivedByte != 0xFE)
      return;
    if(rxIndex == 1 && receivedByte != 0x0A) 
    {
      rxIndex = 0;
      return;
    }
        
    if(rxIndex < 14) 
    {
      rxBuffer_U2[rxIndex++] = receivedByte;
    }
        
    if(rxIndex == 14) 
    {
      if(rxBuffer_U2[13] != 0x55) 
      {
        rxIndex = 0;
        return;
      }
            
      uint8_t checksum = 0;
						
      for(uint8_t i = 2; i < 12; i++) 
      {
        checksum ^= rxBuffer_U2[i];
      }
            
      if(checksum == rxBuffer_U2[12]) 
      {
        flow_x_integral = (rxBuffer_U2[3] << 8) | rxBuffer_U2[2];
        flow_y_integral = (rxBuffer_U2[5] << 8) | rxBuffer_U2[4];
        integration_timespan = (rxBuffer_U2[7] << 8) | rxBuffer_U2[6];
        data_valid = rxBuffer_U2[10];
        module_version = rxBuffer_U2[11];
							  
        if(data_valid == 0xF5 && (flow_x_integral >= 3 || flow_x_integral <= -3) )
        {
          Distance_X = Distance_X + flow_x_integral;
          Flow_Copy = 1;
        }
							  
      }
            
      rxIndex = 0;
    }
  }
}






int USART3_IRQHandler(void)
{	

  if(USART_GetITStatus(USART3, USART_IT_RXNE) != RESET) //Check if data is received //判断是否接收到数据
  {
  } 
  return 0;	
}






int UART4_IRQHandler(void)
{	
  static int Usart_Receive;
  static int last_x,last_y;
  static uint8_t isGotFrameHeader = 0;
  static uint8_t frameHeaderCount = 0;
  static uint8_t dataCount = 0;
  static uint8_t count = 0;
  static int Vision_X_Red,Vision_Y_Red,Vision_X_Blue,Vision_Y_Blue;
	
  if (USART_GetFlagStatus(UART4, USART_FLAG_PE) != RESET)
  {
    USART_ReceiveData(UART4);
    USART_ClearFlag(UART4, USART_FLAG_PE);
  }
    
  if (USART_GetFlagStatus(UART4, USART_FLAG_ORE) != RESET)
  {
    USART_ReceiveData(UART4);
    USART_ClearFlag(UART4, USART_FLAG_ORE);
  }
    
  if (USART_GetFlagStatus(UART4, USART_FLAG_FE) != RESET)
  {
    USART_ReceiveData(UART4);
    USART_ClearFlag(UART4, USART_FLAG_FE);
  }
	 

  if(USART_GetITStatus(UART4, USART_IT_RXNE) != RESET) //Check if data is received //判断是否接收到数据
  {

    Usart_Receive = USART_ReceiveData(UART4);
		
    if(isGotFrameHeader == 0)
    {
      if(Usart_Receive == 0x61)
      {
        frameHeaderCount++;
        if(frameHeaderCount == 2) //接受了两次帧头
        {
          isGotFrameHeader = 1;
          frameHeaderCount = 0;
          dataCount = 0;
        }
      } 
      else
      {
        isGotFrameHeader = 0;
        frameHeaderCount = 0;
        dataCount = 0;
      }
    }
    else
    {
      USART4_RX_BUF[dataCount] = Usart_Receive;
			
      if(dataCount == 15)
      {


			
        Vision_X_Current = USART4_RX_BUF[0]*256 + USART4_RX_BUF[1];
        Vision_Y_Current = USART4_RX_BUF[2]*256 + USART4_RX_BUF[3];
        Vision_X_Red = USART4_RX_BUF[4]*256 + USART4_RX_BUF[5];
        Vision_Y_Red = USART4_RX_BUF[6]*256 + USART4_RX_BUF[7];
        Vision_X_Blue = USART4_RX_BUF[8]*256 + USART4_RX_BUF[9];
        Vision_Y_Blue = USART4_RX_BUF[10]*256 + USART4_RX_BUF[11];
        Vision_Flag = USART4_RX_BUF[12]*256 + USART4_RX_BUF[13];
        Vision_Finish_Flag = USART4_RX_BUF[14]*256 + USART4_RX_BUF[15];
				
        if(RED == 1)
        {
          Vision_XS_Current = Vision_X_Red;
          Vision_YS_Current = Vision_Y_Red;
          Vision_XSs_Current = Vision_X_Blue;
          Vision_YSs_Current = Vision_Y_Blue;
        }
        else if(BLUE == 1)
        {
          Vision_XS_Current = Vision_X_Blue;
          Vision_YS_Current = Vision_Y_Blue;
          Vision_XSs_Current = Vision_X_Red;
          Vision_YSs_Current = Vision_Y_Red;
        }
			
			
        if(Vision_X_Current >800)
          Vision_X_Current = last_x;
        if(Vision_Y_Current >480)
          Vision_Y_Current = last_y;
				
			
			
        if(step == 3 || step == 4 || step == 5 || step == 6)  //抓球过程中出现异常
        {
          if(Vision_X_Current == 0 && Vision_Y_Current == 0)
          {
            count++;
            if(count >= 15)
            {
              count = 0;
              Move_Error_Flag = 1;
              step = 0;   
            }
          }
          else
          {
            count = 0;
          }
        }
			
			
        //回己方安全区丢失安全区
        if(step == 11)
        {
          if(Vision_XS_Current == 0 && Vision_YS_Current == 0)
          {
            count++;
            if(count >= 6)
            {
              Timer_Count = -4;
              count = 0;
              Temp_Angle = global_angle;
						
              MOTOR_A.Position = 0;
              MOTOR_B.Position = 0;
              MOTOR_C.Position = 0;
              MOTOR_D.Position = 0;
              Encoder_Flag = 0;
						
              step = 10;     
            }
          }
          else
          {
            count = 0;
          }
        }
		  	
        //去对方安全区
        if(step == 16)
        {
          if(Vision_XSs_Current == 0 && Vision_YSs_Current == 0)
          {
            count++;
            if(count >= 6)
            {
              Timer_Count = -4;
              count = 0;
              Temp_Angle = global_angle;
						
              MOTOR_A.Position = 0;
              MOTOR_B.Position = 0;
              MOTOR_C.Position = 0;
              MOTOR_D.Position = 0;
              Encoder_Flag = 0;
						
              step = 10;   
            }
          }
          else
          {
            count = 0;
          }
        }
			
			
        if(Double_Catch_Flag == 1 && Double_Get_En == 1)
        {
          if( Vision_X_Current <= 510 && Vision_X_Current >= 330 && Vision_Y_Current >= 390 )
          {
            Vision_X_Current = 0;
            Vision_Y_Current = 0;
          }
        }
			
			
        if(Stupid_Normal == 1)
        {
          if( step == 10 || step == 11 || step == 15 || step == 16)
          {
            if(Vision_Finish_Flag == 1)
            {
              Move_Error_Flag = 2;  
              step = 0;
            }
          }
        }
			
			
        last_x = Vision_X_Current;
        last_y = Vision_Y_Current;

			
        Vision_Copy = 1; //每成功接受摄像头数据一次，进行一次PID运算，防止利用同一数据进行多次PID计算，接受数据后置1，PID运算完置0
				
        isGotFrameHeader = 0;
        frameHeaderCount = 0;
			
			
      }
      else
      {
        dataCount++;
      }
			
    }
  }
  USART_ClearITPendingBit(UART4, USART_IT_RXNE);		//清除标志位
  return 0;	
}




void UART5_IRQHandler(void)
{
  static uint8_t rx_buffer[11];
  static uint8_t rx_index = 0;
  static uint8_t state = 0; 
	
	
  if (USART_GetFlagStatus(UART5, USART_FLAG_PE) != RESET)
  {
    USART_ReceiveData(UART5);
    USART_ClearFlag(UART5, USART_FLAG_PE);
  }
    
  if (USART_GetFlagStatus(UART5, USART_FLAG_ORE) != RESET)
  {
    USART_ReceiveData(UART5);
    USART_ClearFlag(UART5, USART_FLAG_ORE);
  }
    
  if (USART_GetFlagStatus(UART5, USART_FLAG_FE) != RESET)
  {
    USART_ReceiveData(UART5);
    USART_ClearFlag(UART5, USART_FLAG_FE);
  }
	 
	 
	 
 
  if (USART_GetITStatus(UART5, USART_IT_RXNE) != RESET)
  {
    uint8_t data = USART_ReceiveData(UART5);
 
    if (state == 0)
    { 
      if (data == 0x55)
      {
        rx_buffer[0] = data;
        rx_index = 1;
        state = 1;
      }
    }
    else if (state == 1)
    { 
      rx_buffer[rx_index++] = data;
      if (rx_index == 2 && rx_buffer[1] != 0x53 && rx_buffer[1] != 0x52)
      { 
        if (rx_buffer[1] == 0x55)
        {
          rx_index = 1;
        }
        else
        {
          state = 0;
          rx_index = 0;
        }
      }
      else if (rx_index == 11)
      { 
        ParseAndPrintData(rx_buffer, 11);
        rx_index = 0;
        state = 0; 
      }
    }
 
    USART_ClearITPendingBit(UART5, USART_IT_RXNE);
  }
}






