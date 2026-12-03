#include "stm32f4xx.h"                  // Device header
#include "HWT101.h" 
#include <stm32f4xx_conf.h> 
#include "system.h" 




void HWT101_Init(void)
{
  uint8_t unlock_register[] = {0xFF, 0xAA, 0x69, 0x88, 0xB5};
  uint8_t reset_z_axis[] = {0xFF, 0xAA, 0x76, 0x00, 0x00};
  uint8_t set_output_200Hz[] = {0xFF, 0xAA, 0x03, 0x0B, 0x00};
  uint8_t set_baudrate_115200[] = {0xFF, 0xAA, 0x04, 0x06, 0x00};
  uint8_t save_settings[] = {0xFF, 0xAA, 0x00, 0x00, 0x00};
  uint8_t restart_device[] = {0xFF, 0xAA, 0x00, 0xFF, 0x00};

  Usart5_SendArray(unlock_register, sizeof(unlock_register));
  Usart5_SendArray(reset_z_axis, sizeof(reset_z_axis));
  Usart5_SendArray(set_output_200Hz, sizeof(set_output_200Hz));
  Usart5_SendArray(set_baudrate_115200, sizeof(set_baudrate_115200));
  Usart5_SendArray(save_settings, sizeof(save_settings));
  Usart5_SendArray(restart_device, sizeof(restart_device));
}


void HWT101_Reset_z_Axis(void)
{
  uint8_t reset_z_axis[] = {0xFF, 0xAA, 0x76, 0x00, 0x00};
  Usart5_SendArray(reset_z_axis, sizeof(reset_z_axis));
}
