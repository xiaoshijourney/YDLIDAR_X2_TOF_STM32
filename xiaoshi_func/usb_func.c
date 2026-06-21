#include "usb_func.h"
#include <stdarg.h>
#include <stdio.h>
#include "usbd_cdc_if.h"

unsigned char usbtemp[64];

void USBVcom_printf(const char *format,...)
{
   unsigned short len;

   va_list args;
   va_start(args, format);
   len = vsnprintf((char*)usbtemp, sizeof(usbtemp), (char*)format, args);
   va_end(args);

   //HAL_UART_Transmit_IT(&huart1, printf_temp, len);
   CDC_Transmit_FS(usbtemp, len);
}

void Reload_USB(void)  
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA,GPIO_PIN_12,GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOA,GPIO_PIN_11,GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_12 | GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}
