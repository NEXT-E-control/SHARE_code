#include "ano_technology.h"
#include "arm_math.h"
#include "usart.h"

uint8_t send_buffer[50];
uint8_t send_buffer_point = 0;

void SetPackStart(uint8_t id, uint8_t len)
{
  send_buffer_point = 0;
  send_buffer[send_buffer_point++] = 0xAA;
  send_buffer[send_buffer_point++] = 0xFF;
  send_buffer[send_buffer_point++] = id;
  send_buffer[send_buffer_point++] = len;
}

void SetPackEnd()
{
  uint8_t sumcheck = 0;
  uint8_t addcheck = 0;
  for(uint8_t i = 0; i < (send_buffer[3] + 4); i++)
  {
    sumcheck += send_buffer[i];
    addcheck += sumcheck;
  }
  send_buffer[send_buffer_point++] = sumcheck;
  send_buffer[send_buffer_point++] = addcheck;
}

//LEN 40 TIM 508us
void UploadGroupData(uint8_t group, uint8_t *data, uint8_t num)
{
  SetPackStart(0xf0 + group, num);
  arm_copy_q7((int8_t *)data, (int8_t *)&send_buffer[send_buffer_point], num);
  send_buffer_point += num;
  SetPackEnd();
  HAL_UART_Transmit_DMA(&huart6, send_buffer, send_buffer_point);
}
