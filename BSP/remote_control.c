#include "remote_control.h"
#include "bsp_uart.h"
#include "string.h"

uint8_t dbus_buf[2][DBUS_BUFLEN];
rc_info_t RC;

uint8_t dbus_flag = DBUS_INIT;
uint32_t DBUS_Revice_Time = 0;

extern DMA_HandleTypeDef hdma_usart1_rx;

void RCOffsetInit(void);

void DBUSInit(UART_HandleTypeDef *huart)
{
  DBUS_Revice_Time = 0;
  //enable the DMA transfer for the receiver request
  //使能DMA串口接收
  SET_BIT(huart->Instance->CR3, USART_CR3_DMAR);
  //enalbe idle interrupt
  //使能空闲中断
  __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);

  //disable DMA
  //失效DMA
  __HAL_DMA_DISABLE(huart->hdmarx);
  while(huart->hdmarx->Instance->CR & DMA_SxCR_EN)
  {
    __HAL_DMA_DISABLE(huart->hdmarx);
  }

  huart->hdmarx->Instance->PAR = (uint32_t) & (USART1->DR);
  //memory buffer 1
  //内存缓冲区1
  huart->hdmarx->Instance->M0AR = (uint32_t)(dbus_buf[0]);
  //memory buffer 2
  //内存缓冲区2
  huart->hdmarx->Instance->M1AR = (uint32_t)(dbus_buf[1]);
  //data length
  //数据长度
	huart->RxXferSize = DBUS_BUFLEN * 2;
  huart->hdmarx->Instance->NDTR = DBUS_BUFLEN * 2;
  //enable double memory buffer
  //使能双缓冲区
  SET_BIT(huart->hdmarx->Instance->CR, DMA_SxCR_DBM);

  //enable DMA
  //使能DMA
  __HAL_DMA_ENABLE(huart->hdmarx);
}

void LoadRCData(uint8_t buffer_id)
{
  uint8_t *buffer;
  buffer = dbus_buf[buffer_id];
  RC.rc.ch1 = (buffer[0] | buffer[1] << 8) & 0x07FF;
  RC.rc.ch2 = (buffer[1] >> 3 | buffer[2] << 5) & 0x07FF;
  RC.rc.ch3 = (buffer[2] >> 6 | buffer[3] << 2 | buffer[4] << 10) & 0x07FF;
  RC.rc.ch4 = (buffer[4] >> 1 | buffer[5] << 7) & 0x07FF;
  RC.rc.s1 = ((buffer[5] >> 4) & 0x000C) >> 2;
  RC.rc.s2 = (buffer[5] >> 4) & 0x0003;

  memcpy((void *)&RC.mouse, &buffer[6], 8);
  memcpy((void *)&RC.key, &buffer[14], 2);

  if(dbus_flag == DBUS_INIT) //初始化中间位置
  {
    RCOffsetInit();
    dbus_flag = DBUS_RUN;
  }
  else
  {
    RC.available = 0x01;
  }
  DBUS_Revice_Time = GetSystemRunTime();
}

void RCOffsetInit(void)
{
  RC.rc.ch1_offset = 1024;
  RC.rc.ch2_offset = 1024;
  RC.rc.ch3_offset = 1024;
  RC.rc.ch4_offset = 1024;

  RC.available = 0x01;
}
