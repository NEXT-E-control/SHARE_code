#include <string.h>
#include <stdio.h>

#include "imu.h"
#include "bsp_uart.h"

char YAWCMD[3] = {0XFF, 0XAA, 0X52};
char ACCCMD[3] = {0XFF, 0XAA, 0X67};
char SLEEPCMD[3] = {0XFF, 0XAA, 0X60};
char UARTMODECMD[3] = {0XFF, 0XAA, 0X61};
char IICMODECMD[3] = {0XFF, 0XAA, 0X62};


struct SAcc 		stcAcc;
struct SGyro 		stcGyro;
struct SAngle 	EularAngle;

uint32_t imu_recive_time = 0;
uint8_t imu_status = 0;
uint8_t imu_rx_buffer[IMU_BUFLEN];
uint8_t tmp_buffer[IMU_BUFLEN];

#define ABS_INDEX(x)  ((x>IMU_BUFLEN-1)? (x-IMU_BUFLEN) : (x))

void IMUInit(void)
{
  memset(imu_rx_buffer, 0, IMU_BUFLEN);
  HAL_UART_Receive_DMA(IMUUART, imu_rx_buffer, IMU_BUFLEN);
}

void DataRecive(void *s_p, uint8_t *b_p, size_t len)
{
  memcpy(s_p, b_p, len);
  imu_status = 1;
  imu_recive_time = GetSystemRunTime();
}

void PacketDecode()
{
  uint8_t i, j;
  for(i = 0; i < IMU_BUFLEN; i++)
  {
    if(imu_rx_buffer[i] == 0x55)
    {
      if(i != 0)
      {
        i = ABS_INDEX(i + 1);
        if(imu_rx_buffer[i] == 0x53)
        {
          i = ABS_INDEX(i + 1);
          for(j = 0; j < 8; j++)
          {
            tmp_buffer[j] = imu_rx_buffer[ABS_INDEX(i + j)];
          }
          DataRecive(&EularAngle, tmp_buffer, 8);
          i = 11;
        }
      }
      else if(imu_rx_buffer[i + 1] == 0x53)
      {
        DataRecive(&EularAngle, &imu_rx_buffer[2], 8);
        i = 11;
      }
    }
  }
}

