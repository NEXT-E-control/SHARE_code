#ifndef __MICK_CHASISS_H__
#define __MICK_CHASISS_H__

#include "main.h"
#include "gun.h"

#define SPEED_X 0
#define SPEED_Y 1
#define SPEED_W 2

#define Normal_Mod 0
#define Translation_Mod 1
#define Normal_Headless_Mod 2
#define Rotated_Headless_Mod 3

#define Low_Speed_Gear 0
#define High_Speed_Gear 1

typedef struct __command_t //接收上位机控制命令的结构体数据
{
  uint8_t cmd; //命令字

  float cloud_x_offset;
  float cloud_y_offset;
  uint8_t cloud_flag;

  uint8_t flag;  //标志位 0x01表示接收到一帧数据 待处理
} command_t;

void ExecControlLogic(void);
void ControlLogicInit(void);
void GlobalDataCommutation(uint32_t m_id, uint8_t *rx_data);
void DJIMotorWriteDataInBuff(uint8_t *data_point, uint16_t pack_offset);

#endif

