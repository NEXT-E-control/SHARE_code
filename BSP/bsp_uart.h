#ifndef __BSP_UART_H__
#define __BSP_UART_H__

#include "main.h"
#include "usart.h"
#include "cmsis_os.h"

#define CommandReBuffLen 80
#define CommandSeBuffLen 60
#define CommandCsReBuffLen 50

#define CommandNum 1

enum UART_CMD {
  SET_RPM = 0x01,//设置底盘转速
  SET_SPD = 0x02,//设置底盘矢量速度
  SET_PID = 0x03,//设置PID
  SET_GUN = 0x04,//设置炮台
  SET_CLOUD_ANGLE = 0x05,//设置云台角度
	AUTO_CHASISS_CONTROL = 0x06,//自动底盘控制
  STATUS_DATA = 0x07,//状态数据
  HEAT_DATA = 0x08,//状态数据
  SET_AC = 0x09,//弹仓盖控制（英雄特有）
  SHOOT_DATA = 0x0A,//射击数据
	MATCH_STATUS_DATA = 0x0B,//比赛状态数据
	HURT_DATA = 0x0C,//伤害数据
	TARGET_HP_QUEUE_DATA = 0x0D,//目标血量排序
  VISION_SET_TRACKING_MOD = 0x85//设置视觉追踪
};

void SetChasissSpeed(int16_t v1, int16_t v2, int16_t v3, int16_t v4);
void SetChassissPID(float kp, float ki, float kd, uint8_t motor_id);
void SetCloudYawAngle(float set_angle, float get_angle);
void SendControlMsg(void);

void BSP_UART_IRQHandler(UART_HandleTypeDef *huart);
HAL_StatusTypeDef BSP_UART_Enable_IDLE_DMA_Receive(UART_HandleTypeDef *huart, uint8_t *pData, uint16_t Size);
void UsartSendByte(UART_HandleTypeDef *huart, uint8_t ch);
void UsartSendStrLength(UART_HandleTypeDef *huart, uint8_t *str, uint32_t strlen);
void UsartSendString(UART_HandleTypeDef *huart, uint8_t *buf);
void UsartSendIntdata(UART_HandleTypeDef *huart, int32_t s32tempdat);
void UsartSendData(UART_HandleTypeDef *huart, uint32_t u32tempdat);
void UsartSendFloatdat(UART_HandleTypeDef *huart, float floatempdat);
#ifdef ActiveCPURunTimeCollect
void PrintCPUstatus(void);
#endif
#endif

