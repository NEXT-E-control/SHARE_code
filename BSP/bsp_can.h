#ifndef __BSP_CAN_H__
#define __BSP_CAN_H__
 
#include "main.h"
#include "can.h"

#define CAN_CMD_MASK 0x300

void CanUserInit(CAN_TypeDef *type);
CAN_HandleTypeDef *GetCANHandler(CAN_TypeDef *type);
void ControlVisionSystem(int8_t start_tracking, int8_t tracking_mod, int8_t aim_type, int16_t aim_distance);
void ControlAutoChassis(uint8_t action, uint16_t data);
void SetChasissSpeed(int16_t v1, int16_t v2, int16_t v3, int16_t v4);

#endif

