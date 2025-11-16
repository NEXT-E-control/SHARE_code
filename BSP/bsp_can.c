#include "bsp_can.h"
#include "bsp_uart.h"
#include "control_logic.h"
#include "can.h"
#include "DJI_Motor.h"
#include "string.h"

#define CAN_INDEX(x)		((x==CAN2)? (1): (0))
#define ChassisSeBuffLen 8
#define ATCSSeBuffLen 3
#define VSSeBuffLen 5

CAN_HandleTypeDef *CANHandlers[2];
uint8_t cs_command_se_buff[ChassisSeBuffLen];
uint8_t at_cs_se_buff[ATCSSeBuffLen];
uint8_t vision_system_se_buff[VSSeBuffLen];

void SendControlData(uint32_t cmd_id, uint8_t * td_data_point, uint8_t len);

CAN_HandleTypeDef *GetCANHandler(CAN_TypeDef *type)
{
  return CANHandlers[CAN_INDEX(type)];
}

/**
  * @brief  init can filter, start can, enable can rx interrupt
  * @param  CANHandlers pointer to a CAN_HandleTypeDef structure that contains
  *         the configuration information for the specified CAN.
  * @retval None
  */
void CanUserInit(CAN_TypeDef *type)
{
  CAN_HandleTypeDef* hcan = (type == CAN1 ? &hcan1 : &hcan2);
  CAN_FilterTypeDef  can_filter;
  uint8_t can_index = CAN_INDEX(hcan->Instance);
  CANHandlers[can_index] = hcan;
  if(CANHandlers[can_index]->Instance == CAN2)
  {
    can_filter.FilterBank = 14;
    can_filter.SlaveStartFilterBank  = 14;          // only meaningful in dual can mode
  } else
  {
    can_filter.FilterBank = 0;
  }

  can_filter.FilterMode =  CAN_FILTERMODE_IDMASK;  // mask mode
  can_filter.FilterScale = CAN_FILTERSCALE_32BIT;
  can_filter.FilterIdHigh = 0;
  can_filter.FilterIdLow  = 0;
  can_filter.FilterMaskIdHigh = 0;
  can_filter.FilterMaskIdLow  = 0;                // set mask 0 to receive all can id
  can_filter.FilterFIFOAssignment = CAN_RX_FIFO0;
  can_filter.FilterActivation = ENABLE;           // enable can filter


  HAL_CAN_ConfigFilter(CANHandlers[can_index], &can_filter);        // init can filter
  HAL_CAN_Start(CANHandlers[can_index]);                          // start can

  HAL_CAN_ActivateNotification(CANHandlers[can_index], CAN_IT_RX_FIFO0_MSG_PENDING);

}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  CAN_RxHeaderTypeDef rx_header;
  uint8_t             rx_data[8];
  HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data);
  if(hcan->Instance == CAN1)
  {
    MotorCANCallback(rx_header.StdId, rx_data);
  }
  else if(hcan->Instance == CAN2)
  {
    GlobalDataCommutation(rx_header.StdId, rx_data);
  }
}

void SetChasissSpeed(int16_t v1, int16_t v2, int16_t v3, int16_t v4)
{
  uint8_t i = 0;

  memcpy(&cs_command_se_buff[i], &v1, 2);
  i += 2;
  memcpy(&cs_command_se_buff[i], &v2, 2);
  i += 2;
  memcpy(&cs_command_se_buff[i], &v3, 2);
  i += 2;
  memcpy(&cs_command_se_buff[i], &v4, 2);
  i += 2;

  SendControlData(SET_RPM, cs_command_se_buff, ChassisSeBuffLen);
}

void ControlVisionSystem(int8_t start_tracking, int8_t tracking_mod, int8_t aim_type, int16_t aim_distance)
{
  uint8_t i = 0;

  memcpy(&vision_system_se_buff[i], &start_tracking, 1);
  i += 1;
	memcpy(&vision_system_se_buff[i], &tracking_mod, 1);
  i += 1;
	memcpy(&vision_system_se_buff[i], &aim_type, 1);
  i += 1;
  memcpy(&vision_system_se_buff[i], &aim_distance, 2);
  i += 2;

  SendControlData(VISION_SET_TRACKING_MOD, vision_system_se_buff, VSSeBuffLen);
}

void ControlAutoChassis(uint8_t action, uint16_t data)
{
  uint8_t i = 0;

  memcpy(&at_cs_se_buff[i], &action, 1);
  i += 1;
  memcpy(&at_cs_se_buff[i], &data, 2);
  i += 2;

  SendControlData(AUTO_CHASISS_CONTROL, at_cs_se_buff, ATCSSeBuffLen);
}

void SendControlData(uint32_t cmd_id, uint8_t * td_data_point, uint8_t len)
{
  CAN_TxHeaderTypeDef tx_couldheader;
  uint32_t TX_MailBOX = CAN_TX_MAILBOX0;

  tx_couldheader.StdId = CAN_CMD_MASK + cmd_id;
  tx_couldheader.IDE   = CAN_ID_STD;
  tx_couldheader.RTR   = CAN_RTR_DATA;
  tx_couldheader.DLC   = len;

  HAL_CAN_AddTxMessage(GetCANHandler(CAN2), &tx_couldheader, td_data_point, (uint32_t*)&TX_MailBOX);
}

