#include "DJI_Motor.h"
#include "bsp_can.h"
#include <string.h>
#include "arm_math.h"
#include "cmsis_os.h"

arm_pid_instance_f32 pid_cloudspd[5];
arm_pid_instance_f32 pid_cloudangle[CloudMotorNum];
int16_t pid_out_left=0;
int16_t pid_out_right=0;
extern float left_friction_speed;
extern float right_friction_speed;
float pid_output[5];
//0 y轴
//1 p轴
//2 波轮电机
//uint32_t maxout, uint32_t intergral_limit
uint32_t pid_out_map[CloudMotorNum] = {
  24000,
  24000,
  //8000,
  //8000,
  30000
};
// 	kp,  	ki,  	kd 编码器PID
float pid_encoder_spdmap[5][3] =
{
	{235, 0.05, 130},//{230, 0, 0.1},//{55, 0.008, 135},
	{275, 0.1, 5},//{300, 0.00003, 90}
  {15, 0, 1},
  {10, 0.5, 0},
  {10, 0.5, 0}
};
float pid_encoder_anglemap[CloudMotorNum][3] =
{
	{0.5, 0, 0.5},
	{0.4, 0, 0},
  {0.4, 0, 0.03}
};
//陀螺仪PID
float pid_imu_map[2][3] =
{
  {0.4, 0, 0.09},
  {0.1, 0, 0.01}
};
float Set_Cloud_Angle[2] = {-1, -1};
float pid_tmp;

extern int32_t Pulsator_Now_Angle;

int32_t actual_pulsator_angle = 0;
uint32_t pulsator_protect_time = 0;
uint8_t pulsator_protect_flag = 0, pulsator_over_current_count = 0;

moto_measure_t Motor_Info[5] = {0};
float Motor_Feedback[2];

CAN_HandleTypeDef *motor_hcan;
uint8_t CAN_Recive_Flag[5] = {0};
uint32_t CAN_Recive_Time[5] = {0};

float yaw_speed_expect, pitch_speed_expect, pulsator_speed_expect;

void MotorCANCallback(uint32_t m_id, uint8_t *rx_data)
{
  uint8_t moto_id;
  //电机上报数据频率为1KHZ
  switch(m_id)
  {
  case CAN_6020Moto1_ID:
  case CAN_6020Moto2_ID:
  {
    moto_id = m_id - CAN_6020Moto1_ID;
    GetMotoMeasure(moto_id, rx_data);
    CAN_Recive_Time[moto_id] = GetSystemRunTime();
    if(CAN_Recive_Flag[moto_id] == 0)
    {
      CAN_Recive_Flag[moto_id] = 1;
    }
  }
  break;
  case CAN_3510Moto1_ID:
	case CAN_3510Moto2_ID:
	case CAN_3510Moto3_ID:
    moto_id = m_id - CAN_3510Moto1_ID + 2;
    GetMotoMeasure(moto_id, rx_data);
    CAN_Recive_Time[moto_id] = GetSystemRunTime();
    if(CAN_Recive_Flag[moto_id] == 0)
    {
      CAN_Recive_Flag[moto_id] = 1;
    }
    break;
  default:
    break;
  }
}


void GetMotoMeasure(uint8_t id, uint8_t* RxData)
{
  moto_measure_t *ptr = &Motor_Info[id];

  ptr->last_angle = ptr->angle;
  ptr->angle = (uint16_t)(RxData[0] << 8 | RxData[1]) ; //电机转角

  ptr->real_current  = (int16_t)(RxData[2] << 8 | RxData[3]);
  ptr->speed_rpm = ptr->real_current;

  ptr->given_current = (int16_t)(RxData[4] << 8 | RxData[5]) / -5;
  ptr->Temp = RxData[6];

  if(ptr->angle - ptr->last_angle > 4096)
    ptr->round_cnt --;
  else if (ptr->angle - ptr->last_angle < -4096)
    ptr->round_cnt ++;
  ptr->total_angle = ptr->round_cnt * 8192 + ptr->angle;

}

void SetCloudMotorVoltage(uint8_t id_range, int16_t v1, int16_t v2, int16_t v3, int16_t v4)
{
  CAN_TxHeaderTypeDef tx_couldheader;
  uint8_t             tx_coulddata[8];
  uint32_t TX_MailBOX = CAN_TX_MAILBOX0;

  tx_couldheader.StdId = (id_range == 0) ? (0x1ff) : (0x200);
  tx_couldheader.IDE   = CAN_ID_STD;
  tx_couldheader.RTR   = CAN_RTR_DATA;
  tx_couldheader.DLC   = 8;

  tx_coulddata[0] = (v1 >> 8) & 0xff;
  tx_coulddata[1] =    (v1) & 0xff;
  tx_coulddata[2] = (v2 >> 8) & 0xff;
  tx_coulddata[3] =    (v2) & 0xff;
  tx_coulddata[4] = (v3 >> 8) & 0xff;
  tx_coulddata[5] = (v3) & 0xff;
  tx_coulddata[6] = (v4 >> 8) & 0xff;
  tx_coulddata[7] =  (v4) & 0xff;


  HAL_CAN_AddTxMessage(motor_hcan, &tx_couldheader, tx_coulddata, (uint32_t*)&TX_MailBOX);
}

void DJICloudMotorInit(void)
{
  uint8_t i, count;
  for(i = 0; i < 5; i++)
  {
    pid_cloudspd[i].Kp = pid_encoder_spdmap[i][0];
    pid_cloudspd[i].Ki = pid_encoder_spdmap[i][1];
    pid_cloudspd[i].Kd = pid_encoder_spdmap[i][2];
    arm_pid_init_f32(&pid_cloudspd[i], 1);
    pid_cloudangle[i].Kp = pid_encoder_anglemap[i][0];
    pid_cloudangle[i].Ki = pid_encoder_anglemap[i][1];
    pid_cloudangle[i].Kd = pid_encoder_anglemap[i][2];
    arm_pid_init_f32(&pid_cloudangle[i], 1);
    CAN_Recive_Flag[i] = 0;
  }
  motor_hcan = GetCANHandler(CAN1);
  while(1)
  {
    count = 0;
    for(i = 0; i < 5; i++)
    {
			CAN_Recive_Flag[i] = 1;//模块测试专用，强制使标志位置为1，模块测试完成务必屏蔽
      if(CAN_Recive_Flag[i] == 1)
      {
        count++;
      }
    }
    if(count == 5)
    {
      break;
    }
    osDelay(10);
  }
  yaw_speed_expect = 0;
  pitch_speed_expect = 0;
  pulsator_speed_expect = 0;
  Set_Cloud_Angle[MYaw] = Motor_Info[MYaw].angle;
  Set_Cloud_Angle[MPitch] = Motor_Info[MPitch].angle;
}

void PulsatorProtect(void)
{
  if(Motor_Info[MPulsator].given_current <= -600)
  {
    pulsator_over_current_count++;
    if(pulsator_over_current_count >= 100 && pulsator_protect_flag == 0)
    {
      actual_pulsator_angle = Motor_Info[MPulsator].total_angle - 16000;
			pulsator_protect_flag = 1;
			pulsator_protect_time = GetSystemRunTime();
    }
  }
  else if(pulsator_protect_flag != 1 || GetSystemRunTime() - pulsator_protect_time >= 300)
  {
    actual_pulsator_angle = Pulsator_Now_Angle;
    pulsator_over_current_count = 0;
		pulsator_protect_flag = 0;
  }
}

void DJIMotorControl(void)
{
  uint8_t i;
  uint32_t now;

  now = GetSystemRunTime();
//-------独立模块测试须屏蔽以下循环------------------------
//  for(i = 0; i < CloudMotorNum; i++)
//  {
//    if(now - CAN_Recive_Time[i] > 200)//电机CAN超时离线
//    {
//      CAN_Recive_Flag[i] = 0;
//      HAL_GPIO_TogglePin(LED_GREEN_GPIO_Port, LED_GREEN_Pin);
//    }
//  }
//--------------------------------------------------------
	PulsatorProtect();
  yaw_speed_expect = PIDCalc(MYaw, Motor_Feedback[MYaw], Set_Cloud_Angle[MYaw], CloudAngleMod);
  pitch_speed_expect = PIDCalc(MPitch, Motor_Feedback[MPitch], Set_Cloud_Angle[MPitch], CloudAngleMod);
  pulsator_speed_expect = PIDCalc(MPulsator, Motor_Info[MPulsator].total_angle, actual_pulsator_angle, PulsatorAngleMod);

  PIDCalc(MYaw, Motor_Info[MYaw].speed_rpm, yaw_speed_expect, SpeedMod);
  PIDCalc(MPitch, Motor_Info[MPitch].speed_rpm, pitch_speed_expect, SpeedMod);
  PIDCalc(MPulsator, Motor_Info[MPulsator].speed_rpm, pulsator_speed_expect, SpeedMod);

	pid_out_left=arm_pid_f32(&pid_cloudspd[3], left_friction_speed-Motor_Info[3].speed_rpm);
	pid_out_right=arm_pid_f32(&pid_cloudspd[4], right_friction_speed-Motor_Info[4].speed_rpm);
  SetCloudMotorVoltage(0, pid_output[MYaw], pid_output[MPitch], 0, 0);
  SetCloudMotorVoltage(1, pid_output[MPulsator], pid_out_left, pid_out_right, 0);
}

float CalculateMinimumAngle(float get, float set)
{
  if(set - get < -4000)//0 - 8191 = -8191 8191 -> 0
  {
    return 8191 + (set - get);
  }
  else if(set - get > 4000)//8191 - 0 = 8191 0 -> 8191     7900 - 10 = 7890
  {
    return (set - get) - 8191;
  }
  return set - get;
}

/**
    *@bref. calculate delta PID and position PID
    *@param[in] set： target
    *@param[in] real	measure
    */
float PIDCalc(uint8_t id, float get, float set, uint8_t mode)
{
  if(mode == CloudAngleMod) //外环角度环
  {
    if(set < 0)
    {
      pid_tmp = 0;
      pid_output[id] = 0;
      return -1;
    }
    pid_tmp = CalculateMinimumAngle(get, set);
    pid_output[id] = arm_pid_f32(&pid_cloudangle[id], pid_tmp);
  }
  else if(mode == PulsatorAngleMod) //外环角度环
  {
    pid_tmp = set - get;
    pid_output[id] = arm_pid_f32(&pid_cloudangle[id], pid_tmp);
  }
  else   //内环速度环
  {
    pid_tmp = set - get;
    pid_output[id] = arm_pid_f32(&pid_cloudspd[id], pid_tmp);
  }

  ABSLimit(&pid_output[id], pid_out_map[id]);

  return pid_output[id];
}

void ABSLimit(float *a, float ABS_MAX)
{
  if(*a > ABS_MAX)
    *a = ABS_MAX;
  if(*a < -ABS_MAX)
    *a = -ABS_MAX;
}

//中途更改参数设定
void PIDReset(float kp, float ki, float kd, uint8_t motor_id)
{
  pid_cloudangle[motor_id].Kp = kp;
  pid_cloudangle[motor_id].Ki = ki;
  pid_cloudangle[motor_id].Kd = kd;
  arm_pid_reset_f32(&pid_cloudangle[motor_id]);
  arm_pid_init_f32(&pid_cloudangle[motor_id], 1);
}

void PIDCheck(void)
{
  for(uint8_t i = 0; i < 3; i++)
  {
    if(pid_encoder_anglemap[i][0] != pid_cloudangle[i].Kp || pid_encoder_anglemap[i][1] != pid_cloudangle[i].Ki || pid_encoder_anglemap[i][2] != pid_cloudangle[i].Kd)
    {
      pid_encoder_anglemap[i][0] = pid_cloudangle[i].Kp;
      pid_encoder_anglemap[i][1] = pid_cloudangle[i].Ki;
      pid_encoder_anglemap[i][2] = pid_cloudangle[i].Kd;
      arm_pid_reset_f32(&pid_cloudangle[i]);
      arm_pid_init_f32(&pid_cloudangle[i], 1);
    }
    if(pid_encoder_spdmap[i][0] != pid_cloudspd[i].Kp || pid_encoder_spdmap[i][1] != pid_cloudspd[i].Ki || pid_encoder_spdmap[i][2] != pid_cloudspd[i].Kd)
    {
      pid_encoder_spdmap[i][0] = pid_cloudspd[i].Kp;
      pid_encoder_spdmap[i][1] = pid_cloudspd[i].Ki;
      pid_encoder_spdmap[i][2] = pid_cloudspd[i].Kd;
      arm_pid_reset_f32(&pid_cloudspd[i]);
      arm_pid_init_f32(&pid_cloudspd[i], 1);
    }
  }
}
