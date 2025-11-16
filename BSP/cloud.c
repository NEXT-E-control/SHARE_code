#include "cloud.h"
#include "imu.h"
#include "bsp_uart.h"
#include "DJI_Motor.h"
#include "cmsis_os.h"

/*ÍÓÂÝÒÇ*/
float Eular[3];//P O Y
extern uint8_t imu_status;
extern uint32_t imu_recive_time;
extern moto_measure_t Motor_Info[CloudMotorNum];
extern float Set_Cloud_Angle[2];
extern float pid_encoder_anglemap[2][3];
extern float pid_imu_map[2][3];
extern uint8_t CAN_Recive_Flag[3];
extern struct SAngle EularAngle;
extern float Motor_Feedback[2];
extern uint8_t turn_num;
uint8_t pid_switch = 0;
uint8_t Use_IMU_Feedback = 0;
__IO float cloud_anlge[2] = {180, 180};
float cloud_anlge_diff[2] = {0, 0};
uint8_t Cloud_Status = 0;
extern uint8_t turn_num_l;
void MoveCloud(uint8_t id, int32_t get, int32_t set, uint16_t speed);
float diffCloudAngle(uint8_t id);

void CloudInit()
{
  Cloud_Status = 0;
  Use_IMU_Feedback = 0;
  while(1)
  {
    if(CAN_Recive_Flag[MYaw] == 1 && CAN_Recive_Flag[MPitch] == 1
        && Set_Cloud_Angle[MYaw] != -1 && Set_Cloud_Angle[MPitch] != -1
      )
    {
#if (CloudDefaultAngleP == -1)
      cloud_anlge[MPitch] = Set_Cloud_Angle[MPitch] / AngleMultiplier;
#else
      Set_Cloud_Angle[MYaw] = Motor_Info[MYaw].angle;
      cloud_anlge_diff[MPitch] = CloudDefaultAngleP / AngleMultiplier - 180;
      MoveCloud(MPitch, Motor_Info[MPitch].angle, CloudDefaultAngleP, 10);
#endif
#if (CloudDefaultAngleY == -1)
      cloud_anlge[MYaw] = Set_Cloud_Angle[MYaw] / AngleMultiplier;
#else
      cloud_anlge_diff[MYaw] = CloudDefaultAngleY / AngleMultiplier - 180;
      MoveCloud(MYaw, Motor_Info[MYaw].angle, CloudDefaultAngleY, 20);
#endif

      break;
    }
    osDelay(10);
  }
  IMUInit();
  Cloud_Status = 1;
}

float absAngle(int32_t angle)
{
  float result;
  if(angle > 8191)
  {
    result = angle - 8191;
  }
  else if(angle < 0)
  {
    result = 8191 + angle;
  }
  else
    result = angle;
  return result;
}

void MoveCloud(uint8_t id, int32_t get, int32_t set, uint16_t speed)
{
  int32_t diff = 0;
  uint16_t s, i;
  if(set - get < -4000)
  {
    diff = 8191 + (set - get);
    s = 1;
  }
  else if(set - get > 4000)
  {
    diff = -((set - get) - 8191);
    s = 0;
  }
  else
  {
    diff = set - get;

    if(set < get)
    {
      diff = -diff;
      s = 0;
    }
    else
      s = 1;
  }
  for(i = 0; i < diff; i += speed)
  {
    if(s == 1)
    {
      Set_Cloud_Angle[id] = absAngle(get + i);
    }
    else
    {
      Set_Cloud_Angle[id] = absAngle(get - i);
    }
    ExecCloudControl();
    osDelay(10);
  }
}

//·¶Î§0 - 360
void SetCloudAngle(float yaw, float pitch)
{
  if(yaw >= 360)
  {
    yaw = 360;
  }
  else if(yaw < 0)
  {
    yaw = 0;
  }
  if(pitch >= 360)
  {
    pitch = 360;
  }
  else if(pitch < 0)
  {
    pitch = 0;
  }
  Set_Cloud_Angle[MYaw] = yaw * AngleMultiplier;
  Set_Cloud_Angle[MPitch] = pitch * AngleMultiplier;
}

void ExecCloudControl()
{
  if(GetSystemRunTime() - imu_recive_time > 50)
  {
    imu_status = 0;
  }
  if(imu_status == 1 && Use_IMU_Feedback == 1)
  {
    //Eular[0] = (float)(EularAngle.Angle[1]) / 8.0f + 4095;
    Eular[2] = (float)(EularAngle.Angle[2]) / 8.0f + 4095;
    if(pid_switch == 0)
    {
      pid_switch = 1;
      PIDReset(pid_imu_map[MYaw][0], pid_imu_map[MYaw][1], pid_imu_map[MYaw][2], MYaw);
      //PIDReset(pid_imu_map[MPitch][0], pid_imu_map[MPitch][1], pid_imu_map[MPitch][2], MPitch);
      cloud_anlge_diff[MYaw] = Eular[2] / AngleMultiplier - cloud_anlge[MYaw];
      //cloud_anlge_diff[MPitch] =  Eular[0] / AngleMultiplier - cloud_anlge[MPitch];
      SetCloudAngle(diffCloudAngle(MYaw), diffCloudAngle(MPitch));
    }
    Motor_Feedback[MYaw] = Eular[2];
    Motor_Feedback[MPitch] = Motor_Info[MPitch].angle;
    //Motor_Feedback[MPitch] = Eular[0];
  }
  else
  {
    if(pid_switch == 1)
    {
      pid_switch = 0;
      PIDReset(pid_encoder_anglemap[MYaw][0], pid_encoder_anglemap[MYaw][1], pid_encoder_anglemap[MYaw][2], MYaw);
      //PIDReset(pid_encoder_anglemap[MPitch][0], pid_encoder_anglemap[MPitch][1], pid_encoder_anglemap[MPitch][2], MPitch);
#if (CloudDefaultAngleP == -1)
      cloud_anlge_diff[MPitch] = Motor_Info[MPitch].angle / AngleMultiplier - cloud_anlge[MPitch];
#else
      cloud_anlge_diff[MPitch] = CloudDefaultAngleP / AngleMultiplier - 180;
      cloud_anlge[MPitch] = Motor_Info[MPitch].angle / AngleMultiplier - cloud_anlge_diff[MPitch];
#endif
#if (CloudDefaultAngleY == -1)
      cloud_anlge_diff[MYaw] = Motor_Info[MYaw].angle / AngleMultiplier - cloud_anlge[MYaw];
#else
      cloud_anlge_diff[MYaw] = CloudDefaultAngleY / AngleMultiplier - 180;
      cloud_anlge[MYaw] = Motor_Info[MYaw].angle / AngleMultiplier - cloud_anlge_diff[MYaw];
#endif
      SetCloudAngle(diffCloudAngle(MYaw), diffCloudAngle(MPitch));
    }
    Motor_Feedback[MYaw] = Motor_Info[MYaw].angle;
    Motor_Feedback[MPitch] = Motor_Info[MPitch].angle;
  }
}

float diffCloudAngle(uint8_t id)
{
  float tmp;
	tmp = ABS_ANGLE(cloud_anlge[id] + cloud_anlge_diff[id]);
	cloud_anlge[id] = ABS_ANGLE(cloud_anlge[id]);
  return tmp;
}

void CloudAngleModel(float acc_x, float acc_y)
{
  if(Set_Cloud_Angle[MYaw] != -1 && Set_Cloud_Angle[MPitch] != -1)
  {
    cloud_anlge[MYaw] += acc_x / 300 + turn_num_l;
    cloud_anlge[MPitch] += (-acc_y) / 400;
	
#if (CloudDefaultAngleY != -1 && CloudYMaxAngle != -1 && CloudYMinAngle != -1)
    if(acc_x > 0 && cloud_anlge[MYaw] >= 180 + CloudPMaxAngle)
    {
      cloud_anlge[MYaw] = 180 + CloudPMaxAngle;
    }
    else if(acc_x < 0 && cloud_anlge[MYaw] <= 180 - CloudPMinAngle)
    {
      cloud_anlge[MYaw] = 180 - CloudPMinAngle;
    }
#endif

#if (CloudDefaultAngleP != -1 && CloudPMaxAngle != 25 && CloudPMinAngle != 35)
    if(acc_y > 0 && cloud_anlge[MPitch] >= 180 + CloudPMaxAngle)
    {
      cloud_anlge[MPitch] = 180 + CloudPMaxAngle;
    }
    else if(acc_y < 0 && cloud_anlge[MPitch] <= 180 - CloudPMinAngle)
    {
      cloud_anlge[MPitch] = 180 - CloudPMinAngle;
    }
#endif
			if(cloud_anlge[MPitch]<=144){
			cloud_anlge[MPitch]=144;
				}
			else if(cloud_anlge[MPitch]>=202){
			cloud_anlge[MPitch]=202;
				}
				
			SetCloudAngle(diffCloudAngle(MYaw), diffCloudAngle(MPitch));
			
  }
}
