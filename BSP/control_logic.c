#include "control_logic.h"
#include "bsp_uart.h"
#include "bsp_can.h"
#include "DJI_Motor.h"
#include "cloud.h"
#include "imu.h"
#include "gun.h"
#include "string.h"
#include "cmsis_os.h"
#include "arm_math.h"
#include "remote_control.h"
#include "adc.h"
uint8_t turn_num_l = 0;
uint8_t turn_num_r = 0;
float time_num = 0;
float time_control = 0;
uint8_t AmmunitionCover = 0;
extern rc_info_t RC;
extern uint32_t DBUS_Revice_Time;
extern uint8_t Command_Re_Buff[CommandReBuffLen];
extern uint8_t Command_Ch_Buff[CommandSeBuffLen];
extern uint8_t Cloud_Status;
extern uint8_t Gun_Status;
extern moto_measure_t Motor_Info[CloudMotorNum];
extern uint8_t Use_IMU_Feedback;

arm_pid_instance_f32 pid_chassis_w;
float pid_chassis_map[3] = {3.2, 0.02, 9};
uint8_t mouse_last_status[2] = {0, 0};
uint32_t mouse_last_press_time[2] = {0, 0};
uint8_t move_mode;
uint8_t move_mode_buf;
uint8_t speed_gear;
uint8_t car_speed_level;
int16_t car_now_speed[3];
int16_t car_set_speed[3];
int16_t wheel_speed[4];
command_t recived_cmd;
uint32_t vision_revice_time = 0;
uint32_t last_fire_time = 0;
uint32_t fire_interval = 1000;
uint8_t keys_last_status[2];
uint8_t vision_tracking_start;

uint16_t max_chassis_power = 40;
uint8_t robot_id = 0;
uint8_t game_progress = 0;
uint16_t stage_remain_time = 0;
uint16_t shooter_heat = 0;
float bullet_speed = 0;
uint8_t bullet_type = 0;
uint8_t shooter_id = 0;
uint8_t bullet_freq = 0;
uint16_t shooter_heat_speed_limit = 10;
uint16_t shooter_heat_cooling_limit = 20;
uint16_t shooter_heat_cooling_rate = 10;

float angle;

void KeyBoradControl(void);
void RcControl(void);
void VisionControl(void);
void MecanumWheelSpeedModel(int16_t speed_x, int16_t speed_y, int16_t speed_w);
void MecanumWheelRpmModel(int16_t v1, int16_t v2, int16_t v3, int16_t v4);
void HeadlessModel(int16_t set_speed_x, int16_t set_speed_y, uint16_t speed_w);
//t = 2000 / a / 100
#define Acceleration 70
#define OneBulletHeat 10
#define YSyncMaxSpeed 2800

void LinearAccelerate(int16_t set, uint8_t direction)
{
  if(set > 0)
  {
    if(set > car_now_speed[direction])
    {
      if(car_now_speed[direction] + Acceleration <= set)
      {
        car_now_speed[direction] += Acceleration;
      }
      else
      {
        car_now_speed[direction] = set;
      }
    }
    else
    {
      if(car_now_speed[direction] - Acceleration >= set)
      {
        car_now_speed[direction] -= Acceleration;
      }
      else
      {
        car_now_speed[direction] = set;
      }
    }
  }
  else
  {
    if(set < car_now_speed[direction])
    {
      if(car_now_speed[direction] - Acceleration >= set)
      {
        car_now_speed[direction] -= Acceleration;
      }
      else
      {
        car_now_speed[direction] = set;
      }
    }
    else
    {
      if(car_now_speed[direction] + Acceleration <= set)
      {
        car_now_speed[direction] += Acceleration;
      }
      else
      {
        car_now_speed[direction] = set;
      }
    }
  }
}

#define PowerFunction(x) ((61.3744f*x) - (0.1179f*x*x) - 187.4459f)

void PowerSpeedModel(void)
{
  if(RC.key.r == 1)
  {
    speed_gear = High_Speed_Gear;
  }
  else if(RC.key.v == 1)
  {
    speed_gear = Low_Speed_Gear;
  }
  if(RC.key.c == 1)
  {
    car_set_speed[SPEED_X] = 8000;
    car_set_speed[SPEED_Y] = 8000;
    car_set_speed[SPEED_W] = 8000;
  }
  else
  {
    //关联裁判系统
    car_set_speed[SPEED_X] = PowerFunction(max_chassis_power);
    car_set_speed[SPEED_Y] = PowerFunction(max_chassis_power);
    car_set_speed[SPEED_W] = PowerFunction(max_chassis_power) * 0.8f;
    if(speed_gear == Low_Speed_Gear)
    {
      car_set_speed[SPEED_X] = car_set_speed[SPEED_X] / 2;
      car_set_speed[SPEED_Y] = car_set_speed[SPEED_Y] / 2;
      car_set_speed[SPEED_W] = car_set_speed[SPEED_W] / 2;
    }
//------------------针对反小陀螺的变速小陀螺-----------------------------------
   /* if(move_mode == Rotated_Headless_Mod)
    {
			if(time_num<=150)
			{
				speed_gear = High_Speed_Gear;
				car_set_speed[SPEED_X] = car_set_speed[SPEED_X] * 0.4;
				car_set_speed[SPEED_Y] = car_set_speed[SPEED_Y] * 0.5;
				car_set_speed[SPEED_W] = car_set_speed[SPEED_W] * 1.4;
				time_num++;
				if(RC.key.w == 1 || RC.key.a == 1 || RC.key.s == 1 || RC.key.d == 1)
				{
					car_set_speed[SPEED_W] = car_set_speed[SPEED_W] * 0.6;
				}				
			}
				else if(time_num>150&&time_num<=200)
			{
				car_set_speed[SPEED_X] = 7500;
				car_set_speed[SPEED_Y] = 7500;
				car_set_speed[SPEED_W] = 7500;
				time_num++;
				if(RC.key.w == 1 || RC.key.a == 1 || RC.key.s == 1 || RC.key.d == 1)
				{
					car_set_speed[SPEED_W] = car_set_speed[SPEED_W] * 0.6;
				}
			}
				else
				{
					time_num=0;
				}
    }*/		
//------------------------------------------------------------------------------		
    if(move_mode == Rotated_Headless_Mod)
    {
				speed_gear = High_Speed_Gear;
				car_set_speed[SPEED_X] = car_set_speed[SPEED_X] * 0.4;
				car_set_speed[SPEED_Y] = car_set_speed[SPEED_Y] * 0.5;
				car_set_speed[SPEED_W] = car_set_speed[SPEED_W] * 1.4;

    }
		 if(move_mode == Normal_Headless_Mod)
    {
				car_set_speed[SPEED_X] = car_set_speed[SPEED_X] * 0.4;
				car_set_speed[SPEED_Y] = car_set_speed[SPEED_Y] * 0.5;
				car_set_speed[SPEED_W] = car_set_speed[SPEED_W] * 1.4;
				if(RC.key.w == 1 || RC.key.a == 1 || RC.key.s == 1 || RC.key.d == 1)
				{
					car_set_speed[SPEED_W] = car_set_speed[SPEED_W] * 0.6;
				}				
		}
		//恢复源代码须从旧程序复制粘贴 |-__-|
  }
}

void MoveControl(void)
{
#if (CloudDefaultAngleY != -1)
  uint8_t ChasissSyncToY = 0;
#endif
  if(RC.key.w == 1)
  {
    LinearAccelerate(car_set_speed[SPEED_X], SPEED_X);
  }
  else if(RC.key.s == 1)
  {
    LinearAccelerate(-car_set_speed[SPEED_X], SPEED_X);
  }
  else
  {
    LinearAccelerate(0, SPEED_X);
  }

  if(RC.key.shift == 1)
  {
    move_mode = Rotated_Headless_Mod;//陀螺模式
  }
  else if(RC.key.ctrl==1&&RC.key.f == 1)
  {
    move_mode = Normal_Headless_Mod;//无头吊射模式
  }
  else if(RC.key.f == 1)
  {
    move_mode = Translation_Mod;//底盘跟随模式
  }

  if(move_mode == Normal_Mod)
  {
    Use_IMU_Feedback = 0;
    move_mode_buf = SPEED_W;
    LinearAccelerate(0, SPEED_Y);
  }
  else if(move_mode == Normal_Headless_Mod)
  {
    move_mode_buf = SPEED_Y;
    if(RC.key.a == 1)
    {
      LinearAccelerate(-car_set_speed[move_mode_buf], move_mode_buf);
    }
    else if(RC.key.d == 1)
    {
      LinearAccelerate(car_set_speed[move_mode_buf], move_mode_buf);
    }
    else
    {
      LinearAccelerate(0, move_mode_buf);
    }
    if(RC.key.ctrl == 1)
    {
#if (CloudDefaultAngleY != -1)
      ChasissSyncToY = 1;
      Use_IMU_Feedback = 1;
#endif
    }
    else
    {
      LinearAccelerate(0, SPEED_W);
      Use_IMU_Feedback = 0;
    }
  }
  else if(move_mode == Translation_Mod)
  {
    move_mode_buf = SPEED_Y;
#if (CloudDefaultAngleY != -1)
    Use_IMU_Feedback = 1;
    ChasissSyncToY = 1;
#else
    Use_IMU_Feedback = 0;
#endif
  }
#if (CloudDefaultAngleY != -1)
  else if(move_mode == Rotated_Headless_Mod)
  {
    Use_IMU_Feedback = 1;
    move_mode_buf = SPEED_Y;
    LinearAccelerate(car_set_speed[SPEED_W], SPEED_W);//car_set_speed[SPEED_W]
    if(RC.key.a == 1)
    {
      LinearAccelerate(-car_set_speed[move_mode_buf], move_mode_buf);
    }
    else if(RC.key.d == 1)
    {
      LinearAccelerate(car_set_speed[move_mode_buf], move_mode_buf);
    }
    else
    {
      LinearAccelerate(0, move_mode_buf);
    }
  }
#endif

  if(move_mode != Rotated_Headless_Mod && move_mode != Normal_Headless_Mod)
  {
    if(RC.key.a == 1)
    {
      if(move_mode == Normal_Mod && RC.key.s == 1)
      {
        LinearAccelerate(-car_set_speed[move_mode_buf], move_mode_buf);
      }
      else
      {
        LinearAccelerate(car_set_speed[move_mode_buf], move_mode_buf);
      }
    }
    else if(RC.key.d == 1)
    {
      if(move_mode == Normal_Mod && RC.key.s == 1)
      {
        LinearAccelerate(car_set_speed[move_mode_buf], move_mode_buf);
      }
      else {
        LinearAccelerate(-car_set_speed[move_mode_buf], move_mode_buf);
      }
    }
    else
    {
      if(move_mode_buf != SPEED_W)
      {
        LinearAccelerate(0, move_mode_buf);
      }
    }
  }

#if (CloudDefaultAngleY != -1)
  if(ChasissSyncToY == 1)
  {
    car_now_speed[SPEED_W] = arm_pid_f32(&pid_chassis_w, -CalculateMinimumAngle(Motor_Info[MYaw].angle, CloudDefaultAngleY));
    if(car_now_speed[SPEED_W] >= YSyncMaxSpeed)
    {
      car_now_speed[SPEED_W] = YSyncMaxSpeed;
    } else if(car_now_speed[SPEED_W] < 0 && car_now_speed[SPEED_W] <= -YSyncMaxSpeed)
    {
      car_now_speed[SPEED_W] = -YSyncMaxSpeed;
    }
  }
#endif

  if(move_mode == Normal_Headless_Mod || move_mode == Rotated_Headless_Mod)
  {
    HeadlessModel(car_now_speed[SPEED_X], car_now_speed[SPEED_Y], car_now_speed[SPEED_W]);
  }
  else
  {
    MecanumWheelSpeedModel(car_now_speed[SPEED_X], car_now_speed[SPEED_Y], car_now_speed[SPEED_W]);
  }
	if(RC.key.x == 1)
  { 
		time_control=1;
		
  }
	else if(time_control==1)
  { 
		
			 if(time_num<=180)
		{
				time_num++;
				turn_num_l=1;
		}
		else
		{
				time_num = 0;
				turn_num_l = 0;
				time_control = 0;
		}
	}
	else if(RC.key.q == 1)
  {
    turn_num_l=1;
  }
  else if(RC.key.e == 1)
  {
    turn_num_r=-1;
  }
	else
	{
		turn_num_l=0;
		turn_num_r=0;
	}

}

void FireControl(void)
{
  if(RC.mouse.press_r == 0) {
    StopFire(0);
  }
  else
  {
    if(mouse_last_status[0] == 0)
    {
      StartFire();
      mouse_last_press_time[0] = GetSystemRunTime();
      AddPulsatorAngle(1);
      last_fire_time = GetSystemRunTime();
      fire_interval = 0;
    }
    else
    {
      if(GetSystemRunTime() - mouse_last_press_time[0] >=
          ((OneBulletHeat * 1000) / shooter_heat_cooling_rate))
      {
        mouse_last_press_time[0] = GetSystemRunTime();
        fire_interval = (1000 * OneBulletHeat) / shooter_heat_cooling_rate;
        StartFire();
      }
      else
      {
        StopFire(1);
      }
    }
  }

  if(RC.mouse.press_l == 0) {
    if(mouse_last_status[1] == 1)
    {
      StopFire(1);
    }
    else
    {
      StopFire(0);
    }
  }
  else
  {
    if((shooter_heat_cooling_limit - shooter_heat) / OneBulletHeat > 0)
    {
      StartFire();
    }
    else
    {
      StopFire(1);
    }
    fire_interval = 55;//射频调节，参数越小，射频越高
  }
  if(fire_interval != 0 && GetSystemRunTime() - last_fire_time >= fire_interval)
  {
    AddPulsatorAngle(1);
    last_fire_time = GetSystemRunTime();
  }
  mouse_last_status[0] = RC.mouse.press_r;
  mouse_last_status[1] = RC.mouse.press_l;
}

void KeyBoradControl(void)
{
  PowerSpeedModel();
  MoveControl();
  FireControl();
  if(RC.key.f == 0 && keys_last_status[0] == 1)
  {
    vision_tracking_start = vision_tracking_start == 0 ? 1 : 0;
    ControlVisionSystem(vision_tracking_start, 0, 0, 0);
  }

  keys_last_status[0] = RC.key.f;

  CloudAngleModel(-RC.mouse.x-turn_num_r, -RC.mouse.y);

  if(switch_is_mid(RC.rc.s1))
  {
    SetFRISpeed(0);
    FrictionStop();
    SetAmmunitionCover(0);
  }
  else if(switch_is_up(RC.rc.s1))
  {
    SetFRISpeed(shooter_heat_speed_limit);
    FrictionStart();
    SetAmmunitionCover(AmmunitionCover);
  }
  else if(switch_is_down(RC.rc.s1))
  {
    SetFRISpeed(0);
    FrictionStop();
    SetAmmunitionCover(1);
  }
  Laser_ON;
	if(RC.key.b == 1)
	{
		AmmunitionCover=1;
	}
	else if(RC.key.g == 1)
	{
		AmmunitionCover=0;
	}

}

void ControlLogicInit(void)
{
  DBUSInit(DBUS_HUART);
  BSP_UART_Enable_IDLE_DMA_Receive(CommandUART, Command_Re_Buff, CommandReBuffLen);
  BSP_UART_Enable_IDLE_DMA_Receive(CSCommandUART, Command_Ch_Buff, CommandReBuffLen);
  memset(car_now_speed, 0, sizeof(car_now_speed));
  memset(wheel_speed, 0, sizeof(wheel_speed));
  car_speed_level = 0;
  vision_tracking_start = 0;
  speed_gear = Low_Speed_Gear;
  move_mode = Translation_Mod;
  pid_chassis_w.Kp = pid_chassis_map[0];
  pid_chassis_w.Ki = pid_chassis_map[1];
  pid_chassis_w.Kd = pid_chassis_map[2];
  arm_pid_init_f32(&pid_chassis_w, 1);
  while(1)
  {
    if(Cloud_Status == 1)
    {
      break;
    }
    osDelay(100);
  }
}

void CPIDCheck(void)
{
  if(pid_chassis_map[0] != pid_chassis_w.Kp || pid_chassis_map[1] != pid_chassis_w.Ki || pid_chassis_map[2] != pid_chassis_w.Kd)
  {
    pid_chassis_map[0] = pid_chassis_w.Kp;
    pid_chassis_map[1] = pid_chassis_w.Ki;
    pid_chassis_map[2] = pid_chassis_w.Kd;
    arm_pid_reset_f32(&pid_chassis_w);
    arm_pid_init_f32(&pid_chassis_w, 1);
  }
}

void ExecControlLogic(void)
{
  PIDCheck();//开发完成时删除
  CPIDCheck();//开发完成时删除
  if(GetSystemRunTime() - DBUS_Revice_Time > 100 * 10 ) // 如果定时计数器操作1s还没有被清零，说明DBUS通讯出现了中断
  {
    RC.available = 0; //标记接收数据不可用
    MecanumWheelSpeedModel(0, 0, 0);
  }
  if(RC.available == 0x01)//DBUS数据
  {
    if(switch_is_up(RC.rc.s2))
    {
      KeyBoradControl();
    }
    else if(switch_is_mid(RC.rc.s2) || switch_is_down(RC.rc.s2))
    {
      RcControl();
    }
    VisionControl();
  }
  SetChasissSpeed(wheel_speed[0], wheel_speed[1], wheel_speed[2], wheel_speed[3]);
}

void RcControl(void)
{
  if(switch_is_mid(RC.rc.s1))
  {
    StopFire(1);
    FrictionStop();
    SetFRISpeed(0);
    SetAmmunitionCover(0);
    Laser_OFF;
  }
  else if(switch_is_up(RC.rc.s1))
  {
    FrictionStart();
    StartFire();
    SetFRISpeed(shooter_heat_speed_limit);
    SetAmmunitionCover(0);
    if(GetSystemRunTime() - last_fire_time >= 500)
    {
      AddPulsatorAngle(1);
      last_fire_time = GetSystemRunTime();
    }
    Laser_ON;
  }
  else if(switch_is_down(RC.rc.s1))
  {
    StopFire(1);
    FrictionStop();
    SetFRISpeed(0);
    SetAmmunitionCover(1);
    Laser_OFF;
  }

  Use_IMU_Feedback = 0;

  if(switch_is_mid(RC.rc.s2))
  {
    MecanumWheelSpeedModel((RC.rc.ch4 - RC.rc.ch4_offset) * 3, (RC.rc.ch3_offset - RC.rc.ch3) * 3, 0);
    CloudAngleModel((RC.rc.ch1_offset - RC.rc.ch1), (RC.rc.ch2 - RC.rc.ch2_offset)); //ch1 ch2 1684 - 364
  }
  else if(switch_is_down(RC.rc.s2))
  {
    MecanumWheelSpeedModel((RC.rc.ch4 - RC.rc.ch4_offset) * 3, 0, (RC.rc.ch3_offset - RC.rc.ch3) * 3);
    CloudAngleModel((RC.rc.ch1_offset - RC.rc.ch1), (RC.rc.ch2 - RC.rc.ch2_offset));
  }
}

void VisionControl(void)
{
  uint8_t all_recive_fail = 1;
  if(GetSystemRunTime() - vision_revice_time > 50 * 10)
  {
    recived_cmd.cloud_flag = 0x00; //标记接收数据不可用
  }
  if(recived_cmd.cloud_flag == 0x01)
  {
    CloudAngleModel(recived_cmd.cloud_x_offset, recived_cmd.cloud_y_offset);
    all_recive_fail = 0;
  }
  if(all_recive_fail == 1)
  {
    recived_cmd.flag = 0x00;
  }
}

/*
* 功能：麦克纳姆轮运动学模型(麦克纳姆轮呈‘米’字形排列)
*       将小车的速度分解成每个轮子的速度
*
*       传入参数 speed_x speed_y 单位为 M/s     speed_w单位为 弧度每秒
*20190916  CRP
*参考：
*/
void MecanumWheelSpeedModel(int16_t speed_x, int16_t speed_y, int16_t speed_w)
{
  float v1 = 0, v2 = 0, v3 = 0, v4 = 0;
  float K = 1; // K=abs(Xn)+abs(Yn) Xn Yn表示麦轮的安装坐标
//	float r_1 = 6.5574;//   6.5574= 1/0.1525 (麦克纳姆轮的直径为 152.5mm)

  //如果说传入的参数是转速 RPM单位
  if((speed_x < 5) && (speed_x > -5)) speed_x = 0;
  if((speed_y < 5) && (speed_y > -5)) speed_y = 0;
  if((speed_w < 5) && (speed_w > -5)) speed_w = 0;

  v1 = speed_x - speed_y - K * speed_w;
  v2 = speed_x + speed_y - K * speed_w;
  v3 = -(speed_x - speed_y + K * speed_w);
  v4 = -(speed_x + speed_y + K * speed_w);

  MecanumWheelRpmModel(v1, v2, v3, v4);
}


void MecanumWheelRpmModel(int16_t v1, int16_t v2, int16_t v3, int16_t v4)
{
  wheel_speed[0] = v1;
  wheel_speed[1] = v2;
  wheel_speed[2] = v3;
  wheel_speed[3] = v4;
}

#define ABS_ANGLE_Q16(x)  ((x>8191)? (8191 - x) : ((x<0) ? (8191 + x) : (x)))
void HeadlessModel(int16_t set_speed_x, int16_t set_speed_y, uint16_t speed_w)
{
  //无头模式
  float speed_x, speed_y;
#if (CloudDefaultAngleY != -1)
  angle = ABS_ANGLE_Q16(Motor_Info[MYaw].angle - CloudDefaultAngleY);
#else
  angle = Motor_Info[MYaw].angle;
#endif

  angle = angle / AngleMultiplier * 0.01745f; //(3.14f / 180);
  speed_y = arm_sin_f32(angle) * set_speed_x * 3;
  speed_x = arm_cos_f32(angle) * set_speed_x * 3;

  speed_x += arm_sin_f32(angle) * set_speed_y * 3;
  speed_y -= arm_cos_f32(angle) * set_speed_y * 3;
#if (CloudDefaultAngleY != -1)
  MecanumWheelSpeedModel(speed_x, speed_y, speed_w);
#else
  MecanumWheelSpeedModel(speed_x, speed_y, 0);
#endif
}

void GlobalDataCommutation(uint32_t m_id, uint8_t *rx_data)
{
  uint8_t *pack_point = rx_data;
  if(m_id > CAN_CMD_MASK)
    switch(m_id - CAN_CMD_MASK)
    {
    case STATUS_DATA:
      memcpy(&max_chassis_power, pack_point, 2);
      pack_point += 2;
      memcpy(&shooter_heat_speed_limit, pack_point, 2);
      pack_point += 2;
      memcpy(&shooter_heat_cooling_limit, pack_point, 2);
      pack_point += 2;
      memcpy(&shooter_heat_cooling_rate, pack_point, 2);
      break;
    case HEAT_DATA:
      memcpy(&shooter_heat, pack_point, 2);
      break;
    case SHOOT_DATA:
      bullet_type = *pack_point;
      pack_point++;
      shooter_id = *pack_point;
      pack_point++;
      bullet_freq = *pack_point;
      pack_point++;
      memcpy(&bullet_speed, pack_point, 4);
      break;
    case MATCH_STATUS_DATA:
      memcpy(&robot_id, pack_point, 1);
      pack_point += 1;
      memcpy(&game_progress, pack_point, 1);
      pack_point += 1;
      memcpy(&stage_remain_time, pack_point, 2);
      break;
    case SET_CLOUD_ANGLE:
      memcpy(&recived_cmd.cloud_x_offset, pack_point, 4);
      pack_point += 4;
      memcpy(&recived_cmd.cloud_y_offset, pack_point, 4);
      recived_cmd.flag = 0x01;
      recived_cmd.cloud_flag = 0x01;
      vision_revice_time = GetSystemRunTime();
      break;
    default:
      break;
    }
}

void DJIMotorWriteDataInBuff(uint8_t *data_point, uint16_t pack_offset)
{
  uint8_t *pack_point;
  float tmp1, tmp2, tmp3;
  pack_point = &data_point[pack_offset];
  recived_cmd.cmd = *pack_point;
  recived_cmd.flag = 0x01;
  pack_point++;

  switch(recived_cmd.cmd)
  {
  case SET_PID:
    memcpy(&tmp1, pack_point, 4);
    pack_point += 4;
    memcpy(&tmp2, pack_point, 4);
    pack_point += 4;
    memcpy(&tmp3, pack_point, 4);
    pack_point += 4;
    if(*pack_point < 3) // 0-2 Y轴 P轴 波轮
    {
      if(*pack_point == 0)
      {
        SetChassissPID(tmp1, tmp2, tmp3, *pack_point + 4); //转发Y轴PID参数到底盘
      }
      else
      {
        PIDReset(tmp1, tmp2, tmp3, *pack_point);
      }
    }
    else
    {
      SetChassissPID(tmp1, tmp2, tmp3, *pack_point - 3);
    }
    break;
  default:
    break;
  }
}
