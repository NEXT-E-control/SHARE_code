#include "tim.h"
#include "gun.h"
#include "DJI_Motor.h"
#include "cmsis_os.h"
#include "gpio.h"

void PWMInit(void);
void UpdateFrictionPWM(void);
void UpdateFrictionCAN(void);
float left_friction_speed=0;
float right_friction_speed=0;
extern moto_measure_t Motor_Info[CloudMotorNum];

static uint16_t fire_speed_map[4][2] = {{PWM_Min_Duty_Cycle, PWM_Min_Duty_Cycle}, {800, 800}, {800, 800}, {800, 800}};

uint32_t friction_start_time = 0;
uint16_t fri_now_speed[2] = {0};
int32_t Pulsator_Now_Angle;
uint8_t fire_status = 0;
uint8_t Flag_protect = 0;
uint8_t friction_status = 0;
uint8_t last_fire_speed = 0;
uint8_t ammunition_cover_status = 1;
uint8_t fri_speed_id = 0;
uint8_t Gun_Status = 0;
GPIO_PinState bullet_switch_last_status = GPIO_PIN_SET;
GPIO_PinState bullet_switch_now_status = GPIO_PIN_SET;
uint8_t shooting_bullet = 0;
extern uint32_t mouse_last_press_time[2];

//初始化PWM通道
void PWMInit(void)
{
  HAL_TIM_PWM_Start(&FRI_PWM, FRI_L_PWM_CHANNEL);//FRI_L
  HAL_TIM_PWM_Start(&FRI_PWM, FRI_R_PWM_CHANNEL);//FRI_R
  HAL_TIM_PWM_Start(&Ammunition_Cover_PWM, Ammunition_Cover_PWM_CHANNEL);
}

void GunInit()
{
  Gun_Status = 0;
  PWMInit();
  __HAL_TIM_SetCompare(&FRI_PWM, FRI_L_PWM_CHANNEL, PWM_Min_Duty_Cycle);
  __HAL_TIM_SetCompare(&FRI_PWM, FRI_R_PWM_CHANNEL, PWM_Min_Duty_Cycle);
  Pulsator_Now_Angle = Motor_Info[MPulsator].total_angle;
  SetAmmunitionCover(0);
  Gun_Status = 1;
}

void SetFRISpeed(uint16_t heat_speed_limit)
{
  if(heat_speed_limit == 0)
  {
    fri_speed_id = 0;
  } else if(heat_speed_limit <= 10)
  {
    fri_speed_id = 1;
  }
  else if(heat_speed_limit <= 14)
  {
    fri_speed_id = 2;
  }
  else if(heat_speed_limit <= 16)
  {
    fri_speed_id = 3;
  }
}

void AddPulsatorAngle(uint16_t fire_num)
{
  if(fire_status == 1)
  {
    Pulsator_Now_Angle += One_Bullet_Angle * fire_num;
  }
}

void ExecGunControl()
{
  if(last_fire_speed != fri_speed_id)
  {
    //UpdateFrictionPWM();
		UpdateFrictionCAN();
  }
}

//发射
void StartFire()
{
  if(fire_status == 0 && friction_status == 1
      && GetSystemRunTime() - friction_start_time > 1000)
  {
    fire_status = 1;
  }
}

void StopFire(uint8_t f_stop)
{
  if((fire_status == 1 && Pulsator_Now_Angle - Motor_Info[MPulsator].total_angle < 10) || f_stop == 1)
  {
    Pulsator_Now_Angle = Motor_Info[MPulsator].total_angle;
    fire_status = 0;
  }
}

void UpdateFrictionPWM()
{
  last_fire_speed = fri_speed_id;
  fri_now_speed[FRI_L] = fire_speed_map[fri_speed_id][FRI_L];
  fri_now_speed[FRI_R] = fire_speed_map[fri_speed_id][FRI_R];
  __HAL_TIM_SetCompare(&FRI_PWM, FRI_L_PWM_CHANNEL, fri_now_speed[FRI_L]);
  __HAL_TIM_SetCompare(&FRI_PWM, FRI_R_PWM_CHANNEL, fri_now_speed[FRI_R]);
}
void UpdateFrictionCAN()
{
  last_fire_speed = fri_speed_id;
	if (fri_speed_id ==1)
	{
		left_friction_speed = 3800;//3800--15  4300--18  7400--30
		right_friction_speed = -3800;
	}
	else	if (fri_speed_id ==2)
	{
		left_friction_speed = 4300;
		right_friction_speed = -4300;
	}
	else	if (fri_speed_id ==3)
	{
		left_friction_speed = 4300;
		right_friction_speed = -4300;
	}
	else
	{
		left_friction_speed = 0;
		right_friction_speed = 0;
	}

}
void FrictionStart()
{
  if(friction_status == 0)
  {
    friction_start_time = GetSystemRunTime();
    friction_status = 1;
    //UpdateFrictionPWM();
		UpdateFrictionCAN();
  }
}

//停止摩擦轮
void FrictionStop()
{
  if(friction_status == 1)
  {
    friction_status = 0;
    if(fri_now_speed[FRI_L] > fire_speed_map[0][FRI_L])
    {
      __HAL_TIM_SetCompare(&FRI_PWM, FRI_L_PWM_CHANNEL, fri_now_speed[FRI_L]--);
    }
    if(fri_now_speed[FRI_R] > fire_speed_map[0][FRI_R])
    {
      __HAL_TIM_SetCompare(&FRI_PWM, FRI_R_PWM_CHANNEL, fri_now_speed[FRI_R]--);
    }
  }
}

void SetAmmunitionCover(uint8_t action)
{
  if(action == 0 && ammunition_cover_status != action)
  {
    __HAL_TIM_SET_COMPARE(&Ammunition_Cover_PWM, Ammunition_Cover_PWM_CHANNEL, 500);
  }
  else if(ammunition_cover_status != action)
  {
    __HAL_TIM_SET_COMPARE(&Ammunition_Cover_PWM, Ammunition_Cover_PWM_CHANNEL, 1070);
  }
  ammunition_cover_status = action;
}
