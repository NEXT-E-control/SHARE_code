#ifndef _FRI_H
#define _FRI_H

#include "main.h"

#define FRI_L 0
#define FRI_R 1
#define FRI_PWM htim5
#define Ammunition_Cover_PWM htim8
#define FRI_L_PWM_CHANNEL TIM_CHANNEL_1
#define FRI_R_PWM_CHANNEL TIM_CHANNEL_2
#define Ammunition_Cover_PWM_CHANNEL TIM_CHANNEL_4
#define PWM_Min_Duty_Cycle 500
#define PWM_Max_Duty_Cycle 1100
#define One_Bullet_Angle 42120  // 360 * £¨1/¿×Êý£© * 36 * 22.75 

#define Laser_ON HAL_GPIO_WritePin(LASER_GPIO_Port,LASER_Pin,GPIO_PIN_SET);
#define Laser_OFF HAL_GPIO_WritePin(LASER_GPIO_Port,LASER_Pin,GPIO_PIN_RESET);

void FrictionStart(void);
void FrictionStop(void);
void GunInit(void);
void ExecGunControl(void);
void StartFire(void);
void StopFire(uint8_t f_stop);
void SetAmmunitionCover(uint8_t action);
void SetFRISpeed(uint16_t heat_speed_limit);
void AddPulsatorAngle(uint16_t fire_num);

#endif


