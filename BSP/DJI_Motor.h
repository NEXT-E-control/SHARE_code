#ifndef __DJI_MOTOR_H
#define	__DJI_MOTOR_H


#include "main.h"

/*CAN接收ID*/
typedef enum
{
  CAN_3510Moto1_ID = 0x201,
  CAN_3510Moto2_ID = 0x202,
  CAN_3510Moto3_ID = 0x203,
  CAN_3510Moto4_ID = 0x204,

  CAN_6020Moto1_ID = 0x205,
  CAN_6020Moto2_ID = 0x206,

  CAN_6020Moto3_ID = 0x207,
} CAN_Message_ID;

#define FILTER_BUF_LEN		5
#define CloudMotorNum 3

#define CloudAngleMod 0
#define PulsatorAngleMod 1
#define SpeedMod 2

#define MYaw 0
#define MPitch 1
#define MPulsator 2

/*接收到的云台电机的参数结构体*/
typedef struct {
  uint16_t 	angle;				//abs angle range:[0,8191] 电机转角绝对值
  uint16_t 	last_angle;	  //abs angle range:[0,8191]

  int16_t	 	speed_rpm;       //转速
  int16_t  	real_current;    //转速

  int16_t  	given_current;   //实际的转矩电流
  uint8_t  	Temp;           //温度

  uint16_t	offset_angle;   //电机启动时候的零偏角度
	
	int16_t  round_cnt;
	int32_t  total_angle;

} moto_measure_t;

enum {
  LLAST	= 0,
  LAST 	= 1,
  NOW 	= 2,

  POSITION_PID,
  DELTA_PID,
};

void DJIMotorControl(void);
void DJICloudMotorInit(void);
void MotorCANCallback(uint32_t m_id, uint8_t *rx_data);
void GetMotoMeasure(uint8_t id, uint8_t* RxData);
float CalculateMinimumAngle(float get, float set);
float PIDCalc(uint8_t id, float get, float set, uint8_t mode);
void PIDCheck(void);
void ABSLimit(float *a, float ABS_MAX); //范围限制
void PIDReset(float kp, float ki, float kd, uint8_t motor_id);



#endif
