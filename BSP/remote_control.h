#ifndef REMOTE_CONTROL_H
#define REMOTE_CONTROL_H

#include "main.h"

#define DBUS_BUFLEN      (18)
#define DBUS_HUART       &huart1

#define RC_CH_VALUE_MIN         ((uint16_t)364)
#define RC_CH_VALUE_OFFSET      ((uint16_t)1024)
#define RC_CH_VALUE_MAX         ((uint16_t)1684)

/* ----------------------- RC Switch Definition----------------------------- */
#define RC_SW_UP                ((uint16_t)1)
#define RC_SW_MID               ((uint16_t)3)
#define RC_SW_DOWN              ((uint16_t)2)
#define switch_is_down(s)       (s == RC_SW_DOWN)
#define switch_is_mid(s)        (s == RC_SW_MID)
#define switch_is_up(s)         (s == RC_SW_UP)
/* ----------------------- PC Key Definition-------------------------------- */

enum {
  DBUS_INIT	= 0,
  DBUS_RUN 	= 1,
};

#pragma pack(1)
typedef struct
{
  struct
  {
    uint16_t ch1;
    uint16_t ch2;
    uint16_t ch3;
    uint16_t ch4;
    uint8_t s1;// 132
    uint8_t s2;// 132

    int16_t ch1_offset;
    int16_t ch2_offset;
    int16_t ch3_offset;
    int16_t ch4_offset;
  } rc;
  struct
  {
    int16_t x;
    int16_t y;
    int16_t z;
    uint8_t press_l;
    uint8_t press_r;
  } mouse;
  struct
  {
    uint16_t w: 1;
    uint16_t s: 1;
    uint16_t a: 1;
    uint16_t d: 1;
    uint16_t shift: 1;
    uint16_t ctrl: 1;
    uint16_t q: 1;
    uint16_t e: 1;
    uint16_t r: 1;
    uint16_t f: 1;
    uint16_t g: 1;
    uint16_t z: 1;
    uint16_t x: 1;
    uint16_t c: 1;
    uint16_t v: 1;
    uint16_t b: 1;
  } key;
  uint8_t available;
} rc_info_t;
#pragma pack()

void DBUSInit(UART_HandleTypeDef *huart);
void LoadRCData(uint8_t buffer_id);

#endif
