#ifndef __IMU_DATA_DECODE_H__
#define __IMU_DATA_DECODE_H__

#include "main.h"

#define AngleMultiplier (float)22.75f
#define IMU_BUFLEN      11

struct SAcc
{
  short a[3];
  short T;
};
struct SGyro
{
  short w[3];
  short T;
};
struct SAngle
{
  short Angle[3];
  short T;
};

void IMUInit(void);
void PacketDecode(void);

#endif


