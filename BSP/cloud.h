#ifndef __CLOUD_H__
#define __CLOUD_H__

#include "main.h"

#define ABS_ANGLE(x) (x>360?x-360:(x<0?x+360:x))

void CloudInit(void);
void ExecCloudControl(void);
void SetCloudAngle(float yaw, float pitch);
void CloudAngleModel(float acc_x, float acc_y);

#endif

