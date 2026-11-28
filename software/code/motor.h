#ifndef MOTOR_H
#define MOTOR_H
#include "zf_common_headfile.h"



void Motor_Init(void);
void Speed_Set(int Pwmz,int Pwmr);
void Left_Motor_Loadin(void);
void Motor_Loadin(void);
void Right_Motor_Loadin(void);
void Speed_Manage(void);
void Motor_Stop(void);

#endif
