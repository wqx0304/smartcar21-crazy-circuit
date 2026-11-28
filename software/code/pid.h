#ifndef CODE_PID_H_
#define CODE_PID_H_

#include "zf_common_typedef.h"

typedef struct
{
    float Proportion;
    float Proportion2;
    float Integral;
    float Derivative;
    int LastError;
    int PrevError;
    int NowError;
    int bias;
    long int sumError;
    int BoostPwm;
    int Pwm;
    int last_Pwm;
}PIDtype_s;

typedef struct
{
    float Proportion;
    float Integral;
    float Derivative;
    float LastError;
    float PrevError;
    float NowError;
    float sumError;
    float BoostPwm;
    float Pwm;
    float last_Pwm;
}PID_Speed;

int32 PID_Position(PIDtype_s *pid, int32 actual, int32 set);
int32 PID_Limiter(int32 amt, int32 low, int32 high);
int Left_Motor_PID(int Target_Speed);
int Right_Motor_PID(int Target_Speed);
int Left_Motor_PID_Pos(int Target_Speed);
int Right_Motor_PID_Pos(int Target_Speed);
float increase_pid_Speed_Left(int set);
float increase_pid_Speed_Right(int set);






#endif /* CODE_PID_H_ */
