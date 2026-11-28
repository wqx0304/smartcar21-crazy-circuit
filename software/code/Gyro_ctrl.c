#include "Gyro_ctrl.h"
#include "zf_common_headfile.h"
#include "processing.h"
#include "pid.h"
#include "encolder.h"
#include "motor.h"
#include "turn.h"
//#include "fuzzy_pid.h"
#include "filter.h"


//extern _Bool Fuzzy_Turn_ON ;
//extern _Bool PID_CC_Turn_ON ;
extern int mode;
int32 Turn_pwm = 0;
int32 get_gyro_z = 0;
extern  int Target_Direction;         //目标方向偏差为0
//extern int Speed_Control;
//kalman1_state kalman_acc;
int32 gyro_z_acc;

/*
void Gyro_Control(PIDtype_s *PID_ERR,PIDtype_s *PID_ERR_Gyro,int Target_Gyro)
{

    Get_Angle();
    get_gyro_z = (int32)(icm20602_gyro_z/16.4384+0.5f);
    //gyro_z_acc = kalman1_filter(&kalman_acc,get_gyro_z);
if(PID_CC_Turn_ON == 1 && (mode == 1||mode == 0))
   {
     算法处理 - 角度外环
    Turn_pwm = PID_Position(PID_ERR, (int32)Target_Gyro, Target_Direction);
   }
if(Fuzzy_Turn_ON == 1 && mode == 0)
{
     算法处理 - 角度外环
    Turn_pwm = Fuzzy_IND_Turning_PID((int32)Target_Gyro, Target_Direction);
    }
if(Fuzzy_Turn_ON == 1 && mode == 1)
{
     算法处理 - 角度外环
    Turn_pwm = Fuzzy_Turning_PID((int32)Target_Gyro, Target_Direction);
    }
if( (mode !=  1&&mode !=  0))
   {
     算法处理 - 角度外环
    Turn_pwm = PID_Position(PID_ERR, (int32)Target_Gyro, Target_Direction);
   }
     算法处理 - 角速度内环
    //Turn_pwm = Fuzzy_Gyro_PID((int32)get_gyro_z, Turn_pwm);
    //Turn_pwm = PID_Position(PID_ERR_Gyro,(int32)(get_gyro_z), (int32)Turn_pwm);

    //sTurn_pwm = PID_Limiter(Turn_pwm, -Speed_Control, Speed_Control);


}
*/

void Gyro_Control(PIDtype_s *PID_ERR, PIDtype_s *PID_Inner, int Target_Gyro)
{
    // 1. 不需要获取角速度 get_gyro_z，因为不使用内环

    // 2. 仅保留普通 PID 计算逻辑
    // 当模式为摄像头模式时，执行单环计算

       Get_Angle();
     Turn_pwm = PID_Position(PID_ERR, (int32)Target_Gyro, Target_Direction);


    // 3. 必须进行输出限幅，防止差速过大导致丢线或翻车
    // 假设最大转向限制在 3500 左右（根据你的电机动力调整）
    if(Turn_pwm > 500)  Turn_pwm = 500;
    if(Turn_pwm < -500) Turn_pwm = -500;
}




