#include "turn.h"
#include "zf_driver_pwm.h"
#include "pid.h"
#include "filter.h"


PIDtype_s PID_Angle;
PIDtype_s PID_Omega;
PIDtype_s PID_Angle_Inductance;
PIDtype_s PID_Omega_Inductance;
PIDtype_s PID_Angle_ZhangAI;
PIDtype_s PID_Omega_ZhangAI;
PIDtype_s PID_Angle_OutGarage;
PIDtype_s PID_Omega_OutGarage;
PIDtype_s PID_Angle_InGarage;
PIDtype_s PID_Omega_InGarage;

volatile int directAim=0;
volatile int directAim_speed=0;

float AngleP=2.88;
float AngleP2=2.88;
float AngleI=0.0;
float AngleD=0.16;

float OmegaP=0.2;
float OmegaI=0;
float OmegaD=2.0;


float AngleP_Inductance=3.0;
float AngleI_Inductance=0;
float AngleD_Inductance=5.0;
float OmegaP_Inductance=0.2;
float OmegaI_Inductance=0;
float OmegaD_Inductance=2.00;

float AngleP_ZhangAI=6.0;
float AngleI_ZhangAI=0;
float AngleD_ZhangAI=0.10;
float OmegaP_ZhangAI=0.20;
float OmegaI_ZhangAI=0;
float OmegaD_ZhangAI=2.0;

float AngleP_OutGarage=0.93;
float AngleI_OutGarage=0;
float AngleD_OutGarage=0.09;
float OmegaP_OutGarage=0.93;
float OmegaI_OutGarage=0;
float OmegaD_OutGarage=0.09;

float AngleP_InGarage=0.93;
float AngleI_InGarage=0;
float AngleD_InGarage=0.09;
float OmegaP_InGarage=0.93;
float OmegaI_InGarage=0;
float OmegaD_InGarage=0.09;

extern PIDtype_s turn;
float Angle_K = 2.0;            //独一无二避障之回赛道目标角度系数

int Target_Direction = 0;         //目标方向偏差为0
int Measure_Direction;
extern int mode ;
extern int32 Turn_pwm ;
/*extern float Angle_Z ;
extern float Angle_InG ;
extern _Bool outGarageWay;//左出库为0，右出库为1
extern int InGarage_Angle;
extern int Measure_distance;
extern int Turn_distance;
extern int Turn_distance_Frist;
extern int Turn_avoid_once ;
extern int Avoid_Target_Angle;
extern int32 get_gyro_z ;
extern int InGarage_Direction;
extern int Measure_speed;
extern int32 gyro_z_acc;

extern int ready_for_Garge_speed;*/


void Turn_PID_Init()
{
    PID_Angle.Proportion=AngleP;
    PID_Angle.Proportion2=AngleP2;
    PID_Angle.Integral=AngleI;
    PID_Angle.Derivative=AngleD;

    PID_Omega.Proportion=OmegaP;
    PID_Omega.Integral=OmegaI;
    PID_Omega.Derivative=OmegaD;

/*    PID_Angle_Inductance.Proportion=AngleP_Inductance;
    PID_Angle_Inductance.Integral=AngleI_Inductance;
    PID_Angle_Inductance.Derivative=AngleD_Inductance;

    PID_Omega_Inductance.Proportion=OmegaP_Inductance;
    PID_Omega_Inductance.Integral=OmegaI_Inductance;
    PID_Omega_Inductance.Derivative=OmegaD_Inductance;*/

/*    PID_Angle_ZhangAI.Proportion=AngleP_ZhangAI;
    PID_Angle_ZhangAI.Integral=AngleI_ZhangAI;
    PID_Angle_ZhangAI.Derivative=AngleD_ZhangAI;

    PID_Omega_ZhangAI.Proportion=OmegaP_ZhangAI;
    PID_Omega_ZhangAI.Integral=OmegaI_ZhangAI;
    PID_Omega_ZhangAI.Derivative=OmegaD_ZhangAI;*/

/*    PID_Angle_OutGarage.Proportion=AngleP_OutGarage;
    PID_Angle_OutGarage.Integral=AngleI_OutGarage;
    PID_Angle_OutGarage.Derivative=AngleD_OutGarage;

    PID_Omega_OutGarage.Proportion=OmegaP_OutGarage;
    PID_Omega_OutGarage.Integral=OmegaI_OutGarage;
    PID_Omega_OutGarage.Derivative=OmegaD_OutGarage;

    PID_Angle_InGarage.Proportion=AngleP_InGarage;
    PID_Angle_InGarage.Integral=AngleI_InGarage;
    PID_Angle_InGarage.Derivative=AngleD_InGarage;

    PID_Omega_InGarage.Proportion=OmegaP_InGarage;
    PID_Omega_InGarage.Integral=OmegaI_InGarage;
    PID_Omega_InGarage.Derivative=OmegaD_InGarage;*/
}
void Direction_Manage(void)           //DJ方向控制
{
    Turn_PID_Init();

/*  if(mode == 0)
  {
      Target_Direction  = 0;                    //目标方向（0为赛道中央）
      Measure_Direction = -inductanceAim;   //当前方向
      Gyro_Control(&PID_Angle_Inductance,&PID_Omega,Measure_Direction);
  }*/
//  if(mode == 1)                       //常规摄像头模式
//  {
    Target_Direction  = 0;                    //目标方向（0为赛道中央）
    Measure_Direction = -directAim;     //当前方向
    Get_Angle();
//    Gyro_Control(&PID_Angle,&PID_Omega,Measure_Direction);
    Turn_pwm = PID_Position(&PID_Angle, Measure_Direction, Target_Direction);
//    Turn_pwm = Fuzzy_Turning_PID(Measure_Direction, Target_Direction);

//  }

/*
  if(mode == 2)    //避障模式
  {
    Angle_Z += get_gyro_z*0.003;     //Z轴陀螺仪角度
    if(Measure_distance <= Turn_distance_Frist*100)         //目标角度
      Target_Direction = Avoid_Target_Angle;
    else
    {
      if(Turn_avoid_once == 0)     //Turn_avoid_once==0时，只记录一次返回目标角度
      {
        Turn_avoid_once = 1;
        Target_Direction  = (int)(0);
      }
      if(Turn_avoid_once == 1&&Measure_distance >= Turn_distance*100)     //Turn_avoid_once==0时，只记录一次返回目标角度
      {
        Turn_avoid_once = 2;
        Target_Direction  = (int)(Angle_Z - Angle_K*Avoid_Target_Angle);
      }
    }

    Measure_Direction = (int)Angle_Z;                 //测量角度
    Gyro_Control(&PID_Angle_ZhangAI,&PID_Omega,Measure_Direction);
  }
  else
  {
      Angle_Z = 0;
  }
*/



/*  if(mode == 3)                       //常规摄像头模式 出库
  {
    Target_Direction  = 0;                    //目标方向（0为赛道中央）
    Measure_Direction = -directAim;     //当前方向
    Gyro_Control(&PID_Angle_OutGarage,&PID_Omega,Measure_Direction);
  }
  if(mode == 4)                       //常规摄像头模式 入库
  {
      if(outGarageWay==0)
            {//左0 右1
              Angle_InG -= get_gyro_z*0.003;     //Z轴陀螺仪角度
              Target_Direction = 0;
              Measure_Direction = (int)InGarage_Direction*ready_for_Garge_speed*0.05;
              if(Angle_InG>-InGarage_Angle)
              {
                  Measure_Direction = 0;
              }
            }
          else{
              Angle_InG += get_gyro_z*0.003;     //Z轴陀螺仪角度
              Target_Direction = 0;
              Measure_Direction = (int)-InGarage_Direction*ready_for_Garge_speed*0.05;
              if(Angle_InG<=InGarage_Angle)
              {
                  Measure_Direction = 0;
              }
            }
                     //测量角度
    Gyro_Control(&PID_Angle_InGarage,&PID_Omega,Measure_Direction);
  }
  else
  {
      Angle_InG = 0;
  }*/
}

