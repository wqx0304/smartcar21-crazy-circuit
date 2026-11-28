#include "motor.h"
#include "encolder.h"
#include "zf_driver_pwm.h"
#include "zf_driver_gpio.h"
#include "zf_driver_encoder.h"
#include "Math_Lib.h"
#include "pid.h"
#include "motor.h"

#define SPEED_MAX 8000

int speedMin=20;
int speedMax=20;
float speedP=1.0;
float speedI=0.1;
float speedD=0.1;
float speedPz=0.0;
float speedIz=0.1;
float speedDz=0.0;
float speedPr=0.0;
float speedIr=0.1;
float speedDr=0.0;

// 位置式速度环左右轮共用参数
float speedP_pos=1.0;
float speedI_pos=0.1;
float speedD_pos=0.0;

float Err_k_C = 0;
float Err_k_I = 0;

int Speed_Nor_Low,Speed_Nor_High;
int Target_Speed;
extern int32 Turn_pwm;
int Left_Target_Speed;
int Right_Target_Speed;
extern PIDtype_s Motorspeed;
extern PIDtype_s Left_Motorspeed;
extern PIDtype_s Right_Motorspeed;


float Con_k,Con_b;
int stop_flag=1;

extern float Nearline_Control;
extern float Farline_Control;
extern int Measure_speed;
extern int Target_Left;
extern int Target_Right;

void lineControl(void)
{
    if(Speed_Nor_High==Speed_Nor_Low)
        Con_k=0;
    else
        Con_k=(Farline_Control-Nearline_Control)/(Speed_Nor_High-Speed_Nor_Low);
        Con_b=Nearline_Control-Con_k*Speed_Nor_Low;
}

void Motor_Loadin()
{
    Motorspeed.Proportion=speedP;
    Motorspeed.Integral=speedI;
    Motorspeed.Derivative=speedD;
}

void Left_Motor_Loadin(void)
{
    Left_Motorspeed.Proportion=speedPz;
    Left_Motorspeed.Integral  =speedIz;
    Left_Motorspeed.Derivative=speedDz;
}

void Right_Motor_Loadin(void)
{
    Right_Motorspeed.Proportion=speedPr;
    Right_Motorspeed.Integral  =speedIr;
    Right_Motorspeed.Derivative=speedDr;
}


void Motor_Init(void)
{


    Speed_Nor_High=speedMax;
    Speed_Nor_Low=speedMin;
    pwm_init(ATOM0_CH4_P02_4, 17000,0);
    gpio_init(P02_6, GPO, 1, GPO_PUSH_PULL);
    lineControl();
    pwm_init(ATOM0_CH7_P02_7, 17000,0);
    gpio_init(P02_5, GPO, 1, GPO_PUSH_PULL);
    encoder_dir_init(TIM4_ENCODER, TIM4_ENCODER_CH1_P02_8, TIM4_ENCODER_CH2_P00_9);
    encoder_dir_init(TIM6_ENCODER, TIM6_ENCODER_CH1_P20_3, TIM6_ENCODER_CH2_P20_0);
}

void Speed_Set(int Pwmz,int Pwmr)
{

    if (Pwmz < 0) {
        Pwmz = 0;
    }
    if (Pwmr < 0) {
        Pwmr = 0;
    }

    if(Pwmz>=0)
    {
        if(Pwmz>SPEED_MAX) Pwmz=SPEED_MAX;

        pwm_set_duty(ATOM0_CH4_P02_4,Pwmz);

        gpio_set_level(P02_6,0);
//        pwm_set_duty(ATOM0_CH4_P02_4,Pwmz);
//        gpio_set_level(P02_5,1);
    }

      else if(Pwmz<0)
    {
        if(Pwmz<-SPEED_MAX) Pwmz=-SPEED_MAX;

        pwm_set_duty(ATOM0_CH4_P02_4,-Pwmz);

        gpio_set_level(P02_6,1);
    }
      if(Pwmr>=0)
    {
        if(Pwmr>SPEED_MAX) Pwmr=SPEED_MAX;

        pwm_set_duty(ATOM0_CH7_P02_7,Pwmr);

        gpio_set_level(P02_5,0);
    }
      else if(Pwmr<0)
    {
        if(Pwmr<-SPEED_MAX) Pwmr=-SPEED_MAX;

        pwm_set_duty(ATOM0_CH7_P02_7,-Pwmr);

        gpio_set_level(P02_5,1);
    }
}

void Motor_Stop(void)
{
    stop_flag=0;
}

extern int Temp_SpeedAim;
extern int mode;
extern int trackStage;
extern int directAim_speed;
void Speed_Manage(void)
{
     int speed_decelerate = 0;
     Get_Encolder();

     if(mode == 1)
     {
         speed_decelerate = Err_k_C * abs(directAim_speed);//摄像头巡线弯道提前减速
     }

     else
     {
         speed_decelerate = 0;
     }

     if(abs(speed_decelerate)>Temp_SpeedAim*0.5)//减速限幅
     {
         speed_decelerate = -Temp_SpeedAim*0.5;
     }

     speedAim=(int)(speed_decelerate+Temp_SpeedAim+0.5f);

     if(speedAim < Speed_Nor_Low && mode == 1&& trackStage!=4 && trackStage!=2)
         speedAim = speedMin;


//     if(TurnDebug == 0&&MotorDebug == 0)
//     {
         if(stop_flag)
              {
                Target_Speed=speedAim ;
              }
              else
              {
                  Target_Speed=0;
                  Turn_pwm = 0;
              }
//     }


}
int Stop_time=0;
void Stop_control(void)
{
//    static int is_stop = 0;
    if(stop_flag == 0)
     {
//       if(Measure_speed == 0)
//       {
//           Stop_time++;
//
//       }
//       if(Stop_time == 10)
//       {
//           is_stop = 1;
//       }
//       if(is_stop == 1)
//       {
           Target_Left = 0;
           Target_Right = 0;
       Turn_pwm = 0;
//       }
     }
}
