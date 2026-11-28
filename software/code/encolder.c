#include "encolder.h"
#include "zf_driver_encoder.h"

volatile int speedAim=20;

volatile long int distanceInAll=0;

int Measure_Speedz=0;
int Measure_Speedr=0;
int Measure_Speedz_least=0;
int Measure_Speedr_least=0;
int Measure_speed=0;

int Measure_distance;
int Turn_distance = 73;
int Stop_distance = 100;
int Garage_distance = 73;
int InGarage_distance = 73;

extern int trackStage; //0非特殊元素,1环岛,2斑马线,3三叉,4坡道
extern int mode;

void Get_Encolder(void)
{
       Measure_Speedr_least=-encoder_get_count(TIM6_ENCODER);

       encoder_clear_count(TIM6_ENCODER);

       Measure_Speedz_least=encoder_get_count(TIM4_ENCODER);

       encoder_clear_count(TIM4_ENCODER);

       //编码器一阶滤波
       Measure_Speedz *= 0.5;
       Measure_Speedz += 0.5*Measure_Speedz_least;//least最后一次读取编码值

       Measure_Speedr *= 0.5;
       Measure_Speedr += 0.5*Measure_Speedr_least;

       Measure_speed = (Measure_Speedr+Measure_Speedz)/2;//瞬时速度

       if((mode == 2||mode == 4||trackStage == 2||trackStage == 4))
             Measure_distance +=  (Measure_Speedr+Measure_Speedz)/2;
         else
            Measure_distance = 0;

}





