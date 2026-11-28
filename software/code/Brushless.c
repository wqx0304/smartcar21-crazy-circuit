#include "Brushless.h"
#include "zf_driver_pwm.h"

void Brushless_Drive_Init(void)
{
    pwm_init(ATOM1_CH0_P21_2, 100,0);

}



void Brushless_Set(int Pwm)
{
    pwm_set_duty(ATOM1_CH0_P21_2,Pwm);

}



