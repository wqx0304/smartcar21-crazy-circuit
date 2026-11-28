#include "voltage.h"
#include "zf_driver_adc.h"


#define VOLTAGE_PIN    ADC0_CH11_A11
#define VOLTAGE_BUFFER_SIZE 16

unsigned short Voltage_Buffer[VOLTAGE_BUFFER_SIZE];

int Voltage_ADC;
float Voltage ;
extern int SPEED_MAX;

void Voltage_Init(void)
{
    adc_init(VOLTAGE_PIN, ADC_12BIT);
    int i,j;

    for(i=0;i<VOLTAGE_BUFFER_SIZE-1;i++)
    {
        Voltage_Buffer[i]=adc_mean_filter_convert (VOLTAGE_PIN, 4);

    }

    unsigned short temp=0;

    for(i=0;i<VOLTAGE_BUFFER_SIZE-1-1;i++)
    {
       for(j=i+1;j<VOLTAGE_BUFFER_SIZE;j++)
       {
           if(Voltage_Buffer[i]>Voltage_Buffer[j])
           {
               temp=Voltage_Buffer[i];
               Voltage_Buffer[i]=Voltage_Buffer[j];
               Voltage_Buffer[j]=temp;

           }

       }

    }

    temp=VOLTAGE_BUFFER_SIZE/2;
    Voltage_ADC=Voltage_Buffer[temp];

    Voltage = (float)((Voltage_ADC*3.3)/4096)*11+0.1;

//    SPEED_MAX = 10000*(10.6/Voltage);
//     if(SPEED_MAX>10000)
//     {
//         SPEED_MAX = 10000;
//     }

}


int Battery_normalization(int PWM)
{
    int normalization_pwm;
    normalization_pwm = PWM * 12.0f/Voltage;
     return normalization_pwm;

}
