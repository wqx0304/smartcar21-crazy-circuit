#include "beep.h"
#include "zf_driver_pwm.h"
#include "zf_driver_gpio.h"
//定时器10ms触发一次
#define SHORTBEEP 1200
#define LONGBEEP 2400
#define BEEPTICK 100


static long int beepTime_100us=0;
static int beepTimes=0;
static int enable=0;


 void Beep_Init()
{
      gpio_init(BEEP_PIN, GPO, 0, GPO_PUSH_PULL);
}

  void Beep(int mode)
  {
      if(beepTime_100us==0&&beepTimes==0)
      {
          switch(mode)
          {
              case 0:beepTime_100us=0;beepTimes=0;enable=0;
              break;
              case 1:beepTime_100us=LONGBEEP;beepTimes=0;BEEP_ON;enable=1;
              break;
              case -1:
                              beepTime_100us=SHORTBEEP; // 短鸣时间
                              beepTimes=0;              // 到期直接熄灭
                              BEEP_ON;
                              enable=1;
                              break;
              default:
                  beepTime_100us=SHORTBEEP;beepTimes=(mode-1)*2;BEEP_ON;enable=1;
              break;
          }
      }
  }

  void Beep_Control(void)
  {
      if(beepTime_100us)
      {
          beepTime_100us-=BEEPTICK;
      }
      else switch(beepTimes)
      {
          case 0:
              BEEP_OFF;
          break;
          default:
              if(enable)
              {
                  BEEP_OFF;
                  enable=0;
              }else{
                  BEEP_ON;
                  enable=1;
              }
              beepTimes--;
              if(beepTimes>2)beepTime_100us=400;
              else beepTime_100us=SHORTBEEP;
          break;
      }
  }
