#include "key.h"
#include "zf_driver_gpio.h"



#define KEY_STATUS (0x07&(~(gpio_get_level(KEY0)|(gpio_get_level(KEY1)<<1)|(gpio_get_level(KEY2)<<2))))

        void Key_Init()
        {
            gpio_init(KEY0,GPI,1,GPI_FLOATING_IN);
            gpio_init(KEY1,GPI,1,GPI_FLOATING_IN);
            gpio_init(KEY2,GPI,1,GPI_FLOATING_IN);

//            gpio_init(KEY0,GPO,1,GPI_FLOATING_IN);
//            gpio_init(KEY1,GPO,1,GPI_FLOATING_IN);
//            gpio_init(KEY2,GPO,1,GPI_FLOATING_IN);
        }

   unsigned char keyFlag;
   unsigned char KeyBuffer;



#define KEYLONGTIME 15
#define KEYSHORTTIME 0

   static unsigned char key2_1times=0;
   static unsigned char key2times=0;
   static unsigned char key1times=0;
   static unsigned char key0times=0;


   void getKey(void)
   {

        KeyBuffer=KEY_STATUS;

        switch(KeyBuffer)
        {
            case key2_1short:
                if(key2_1times++>KEYLONGTIME) keyFlag=key2_1long;
            break;
            case key2short:
                if(key2times++>KEYLONGTIME)  keyFlag=key2long;
            break;
            case key1short:
                if(key1times++>KEYLONGTIME)  keyFlag=key1long;
            break;
            case key0short:
                if(key0times++>KEYLONGTIME)  keyFlag=key0long;
            break;
            default:
                if(key2_1times>KEYSHORTTIME&&key2_1times<KEYLONGTIME) keyFlag=key2_1short;
                else if(key2times>KEYSHORTTIME&&key2times<KEYLONGTIME) keyFlag=key2short;
                else if(key1times>KEYSHORTTIME&&key1times<KEYLONGTIME) keyFlag=key1short;
                else if(key0times>KEYSHORTTIME&&key0times<KEYLONGTIME) keyFlag=key0short;
                if(keyFlag==key2_1long) keyFlag=0;
                if(keyFlag==key2long) keyFlag=0;
                if(keyFlag==key1long) keyFlag=0;
                if(keyFlag==key0long) keyFlag=0;
                key2_1times=0;
                key2times=0;
                key1times=0;
                key0times=0;
        }

   }

