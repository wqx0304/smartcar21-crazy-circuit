#ifndef _KEY_H
#define _KEY_H


void Key_Init(void);
void getKey(void);
//#define KEY0 P33_13
//#define KEY1 P33_11
//#define KEY2 P33_12

//#define KEY1 P21_5
//#define KEY2 P21_7
#define KEY1 P14_0
#define KEY2 P14_2
#define KEY0 P20_2

typedef enum{
    key2_1short=6,
    key2short=4,
    key1short=2,
    key0short=1,
    key2_1long=8+6,
    key2long=8+4,
    key1long=8+2,
    key0long=8+1,
    key4foreward=8+7,
    key4reversal=8+9,
};







#endif
