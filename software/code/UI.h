#ifndef CODE_UI_H_
#define CODE_UI_H_

//最大4字节
typedef enum{
    data_bool,
    data_d8,
    data_d,
    data_f,
    data_u8,
    data_u16,
    data_u32,
}datatype;


typedef union{
    char bol;
    char d8;
    unsigned short u16;
    int d;
    float f;
}Data;

void ui_display(void);
void ui_control(void);
int Pages_Scheculer(void);
void Status_bar_init(void);



#endif /* CODE_UI_H_ */

