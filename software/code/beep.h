#ifndef CODE_BEEP_H_
#define CODE_BEEP_H_

#define BEEP_PIN (P14_4)
#define BEEP_ON gpio_set_level(BEEP_PIN,1)
#define BEEP_OFF gpio_set_level(BEEP_PIN,0)

void Beep_Init(void);
void Beep(int mode);
void Beep_Control(void);
void UI_Beep_Control(void);





#endif /* CODE_BEEP_H_ */
