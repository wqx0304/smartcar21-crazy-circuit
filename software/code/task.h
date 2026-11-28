

#ifndef CODE_TASK_H_
#define CODE_TASK_H_

#include "IfxCpu.h"

//CPU启动函数
void Cpu0starttask(void);
void Cpu1starttask(void);

void  Task_Car_Init(void);
void Task_Config(void);
void Task_CarRun(void);
void Task_ImageProcess(void);
void Task_Look_Image(void);
//void Task_Image_Transmission(void);



#endif /* CODE_TASK_H_ */
