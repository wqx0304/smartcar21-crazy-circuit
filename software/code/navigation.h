#ifndef _NAVIGATION_H_
#define _NAVIGATION_H_


#define Nag_Set_mileage 2100
// ********************* 变量替换核心区域 **************************** //
// 1. 替换原 kalman 的 yaw 角变量：直接引用 valuecontrol 里的 angle_Z
extern float Yaw;
extern int Measure_Speedz;
extern int Measure_Speedr;

#define Nag_Yaw Yaw
#define L_Mileage ((float)Measure_Speedz)
#define R_Mileage ((float)Measure_Speedr)

// 3. 存储空间：避开 valuecontrol 的 0-5 页
#define Nag_Start_Page 6
#define Nag_End_Page 11
#define MaxSize 500
#define Read_MaxSize 10000
// ************************************************************ //

typedef struct {
    float Final_Out, Mileage_All, Angle_Run;
    uint8 Nag_Stop_f;
    uint16 size, Run_index, Save_index;
    uint8 Save_state, End_f, Flash_page_index, Nag_SystemRun_Index;
} Nag;

extern Nag N;
extern int32 Nav_read[Read_MaxSize];

extern Nag N;   //整个变量的结构体，方便开发和移植
extern int32 Nav_read[Read_MaxSize];//按5cm算的话,1000可以跑50m
void Nag_Run(); //偏航角复现总函数
void Run_Nag_GPS();//偏航角复现

void NagFlashRead();   //Flash读取到目标数组。
void Run_Nag_Save();    //偏航角读取函数
void Nag_Read();    //偏航角读取总函数
//****************************//
void Init_Nag();    //这个是参数初始化与flash的缓冲区初始化，请放到函数开始。
void Nag_System();  //这个是惯性导航最后的包装函数，请放到中断中。

#endif /* _NAVIGATION_H_ */
