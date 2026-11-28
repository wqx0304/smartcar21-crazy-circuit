
#ifndef CODE_FUZZY_PID_H_
#define CODE_FUZZY_PID_H_

#include <stdio.h>
#include <math.h>
#include <stdlib.h>


void FuzzyPID();    //初始化PID参数
int FuzzyPIDcontroller(float e_max, float e_min, float ec_max, float ec_min, float kp_max, float kp_min, float error, float error_c, float ki_max, float ki_min,float kd_max, float kd_min,float error_pre, float error_ppre);  //模糊PID控制实现函数
float Quantization(float maximum, float minimum, float x);  //误差 error 和误差变化 error_c 映射到论域中的函数
void Get_grad_membership(float error);   ////计算输入e与de/dt隶属度
void GetSumGrad();// 获取输出增量 △kp、△ki、△kd 的总隶属度
void GetOUT();  // 计算输出增量 △kp、△ki、△kd 对应论域值
float Inverse_quantization(float maximum, float minimum, float qvalues);  //去模糊化
int Fuzzy_Turning_PID(int actual, int set);
int Fuzzy_IND_Turning_PID(float actual, float set);
int Fuzzy_Gyro_PID(float actual, float set);
int FuzzyPID_Gyro_controller(float e_max, float e_min, float ec_max, float ec_min, float kp_max, float kp_min, float error, float error_c,float ki_max,float ki_min,float kd_max,float kd_min,float error_pre,float error_ppre);




#endif /* CODE_FUZZY_PID_H_ */
