#include "fuzzy_pid.h"
#include "zf_common_headfile.h"
#define u8 unsigned char     //8-bit:0-255
#define u16 unsigned int  //16-bit:0-65535
#define u32 unsigned long int   //32-bit:0-4294967295
extern int Center_Deviation;
extern int Measure_Speedr;
extern int Measure_Speedz;

int32 Fuzzy_Turning_Pwm = 0;
int32 Fuzzy_ind_Turning_Pwm = 0;
int32 Fuzzy_gyro_Pwm = 0;

int32 err_Turning;
int32 err_ind_Turning;
int32 err_gyro;
const int  num_area = 8; //划分区域个数
float e_membership_values[7] = {-3,-2,-1,0,1,2,3}; //输入e的隶属值
float ec_membership_values[7] = { -3,-2,-1,0,1,2,3 };//输入de/dt的隶属值
float kp_menbership_values[7] = { -3,-2,-1,0,1,2,3 };//输出增量kp的隶属值
float ki_menbership_values[7] = { -3,-2,-1,0,1,2,3 }; //输出增量ki的隶属值
float kd_menbership_values[7] = { -3,-2,-1,0,1,2,3 };  //输出增量kd的隶属值

float kp;                       //PID参数kp
float ki;                       //PID参数ki
float kd;                       //PID参数kd
float qdetail_kp;               //增量kp对应论域中的值
float qdetail_ki;               //增量ki对应论域中的值
float qdetail_kd;               //增量kd对应论域中的值
float detail_kp;                //输出增量kp
float detail_ki;                //输出增量ki
float detail_kd;                //输出增量kd
float qerror;                    //输入e对应论域中的值
float qerror_c;                  //输入de/dt对应论域中的值
float e_gradmembership[2];      //输入e的隶属度
float ec_gradmembership[2];     //输入de/dt的隶属度
int e_grad_index[2];            //输入e隶属度在规则表的索引
int ec_grad_index[2];           //输入de/dt隶属度在规则表的索引
float KpgradSums[7] = { 0,0,0,0,0,0,0 };   //输出增量kp总的隶属度
float KigradSums[7] = { 0,0,0,0,0,0,0 };   //输出增量ki总的隶属度
float KdgradSums[7] = { 0,0,0,0,0,0,0 };   //输出增量kd总的隶属度

float e_max_ind_Turning = 100;      //误差最大值
float e_min_ind_Turning = -100;    //误差最小值
float ec_max_ind_Turning = 100;     //误差变化最大值
float ec_min_ind_Turning = -100;    //误差变化最小值
float kp_max_ind_Turning = 20.0;       //比例系数 kp 上限值
float kp_min_ind_Turning = 0.0;    //比例系数 kp 下限值
float ki_max_ind_Turning = 10.0;     //积分系数 ki 上限值
float ki_min_ind_Turning = 0.0;    //积分系数 ki 下限值
float kd_max_ind_Turning = 0.0;    //微分系数 kd 上限值
float kd_min_ind_Turning = 0.0;   //微分系数 kd 下限值

float e_max_gyro = 100;      //误差最大值
float e_min_gyro = -100;    //误差最小值
float ec_max_gyro = 100;     //误差变化最大值
float ec_min_gyro = -100;    //误差变化最小值
float kp_max_gyro = 20.0;       //比例系数 kp 上限值
float kp_min_gyro = 0.0;    //比例系数 kp 下限值
float ki_max_gyro = 10.0;     //积分系数 ki 上限值
float ki_min_gyro = 0.0;    //积分系数 ki 下限值
float kd_max_gyro = 0.0;    //微分系数 kd 上限值
float kd_min_gyro = 0.0;   //微分系数 kd 下限值

float e_max_Turning = 43;      //误差最大值
float e_min_Turning = -43;    //误差最小值
float ec_max_Turning = 100;     //误差变化最大值
float ec_min_Turning = -100;    //误差变化最小值
float kp_max_Turning = 20.0;       //比例系数 kp 上限值
float kp_min_Turning = 0.0;    //比例系数 kp 下限值
float ki_max_Turning = 10.0;     //积分系数 ki 上限值
float ki_min_Turning = 0.0;    //积分系数 ki 下限值
float kd_max_Turning = 0.0;    //微分系数 kd 上限值
float kd_min_Turning = 0.0;   //微分系数 kd 下限值


int32 error_Turning;        //误差值
int32 error_c_Turning;      //误差变化值
int32 error_pre_Turning = 0;    //上一次误差值
int32 error_ppre_Turning = 0;   //上上次误差值

int32 error_ind_Turning;        //误差值
int32 error_c_ind_Turning;      //误差变化值
int32 error_pre_ind_Turning = 0;    //上一次误差值
int32 error_ppre_ind_Turning = 0;   //上上次误差值

int32 error_gyro;        //误差值
int32 error_c_gyro;      //误差变化值
int32 error_pre_gyro = 0;    //上一次误差值
int32 error_ppre_gyro = 0;   //上上次误差值

int NB = -3, NM = -2, NS = -1, ZO = 0, PS = 1, PM = 2, PB = 3; //论域隶属值


void FuzzyPID()  //参数初始化
{
    kp = 0;
    ki = 0;
    kd = 0;
    qdetail_kp = 0;
    qdetail_ki = 0;
    qdetail_kd = 0;
}

// 获取输出增量kp,ki,kd的总隶属度
void GetSumGrad()
{
    int  Kp_rule_list[7] =  {-3,NM,NS,ZO,PS,PM,PB};        //kp规则表


    int  Ki_rule_list[7] =  {PB,PM,PS,ZO,NS,NM,-3};    //ki规则表


    int  Kd_rule_list[7] =  {PB,PM,PS,ZO,NS,NM,-3};    //kd规则表


    // 初始化 Kp、Ki、Kd 总的隶属度值为 0
    for (int i = 0; i <= num_area - 1; i++)
    {
        KpgradSums[i] = 0;
        KigradSums[i] = 0;
        KdgradSums[i] = 0;
    }

        for (int i = 0; i < 2; i++)
     {
                if (e_grad_index[i] == -1)
                {
                        continue;
            }
                            int indexKp = Kp_rule_list[e_grad_index[i]] + 3;
                            int indexKi = Ki_rule_list[e_grad_index[i]] + 3;
                            int indexKd = Kd_rule_list[e_grad_index[i]] + 3;
                            KpgradSums[indexKp] = e_gradmembership[i];
                            KigradSums[indexKi] = e_gradmembership[i];
                            KdgradSums[indexKd] = e_gradmembership[i];
                }
}

// 计算输出增量kp,kd,ki对应论域值
void GetOUT()
{
    for (int i = 0; i < num_area - 1; i++)
    {
        qdetail_kp += kp_menbership_values[i] * KpgradSums[i];
        qdetail_ki += ki_menbership_values[i] * KigradSums[i];
        qdetail_kd += kd_menbership_values[i] * KdgradSums[i];
    }
}


extern int32 Get_gyro_z;
extern int32 gyro_z_acc;
extern int Measure_speed;
int FuzzyPID_Gyro_controller(float e_max, float e_min, float ec_max, float ec_min, float kp_max, float kp_min, float error, float error_c,float ki_max,float ki_min,float kd_max,float kd_min,float error_pre,float error_ppre)
{
    float derrror = 0;
    qerror = Quantization(e_max, e_min, error);    //将 误差 error 映射到论域中
    //qerror_c = Quantization(ec_max, ec_min, error_c);     //将误差变化 error_c 映射到论域中
    Get_grad_membership(qerror);  //计算误差 error 和误差变化 error_c 的隶属度
    GetSumGrad();   //计算输出增量 △kp、△ki、△kd 的总隶属度
    GetOUT();       // 计算输出增量 △kp、△ki、△kd 对应论域值
    detail_kp = Inverse_quantization(kp_max, kp_min, qdetail_kp);    //去模糊化得到增量 △kp
    detail_ki = Inverse_quantization(ki_max, ki_min, qdetail_ki);    //去模糊化得到增量 △ki
    detail_kd = Inverse_quantization(kd_max, kd_min, qdetail_kd);    //去模糊化得到增量 △kd
    qdetail_kd = 0;
    qdetail_ki = 0;
    qdetail_kp = 0;

    kp = kp + detail_kp;    //得到最终的 kp 值
    ki = ki + detail_ki;    //得到最终的 ki 值
    kd = kd + detail_kd;    //得到最终的 kd 值

    if (kp < 0)
        kp = 0;
    if (ki < 0)
        ki = 0;
    if (kd < 0)
        kd = 0;
    detail_kp = 0;
    detail_ki = 0;
    detail_kd = 0;

    derrror = error - error_pre ;
//        if(Measure_speed>110)
//        {
//            Fuzzy_k = 0.008;
//        }
//        if(derrror<-5)
//        {
//            derrror = -5;
//        }


    int output = kp * (error) +  kd * (derrror)+ (ki * Get_gyro_z*0.1);
    return output;
}

//模糊PID控制实现函数
int FuzzyPIDcontroller(float e_max, float e_min, float ec_max, float ec_min, float kp_max, float kp_min, float error, float error_c,float ki_max,float ki_min,float kd_max,float kd_min,float error_pre,float error_ppre)
{
    qerror = Quantization(e_max, e_min, error);    //将 误差 error 映射到论域中
    //qerror_c = Quantization(ec_max, ec_min, error_c);     //将误差变化 error_c 映射到论域中
    Get_grad_membership(qerror);  //计算误差 error 和误差变化 error_c 的隶属度
    GetSumGrad();   //计算输出增量 △kp、△ki、△kd 的总隶属度
    GetOUT();       // 计算输出增量 △kp、△ki、△kd 对应论域值
    detail_kp = Inverse_quantization(kp_max, kp_min, qdetail_kp);    //去模糊化得到增量 △kp
    detail_ki = Inverse_quantization(ki_max, ki_min, qdetail_ki);    //去模糊化得到增量 △ki
    detail_kd = Inverse_quantization(kd_max, kd_min, qdetail_kd);    //去模糊化得到增量 △kd
    qdetail_kd = 0;
    qdetail_ki = 0;
    qdetail_kp = 0;

    kp = kp + detail_kp;    //得到最终的 kp 值
    ki = ki + detail_ki;    //得到最终的 ki 值
    kd = kd + detail_kd;    //得到最终的 kd 值
    if (kp < 0)
        kp = 0;
    if (ki < 0)
        ki = 0;
    if (kd < 0)
        kd = 0;
    detail_kp = 0;
    detail_ki = 0;
        detail_kd = 0;
        int output = kp*(error) + kd * (error - error_pre );    //计算最终的输出
    return output;
}


///区间映射函数
float Quantization(float maximum,float minimum,float x)
{
    float qvalues= 6.0 *(abs(x)-minimum)/(maximum - minimum)-3;
    return qvalues;
}

//输入e与de/dt隶属度计算函数
void Get_grad_membership(float error)
{
    if (error > e_membership_values[0] && error < e_membership_values[6])
    {
        for (int i = 0; i < num_area - 2; i++)
        {
            if (error >= e_membership_values[i] && error <= e_membership_values[i + 1])
            {
                e_gradmembership[0] = -(error - e_membership_values[i + 1]) / (e_membership_values[i + 1] - e_membership_values[i]);
                e_gradmembership[1] = 1+(error - e_membership_values[i + 1]) / (e_membership_values[i + 1] - e_membership_values[i]);
                e_grad_index[0] = i;
                e_grad_index[1] = i + 1;
                break;
            }
        }
    }
    else
    {
        if (error <= e_membership_values[0])
        {
            e_gradmembership[0] = 1;
            e_gradmembership[1] = 0;
            e_grad_index[0] = 0;
            e_grad_index[1] = -1;
        }
        else if (error >= e_membership_values[6])
        {
            e_gradmembership[0] = 1;
            e_gradmembership[1] = 0;
            e_grad_index[0] = 6;
            e_grad_index[1] = -1;
        }
    }
}


//反区间映射函数
float Inverse_quantization(float maximum, float minimum, float qvalues)
{
    float x = (maximum - minimum) *(qvalues + 3)/6 + minimum;
    return x;
}


int Rotary_compensate;
int Garge_compensate;
extern int trackStage;
//int Fuzzy_Turning_PID(int actual, int set)
//{
//    error_Turning = set - actual;
//      error_c_Turning = error_Turning - error_pre_Turning;
//      FuzzyPID();    //初始化PID参数
//      err_Turning = FuzzyPID_Gyro_controller(e_max_Turning,  e_min_Turning,  ec_max_Turning,  ec_min_Turning,  kp_max_Turning*10,  kp_min_Turning*10,  error_Turning,  error_c_Turning,  ki_max_Turning*10,  ki_min_Turning*10, kd_max_Turning*10, kd_min_Turning*10,error_pre_Turning  , error_ppre_Turning);  //模糊PID控制实现函数
//      error_pre_Turning = error_Turning;
//      error_ppre_Turning = error_pre_Turning;
//      Fuzzy_Turning_Pwm = err_Turning;
//      return  Fuzzy_Turning_Pwm;
//
//
//    }
//int Fuzzy_IND_Turning_PID(float actual, float set)
//{
//   error_ind_Turning = set - actual;
//   error_c_ind_Turning = error_ind_Turning - error_pre_ind_Turning;
//   FuzzyPID();    //初始化PID参数
//   err_ind_Turning = FuzzyPID_Gyro_controller(e_max_ind_Turning,  e_min_ind_Turning,  ec_max_ind_Turning,  ec_min_ind_Turning,  kp_max_ind_Turning*10,  kp_min_ind_Turning*10,  error_ind_Turning,  error_c_ind_Turning,  ki_max_ind_Turning*10,  ki_min_ind_Turning*10, kd_max_ind_Turning*10, kd_min_ind_Turning*10,error_pre_ind_Turning  , error_ppre_ind_Turning);  //模糊PID控制实现函数
//   error_pre_ind_Turning = error_ind_Turning;
//   error_ppre_ind_Turning = error_pre_ind_Turning;
//   Fuzzy_ind_Turning_Pwm = err_ind_Turning;
//   return  Fuzzy_ind_Turning_Pwm;
//
//    }
//int Fuzzy_Gyro_PID(float actual, float set)
//{
//   error_gyro = set - actual;
//   error_c_gyro = error_gyro - error_pre_gyro;
//   FuzzyPID();    //初始化PID参数
//   err_gyro = FuzzyPIDcontroller(e_max_gyro,  e_min_gyro,  ec_max_gyro,  ec_min_gyro,  kp_max_gyro,  kp_min_gyro,  error_gyro,  error_c_gyro,  ki_max_gyro,  ki_min_gyro, kd_max_gyro, kd_min_gyro,error_pre_gyro, error_ppre_gyro);  //模糊PID控制实现函数
//   error_pre_gyro = error_gyro;
//   error_ppre_ind_Turning = error_ppre_gyro;
//   Fuzzy_gyro_Pwm = err_gyro;
//   return  Fuzzy_gyro_Pwm;
//
//    }

int Fuzzy_Turning_PID(int actual, int set)
{
    error_Turning = set - actual;
    error_c_Turning = error_Turning - error_pre_Turning;
    FuzzyPID();    // 初始化PID参数

    // 【修改点】对所有 int32 变量添加 (float) 强转，常数改为 10.0f
    err_Turning = FuzzyPID_Gyro_controller(
        e_max_Turning,  e_min_Turning,  ec_max_Turning,  ec_min_Turning,
        kp_max_Turning * 10.0f,  kp_min_Turning * 10.0f,
        (float)error_Turning,  (float)error_c_Turning,
        ki_max_Turning * 10.0f,  ki_min_Turning * 10.0f,
        kd_max_Turning * 10.0f,  kd_min_Turning * 10.0f,
        (float)error_pre_Turning, (float)error_ppre_Turning
    );

    error_pre_Turning = error_Turning;
    error_ppre_Turning = error_pre_Turning;
    Fuzzy_Turning_Pwm = err_Turning;
    return  Fuzzy_Turning_Pwm;
}

int Fuzzy_IND_Turning_PID(float actual, float set)
{
    error_ind_Turning = (int32)(set - actual); // 顺手规范类型
    error_c_ind_Turning = error_ind_Turning - error_pre_ind_Turning;
    FuzzyPID();    // 初始化PID参数

    // 【修改点】对所有 int32 变量添加 (float) 强转，常数改为 10.0f
    err_ind_Turning = FuzzyPID_Gyro_controller(
        e_max_ind_Turning,  e_min_ind_Turning,  ec_max_ind_Turning,  ec_min_ind_Turning,
        kp_max_ind_Turning * 10.0f,  kp_min_ind_Turning * 10.0f,
        (float)error_ind_Turning,  (float)error_c_ind_Turning,
        ki_max_ind_Turning * 10.0f,  ki_min_ind_Turning * 10.0f,
        kd_max_ind_Turning * 10.0f,  kd_min_ind_Turning * 10.0f,
        (float)error_pre_ind_Turning, (float)error_ppre_ind_Turning
    );

    error_pre_ind_Turning = error_ind_Turning;
    error_ppre_ind_Turning = error_pre_ind_Turning;
    Fuzzy_ind_Turning_Pwm = err_ind_Turning;
    return  Fuzzy_ind_Turning_Pwm;
}

int Fuzzy_Gyro_PID(float actual, float set)
{
    error_gyro = (int32)(set - actual); // 顺手规范类型
    error_c_gyro = error_gyro - error_pre_gyro;
    FuzzyPID();    // 初始化PID参数

    // 【修改点】对所有 int32 变量添加 (float) 强转
    err_gyro = FuzzyPIDcontroller(
        e_max_gyro,  e_min_gyro,  ec_max_gyro,  ec_min_gyro,
        kp_max_gyro,  kp_min_gyro,
        (float)error_gyro,  (float)error_c_gyro,
        ki_max_gyro,  ki_min_gyro,
        kd_max_gyro,  kd_min_gyro,
        (float)error_pre_gyro, (float)error_ppre_gyro
    );

    error_pre_gyro = error_gyro;
    error_ppre_gyro = error_pre_gyro; // 【🔥 Bug 修复：从 error_ppre_ind_Turning 改回 error_ppre_gyro】
    Fuzzy_gyro_Pwm = err_gyro;
    return  Fuzzy_gyro_Pwm;
}

