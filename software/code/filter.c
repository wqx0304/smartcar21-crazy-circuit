#include "filter.h"
#include "zf_common_headfile.h"
#include "zf_device_imu660rc.h"




// 声明全局变量供其他文件（如 PID 控制）调用
float Roll, Pitch, Yaw;
float Gyro_X, Gyro_Y, Gyro_Z;
float Accel_X, Accel_Y, Accel_Z;

int Get_gyro_z;
imu_t gyro_offset = {0, 0, 0};

/**************************************************************************
Function: Get_Angle (现已升级为获取所有 IMU 参数)
Input   : none
Output  : none
函数功能：获取姿态角、物理角速度、物理加速度
**************************************************************************/
void Get_Angle(void)
{
    // =========================================================
    // 1. 获取硬件解算的姿态角 (直接得出，单位：度 °)
    // =========================================================
    Roll  = imu660rc_roll;
    Pitch = imu660rc_pitch;
    Yaw   = imu660rc_yaw;

    // =========================================================
    // 2. 获取三轴角速度 (转为物理单位：°/s，即 dps)
    // =========================================================
    // 原代码是除以 16.4，RC 驱动提供了转换宏，它会自动根据你初始化的量程去除非线性因子
    Gyro_X = imu660rc_gyro_transition(imu660rc_gyro_x);
    Gyro_Y = imu660rc_gyro_transition(imu660rc_gyro_y);

    // Z轴通常需要减去上电静止时的零偏
    Gyro_Z = imu660rc_gyro_transition(imu660rc_gyro_z - gyro_offset.z);

    // 保留你原有的 Get_gyro_z 逻辑 (四舍五入取整)
    Get_gyro_z = (int32)(Gyro_Z + 0.5f);

    // =========================================================
    // 3. 获取三轴加速度 (转为物理单位：g，1g ≈ 9.8m/s²)
    // =========================================================
    // 同样使用 RC 驱动自带的宏进行单位换算
    Accel_X = imu660rc_acc_transition(imu660rc_acc_x);
    Accel_Y = imu660rc_acc_transition(imu660rc_acc_y);
    Accel_Z = imu660rc_acc_transition(imu660rc_acc_z);

    // 如果你依然需要用纯加速度计算出的绝对倾角（比如做特定姿态的限幅保护）：
    // float Accel_Angle_x = atan2(Accel_Y, Accel_Z) * 180 / Pi;
    // float Accel_Angle_y = atan2(Accel_X, Accel_Z) * 180 / Pi;
    // float Accel_Angle_z = atan2(Accel_X, Accel_Y) * 180 / Pi;
}

void offset_init(void)
{
    // 注意：开启硬件四元数后，数据是随 120Hz 中断更新的
    // 不能像以前那样用 for 循环无脑死等了，这会瞬间跑完但数据根本没变

    int32 temp_z = 0;

    // 清空历史偏差
    gyro_offset.z = 0;

    // 等待一小段时间，让中断自然触发收集数据 (例如收集 500ms，大概 60 次中断)
    for (uint16_t i = 0; i < 50; i++)
    {
        system_delay_ms(10); // 每次延时 10ms，期间硬件中断会更新 imu660rc_gyro_z
        temp_z += imu660rc_gyro_z;
    }

    // 取平均值作为零偏
    gyro_offset.z = temp_z / 50.0f;
}

//void kalman1_init(kalman1_state *state, float init_x, float init_p)
//{
//    state->x = init_x;
//    state->p = init_p;
//    state->A = 1;
//    state->H = 1;
//    state->q = 1e-4;//10e-6;  /* predict noise convariance */
//    state->r = 10e-3;//10e-5;  /* measure error convariance */
//}
//void kalman_acc_init(kalman1_state *state, float init_x, float init_p)
//{
//    state->x = init_x;
//    state->p = init_p;
//    state->A = 1;
//    state->H = 1;
//    state->q = 1e-3;//10e-6;  /* predict noise convariance */
//    state->r = 2e-2;//10e-5;  /* measure error convariance */数值越大越拉不动
//}
///*
// * @brief
// *   1 Dimension Kalman filter
// * @inputs
// *   state - Klaman filter structure
// *   z_measure - Measure value
// * @outputs
// * @retval
// *   Estimated result
// */
//float kalman1_filter(kalman1_state *state, float z_measure)
//{
//    /* Predict */
//    state->x = state->A * state->x;
//    state->p = state->A * state->A * state->p + state->q;  /* p(n|n-1)=A^2*p(n-1|n-1)+q */
//
//    /* Measurement */
//    state->gain = state->p * state->H / (state->p * state->H * state->H + state->r);
//    state->x = state->x + state->gain * (z_measure - state->H * state->x);
//    state->p = (1 - state->gain * state->H) * state->p;
//
//    return state->x;
//}
//
///*
// * @brief
// *   Init fields of structure @kalman1_state.
// *   I make some defaults in this init function:
// *     A = {{1, 0.1}, {0, 1}};
// *     H = {1,0};
// *   and @q,@r are valued after prior tests.
// *
// *   NOTES: Please change A,H,q,r according to your application.
// *
// * @inputs
// * @outputs
// * @retval
// */
//void kalman2_init(kalman2_state *state, float *init_x, float (*init_p)[2])
//{
//    state->x[0]    = 0;
//    state->x[1]    = 0;
//    state->p[0][0] = 500;
//    state->p[0][1] = 0;
//    state->p[1][0] = 0;
//    state->p[1][1] = 500;
//    //state->A       = {{1, 0.002}, {0, 1}};
//    state->A[0][0] = 1;
//    state->A[0][1] = 0.002;
//    state->A[1][0] = 0;
//    state->A[1][1] = 1;
//    //state->H       = {1,0};
//    state->H[0]    = 1;
//    state->H[1]    = 0;
//    //state->q       = {{10e-6,0}, {0,10e-6}};  /* measure noise convariance */
//    state->q[0]    = 10e-7;
//    state->q[1]    = 10e-7;
//    state->r       = 10e-7;  /* estimated error convariance */
//}
//
///*
// * @brief
// *   2 Dimension kalman filter
// * @inputs
// *   state - Klaman filter structure
// *   z_measure - Measure value
// * @outputs
// *   state->x[0] - Updated state value, Such as angle,velocity
// *   state->x[1] - Updated state value, Such as diffrence angle, acceleration
// *   state->p    - Updated estimated error convatiance matrix
// * @retval
// *   Return value is equals to state->x[0], so maybe angle or velocity.
// */
//float kalman2_filter(kalman2_state *state, float z_measure)
//{
//    float temp0 = 0.0f;
//    float temp1 = 0.0f;
//    float temp = 0.0f;
//
//    /* Step1: Predict */
//    state->x[0] = state->A[0][0] * state->x[0] + state->A[0][1] * state->x[1];
//    state->x[1] = state->A[1][0] * state->x[0] + state->A[1][1] * state->x[1];
//    /* p(n|n-1)=A^2*p(n-1|n-1)+q */
//    state->p[0][0] = state->A[0][0] * state->p[0][0] + state->A[0][1] * state->p[1][0] + state->q[0];
//    state->p[0][1] = state->A[0][0] * state->p[0][1] + state->A[1][1] * state->p[1][1];
//    state->p[1][0] = state->A[1][0] * state->p[0][0] + state->A[0][1] * state->p[1][0];
//    state->p[1][1] = state->A[1][0] * state->p[0][1] + state->A[1][1] * state->p[1][1] + state->q[1];
//
//    /* Step2: Measurement */
//    /* gain = p * H^T * [r + H * p * H^T]^(-1), H^T means transpose. */
//    temp0 = state->p[0][0] * state->H[0] + state->p[0][1] * state->H[1];
//    temp1 = state->p[1][0] * state->H[0] + state->p[1][1] * state->H[1];
//    temp  = state->r + state->H[0] * temp0 + state->H[1] * temp1;
//    state->gain[0] = temp0 / temp;
//    state->gain[1] = temp1 / temp;
//    /* x(n|n) = x(n|n-1) + gain(n) * [z_measure - H(n)*x(n|n-1)]*/
//    temp = state->H[0] * state->x[0] + state->H[1] * state->x[1];
//    state->x[0] = state->x[0] + state->gain[0] * (z_measure - temp);
//    state->x[1] = state->x[1] + state->gain[1] * (z_measure - temp);
//
//    /* Update @p: p(n|n) = [I - gain * H] * p(n|n-1) */
//    state->p[0][0] = (1 - state->gain[0] * state->H[0]) * state->p[0][0];
//    state->p[0][1] = (1 - state->gain[0] * state->H[1]) * state->p[0][1];
//    state->p[1][0] = (1 - state->gain[1] * state->H[0]) * state->p[1][0];
//    state->p[1][1] = (1 - state->gain[1] * state->H[1]) * state->p[1][1];
//
//    return state->x[0];
//}
//
///**************************************************************************
//Function: Simple Kalman filter
//Input   : acceleration、angular velocity
//Output  : none
//函数功能：获取x轴角度简易卡尔曼滤波
//入口参数：加速度获取的角度、角速度
//返回  值：x轴角速度
//**************************************************************************/
//float dt=0.01;       //每5ms进行一次滤波
//float Kalman_Filter_x(float Accel,float Gyro)
//{
//    static float angle_dot;
//    static float angle;
//    float Q_angle=0.001; // 过程噪声的协方差
//    float Q_gyro=0.003; //0.003 过程噪声的协方差 过程噪声的协方差为一个一行两列矩阵
//    float R_angle=0.5;      // 测量噪声的协方差 既测量偏差
//    char  C_0 = 1;
//    static float Q_bias, Angle_err;
//    static float PCt_0, PCt_1, E;
//    static float K_0, K_1, t_0, t_1;
//    static float Pdot[4] ={0,0,0,0};
//    static float PP[2][2] = { { 1, 0 },{ 0, 1 } };
//    angle+=(Gyro - Q_bias) * dt; //先验估计
//    Pdot[0]=Q_angle - PP[0][1] - PP[1][0]; // Pk-先验估计误差协方差的微分
//
//    Pdot[1]=-PP[1][1];
//    Pdot[2]=-PP[1][1];
//    Pdot[3]=Q_gyro;
//    PP[0][0] += Pdot[0] * dt;   // Pk-先验估计误差协方差微分的积分
//    PP[0][1] += Pdot[1] * dt;   // =先验估计误差协方差
//    PP[1][0] += Pdot[2] * dt;
//    PP[1][1] += Pdot[3] * dt;
//
//    Angle_err = Accel - angle;  //zk-先验估计
//
//    PCt_0 = C_0 * PP[0][0];
//    PCt_1 = C_0 * PP[1][0];
//
//    E = R_angle + C_0 * PCt_0;
//
//    K_0 = PCt_0 / E;
//    K_1 = PCt_1 / E;
//
//    t_0 = PCt_0;
//    t_1 = C_0 * PP[0][1];
//
//    PP[0][0] -= K_0 * t_0;       //后验估计误差协方差
//    PP[0][1] -= K_0 * t_1;
//    PP[1][0] -= K_1 * t_0;
//    PP[1][1] -= K_1 * t_1;
//
//    angle   += K_0 * Angle_err;  //后验估计
//    Q_bias  += K_1 * Angle_err;  //后验估计
//    angle_dot   = Gyro - Q_bias;     //输出值(后验估计)的微分=角速度
//    return angle;
//}
///**************************************************************************
//Function: First order complementary filtering
//Input   : acceleration、angular velocity
//Output  : none
//函数功能：一阶互补滤波
//入口参数：加速度获取的角度、角速度
//返回  值：x轴角速度
//**************************************************************************/
//float Complementary_Filter_x(float angle_m, float gyro_m)
//{
//     static float angle;
//     float K1 =0.4;
//   angle = K1 * angle_m+ (1-K1) * (angle + gyro_m * dt);
//     return angle;
//}
//
///**************************************************************************
//Function: Simple Kalman filter
//Input   : acceleration、angular velocity
//Output  : none
//函数功能：获取y轴角度简易卡尔曼滤波
//入口参数：加速度获取的角度、角速度
//返回  值：y轴角速度
//**************************************************************************/
//float Kalman_Filter_y(float Accel,float Gyro)
//{
//    static float angle_dot;
//    static float angle;
//    float Q_angle=0.001; // 过程噪声的协方差
//    float Q_gyro=0.003; //0.003 过程噪声的协方差 过程噪声的协方差为一个一行两列矩阵
//    float R_angle=0.5;      // 测量噪声的协方差 既测量偏差
//    char  C_0 = 1;
//    static float Q_bias, Angle_err;
//    static float PCt_0, PCt_1, E;
//    static float K_0, K_1, t_0, t_1;
//    static float Pdot[4] ={0,0,0,0};
//    static float PP[2][2] = { { 1, 0 },{ 0, 1 } };
//    angle+=(Gyro - Q_bias) * dt; //先验估计
//    Pdot[0]=Q_angle - PP[0][1] - PP[1][0]; // Pk-先验估计误差协方差的微分
//    Pdot[1]=-PP[1][1];
//    Pdot[2]=-PP[1][1];
//    Pdot[3]=Q_gyro;
//    PP[0][0] += Pdot[0] * dt;   // Pk-先验估计误差协方差微分的积分
//    PP[0][1] += Pdot[1] * dt;   // =先验估计误差协方差
//    PP[1][0] += Pdot[2] * dt;
//    PP[1][1] += Pdot[3] * dt;
//    Angle_err = Accel - angle;  //zk-先验估计
//
//    PCt_0 = C_0 * PP[0][0];
//    PCt_1 = C_0 * PP[1][0];
//
//    E = R_angle + C_0 * PCt_0;
//
//    K_0 = PCt_0 / E;
//    K_1 = PCt_1 / E;
//
//    t_0 = PCt_0;
//    t_1 = C_0 * PP[0][1];
//
//    PP[0][0] -= K_0 * t_0;       //后验估计误差协方差
//    PP[0][1] -= K_0 * t_1;
//    PP[1][0] -= K_1 * t_0;
//    PP[1][1] -= K_1 * t_1;
//
//    angle   += K_0 * Angle_err;    //后验估计
//    Q_bias  += K_1 * Angle_err;  //后验估计
//    angle_dot   = Gyro - Q_bias;    //输出值(后验估计)的微分=角速度
//    return angle;
//}
//
///**************************************************************************
//Function: First order complementary filtering
//Input   : acceleration、angular velocity
//Output  : none
//函数功能：一阶互补滤波
//入口参数：加速度获取的角度、角速度
//返回  值：y轴角速度
//**************************************************************************/
//float Complementary_Filter_y(float angle_m, float gyro_m)
//{
//     static float angle;
//     float K1 =0.4;
//   angle = K1 * angle_m+ (1-K1) * (angle + gyro_m * dt);
//     return angle;
//}
//
//#define LOOP_NUM 300
//
//imu_t gyro_offset = {0, 0, 0}; //初始 陀螺仪零漂XYZ轴角度
//
//float Roll,Pitch,Yaw;
//extern  float get_gyro_z;
////extern  int   Get_gyro_z;
///**************************************************************************
//Function: Get angle
//Input   : none
//Output  : none
//函数功能：获取角度
//入口参数：无
//返回  值：无
//**************************************************************************/
//void Get_Angle(void)
//{
//    float Accel_Y,Accel_Z,Accel_X,Accel_Angle_x,Accel_Angle_y,Gyro_X,Gyro_Z,Gyro_Y,Accel_Angle_z;
//
//
//        imu660ra_get_acc();
//        imu660ra_get_gyro();
//        Gyro_X=imu660ra_gyro_x;    //读取X轴陀螺仪
//        Gyro_Y=imu660ra_gyro_y;    //读取Y轴陀螺仪
//        Gyro_Z=imu660ra_gyro_z;    //读取Z轴陀螺仪
//        Accel_X=imu660ra_acc_x; //读取X轴加速度计
//        Accel_Y=imu660ra_acc_y; //读取X轴加速度计
//        Accel_Z=imu660ra_acc_z; //读取Z轴加速度计
//        if(Gyro_X>32768)  Gyro_X-=65536;                 //数据类型转换  也可通过short强制类型转换
//        if(Gyro_Y>32768)  Gyro_Y-=65536;                 //数据类型转换  也可通过short强制类型转换
//        if(Gyro_Z>32768)  Gyro_Z-=65536;                 //数据类型转换
//        if(Accel_X>32768) Accel_X-=65536;                //数据类型转换
//        if(Accel_Y>32768) Accel_Y-=65536;                //数据类型转换
//        if(Accel_Z>32768) Accel_Z-=65536;                //数据类型转换
//        Accel_Angle_x=atan2(Accel_Y,Accel_Z)*180/PI;     //计算倾角，转换单位为度
//        Accel_Angle_y=atan2(Accel_X,Accel_Z)*180/PI;     //计算倾角，转换单位为度
//        Accel_Angle_z=atan2(Accel_X,Accel_Y)*180/PI;     //计算倾角，转换单位为度
//        Gyro_X=Gyro_X/16.4;                              //陀螺仪量程转换，量程±2000°/s对应灵敏度16.4，可查手册
//        Gyro_Y=Gyro_Y/16.4;                              //陀螺仪量程转换
////        Gyro_Z=(Gyro_Z-gyro_offset.z)/16.4;
//
//
////        Angle_Z += get_gyro_z*0.003;
////          Yaw = -Complementary_Filter_x(Accel_Angle_z,Gyro_Z);//卡尔曼滤波
////        Yaw += Gyro_Z*0.003;//可用
//        Roll = -Complementary_Filter_y(Accel_Angle_y,Gyro_Y);
//        //Yaw = -Complementary_Filter_x(Accel_Angle_z,Gyro_Z);
////        get_gyro_z = Gyro_Z;
//        Get_gyro_z=(int32)(imu660ra_gyro_z/16.4384+0.5f);
//}
//
//
///**************************************************************************
//Function: 解决陀螺仪零飘
//Input   : none
//Output  : none
//**************************************************************************/
//void offset_init(void)
//{
//
//    for (uint16_t i = 0; i < LOOP_NUM; i++)
//    {
//          imu660ra_get_gyro();
//          gyro_offset.z += imu660ra_gyro_z;
//    }
//      gyro_offset.z /=   LOOP_NUM-2;
//}


