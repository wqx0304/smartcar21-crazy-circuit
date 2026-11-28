//
////#ifndef CODE_FILTER_H_
////#define CODE_FILTER_H_
////
////typedef struct
////{
////    float x;
////    float y;
////    float z;
////}imu_t;
////
////
////#define     Pi    3.14159265                  //PI圆周率
////
////float Kalman_Filter_x(float Accel,float Gyro);
////float Kalman_Filter_y(float Accel,float Gyro);
////void Get_Angle(void);
////void offset_init(void);
////
////
/////*
//// * NOTES: n Dimension means the state is n dimension,
//// * measurement always 1 dimension
//// */
////
/////* 1 Dimension */
////typedef struct {
////    float x;  /* state */
////    float A;  /* x(n)=A*x(n-1)+u(n),u(n)~N(0,q) */
////    float H;  /* z(n)=H*x(n)+w(n),w(n)~N(0,r)   */
////    float q;  /* process(predict) noise convariance */
////    float r;  /* measure noise convariance */
////    float p;  /* estimated error convariance */
////    float gain;
////} kalman1_state;
////
/////* 2 Dimension */
////typedef struct {
////    float x[2];     /* state: [0]-angle [1]-diffrence of angle, 2x1 */
////    float A[2][2];  /* X(n)=A*X(n-1)+U(n),U(n)~N(0,q), 2x2 */
////    float H[2];     /* Z(n)=H*X(n)+W(n),W(n)~N(0,r), 1x2   */
////    float q[2];     /* process(predict) noise convariance,2x1 [q0,0; 0,q1] */
////    float r;        /* measure noise convariance */
////    float p[2][2];  /* estimated error convariance,2x2 [p0 p1; p2 p3] */
////    float gain[2];  /* 2x1 */
////} kalman2_state;
////
////void kalman1_init(kalman1_state *state, float init_x, float init_p);
////float kalman1_filter(kalman1_state *state, float z_measure);
////void kalman_acc_init(kalman1_state *state, float init_x, float init_p);
////void kalman2_init(kalman2_state *state, float *init_x, float (*init_p)[2]);
////float kalman2_filter(kalman2_state *state, float z_measure);
////
////
////
////
////
////#endif /* CODE_FILTER_H_ */
//#ifndef CODE_FILTER_H_
//#define CODE_FILTER_H_
//
//// ---------------------------------------------------------
//// 保留原有的结构体和宏定义
//// ---------------------------------------------------------
//typedef struct
//{
//    float x;
//    float y;
//    float z;
//} imu_t;
//
//#define Pi 3.14159265                  // PI圆周率
//
//// ---------------------------------------------------------
//// 声明全局变量，供其他文件 (如 PID 控制逻辑) 外部调用
//// ---------------------------------------------------------
//
//// 1. 硬件解算后的欧拉角 (单位：度 °)
//extern float Roll;
//extern float Pitch;
//extern float Yaw;
//
//// 2. 转换后的真实物理角速度 (单位：°/s)
//extern float Gyro_X;
//extern float Gyro_Y;
//extern float Gyro_Z;
//
//// 3. 转换后的真实物理加速度 (单位：g)
//extern float Accel_X;
//extern float Accel_Y;
//extern float Accel_Z;
//
//// 保留原有的 Z 轴角速度整形变量 (如果你之前的转弯逻辑强依赖它)
//extern int Get_gyro_z;
//
//// ---------------------------------------------------------
//// 核心功能函数声明
//// ---------------------------------------------------------
//void Get_Angle(void);
//void offset_init(void);
//
//#endif /* CODE_FILTER_H_ */




#ifndef CODE_FILTER_H_
#define CODE_FILTER_H_

typedef struct
{
    float x;
    float y;
    float z;
}imu_t;


#define     PI    3.14159265                  //PI圆周率

float Kalman_Filter_x(float Accel,float Gyro);
float Kalman_Filter_y(float Accel,float Gyro);
void Get_Angle(void);
void offset_init(void);


/*
 * NOTES: n Dimension means the state is n dimension,
 * measurement always 1 dimension
 */

/* 1 Dimension */
typedef struct {
    float x;  /* state */
    float A;  /* x(n)=A*x(n-1)+u(n),u(n)~N(0,q) */
    float H;  /* z(n)=H*x(n)+w(n),w(n)~N(0,r)   */
    float q;  /* process(predict) noise convariance */
    float r;  /* measure noise convariance */
    float p;  /* estimated error convariance */
    float gain;
} kalman1_state;

/* 2 Dimension */
typedef struct {
    float x[2];     /* state: [0]-angle [1]-diffrence of angle, 2x1 */
    float A[2][2];  /* X(n)=A*X(n-1)+U(n),U(n)~N(0,q), 2x2 */
    float H[2];     /* Z(n)=H*X(n)+W(n),W(n)~N(0,r), 1x2   */
    float q[2];     /* process(predict) noise convariance,2x1 [q0,0; 0,q1] */
    float r;        /* measure noise convariance */
    float p[2][2];  /* estimated error convariance,2x2 [p0 p1; p2 p3] */
    float gain[2];  /* 2x1 */
} kalman2_state;

void kalman1_init(kalman1_state *state, float init_x, float init_p);
float kalman1_filter(kalman1_state *state, float z_measure);
void kalman_acc_init(kalman1_state *state, float init_x, float init_p);
void kalman2_init(kalman2_state *state, float *init_x, float (*init_p)[2]);
float kalman2_filter(kalman2_state *state, float z_measure);




#endif /* CODE_FILTER_H_ */

