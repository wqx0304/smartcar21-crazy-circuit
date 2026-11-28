#ifndef CODE_MATH_LIB_H_
#define CODE_MATH_LIB_H_

#include "stdio.h"
#include "math.h"
#include "zf_common_headfile.h"


#define USE_FASTMATH (1)//1 - USE , 0 - NOT-USE

#if USE_FASTMATH
    #define RADTODEG(x) ((x) * 57.295779513082320876798154814105f)
    #define DEGTORAD(x) ((x) * 0.01745329251994329576923690768489f)// 2π/360°

    //translate from the DSP instruction of a DSP Library.
    #ifndef PI
        #define PI (3.1415926535897932384626433832795f)
    #endif

    #define PI_2 (1.5707963267948966192313216916398f)
    #define PI_3 (1.0471975511965977461542144610932f)
    #define PI_4 (0.78539816339744830961566084581988f)
    #define PI_6 (0.52359877559829887307710723054658f)
    #define TWO_MINUS_ROOT3 (0.26794919243112270647255365849413f)
    #define SQRT3_MINUS_1 (0.73205080756887729352744634150587f)
    #define SQRT3 (1.7320508075688772935274463415059f)
    #define EPS_FLOAT (+3.452669830012e-4f)

    float invSqrt(float x);
    float FastSqrtI(float x);
    float FastSqrt(float x);
    float FastSin(float x);
    float FastCos(float x);
    float FastTan(float x);
    float FastAsin(float x);
    float FastAtan2(float y, float x);
    float kamake_sqr(float number);
    int QuickEstimationSquareRoot(int val);

    //////////////////////////////////////////////////////////////////////////
    #define X_MAX    (+9.099024257348e3f)
    #define INV_PI_2 ( 0.63661977236758134307553505349006f)
    #define PI_2_C1  ( 1.5703125f)
    #define PI_2_C2  ( 4.84466552734375e-4f)
    #define PI_2_C3  (-6.39757837755768678308360248557e-7f)

    #define TANP_COEF1    (-1.113614403566e-1f)
    #define TANP_COEF2    (+1.075154738488e-3f)
    #define TANQ_COEF0    (+1.000000000000f)
    #define TANQ_COEF1    (-4.446947720281e-1f)
    #define TANQ_COEF2    (+1.597339213300e-2f)

    //////////////////////////////////////////////////////////////////////////
    //Coefficients used for atan/atan2
    #define ATANP_COEF0 (-1.44008344874f)
    #define ATANP_COEF1 (-7.20026848898e-1f)
    #define ATANQ_COEF0 (+4.32025038919f)
    #define ATANQ_COEF1 (+4.75222584599f)
    //Coefficients used for asin/acos
    #define ASINP_COEF1 (-2.7516555290596f)
    #define ASINP_COEF2 (+2.9058762374859f)
    #define ASINP_COEF3 (-5.9450144193246e-1f)
    #define ASINQ_COEF0 (-1.6509933202424e+1f)
    #define ASINQ_COEF1 (+2.4864728969164e+1f)
    #define ASINQ_COEF2 (-1.0333867072113e+1f)

#endif

//1 - USE , 0 - NOT-USE
#define USE_MY_MATH_LIB (0)

#if USE_MY_MATH_LIB
    float invSqrt(float x);
    float mySqrt(float x);
    int Taylor_log(int x);
    float mySin(float x);
    float myCos(float x);
    float my_sin(float ang);


#endif

#define SOUTHLACKFLASH_LEASTSQAUREMETHOD (1)
#if (SOUTHLACKFLASH_LEASTSQAUREMETHOD)
    void LSQ_1_INT(int x[],int y[],int num,float *k,float *b,float *rc);
    void LSQ_1_INT(int x[],int y[],int num,float *k,float *b,float *rc);
#endif

#define GYRO_MATH_LIB (1)

#if GYRO_MATH_LIB
    #define gyro_ANGLE_MAX       180.0f
    #define gyro_ANGLE_MIN       -180.0f
#ifndef gyro_PI
    #define gyro_PI              (3.14159265f)
#endif

    #define gyro_LIMIT( x,min,max )  ( (x) < (min)  ? (min) : ( (x) > (max) ? (max) : (x) ))
    #define gyro_ABS(x)                          ((x)>0?(x):-(x))
    #define gyro_DIV(Number, Prescaler, Threshold) ((Prescaler == 0.0f)? Threshold: (Number/Prescaler))
    #define gyro_Power2(x)                   (x * x)
    #define gyro_MAX_2(x,y)                  ((x >= y)? x: y)
    #define gyro_MAX_3(x,y,z)                ((z >= MAX_2(x,y))? z: MAX_2(x,y))

    float gyro_sqrt(float number);
    float gyro_translateAngle(float angle);
    float gyro_sin(float angle);
    float gyro_cos(float angle);
    float gyro_tan(float angle);
    float gyro_arctan1(float tan);
    float gyro_arctan2(float x, float y);
    float gyro_arcsin(float i);
    float gyro_exp(float x);
#endif



#endif /* CODE_MATH_LIB_H_ */
