/*数学函数库！*/
#include "Math_Lib.h"

#if USE_FASTMATH

#define FAST_SIN_TABLE_SIZE (512)
//-----------------------------------------------------------------------------
// @brief   快速平方分之一
// @param   需要计算的数
// @return  结果
// Sample usage:
//-----------------------------------------------------------------------------
float invSqrt(float x) {
    float halfx = 0.5f * x;
    float y = x;
    long i = *(long*)&y;
    i = 0x5f3759df - (i>>1);
    y = *(float*)&i;
    y = y * (1.5f - (halfx * y * y));
    return y;
}
// Quake inverse square root
float FastSqrtI(float x)
{
    //////////////////////////////////////////////////////////////////////////
    //less accuracy, more faster
    /*
    L2F l2f;
    float xhalf = 0.5f * x;
    l2f.f = x;

    l2f.i = 0x5f3759df - (l2f.i >> 1);
    x = l2f.f * (1.5f - xhalf * l2f.f * l2f.f);
    return x;
    */
    //////////////////////////////////////////////////////////////////////////
    union {
        unsigned int i;
        float f;
    } l2f;
    l2f.f = x;
    l2f.i = 0x5F1F1412 - (l2f.i >> 1);
    return l2f.f * (1.69000231f - 0.714158168f * x * l2f.f * l2f.f);
}
//快速开方 当前测试环境比sqrt快15倍左右
float FastSqrt(float x)
{
    return x * FastSqrtI(x);
}

float kamake_sqr(float number) {
    long i;
    float x, y;
    const float f = 1.5F;
    x = number * 0.5F;
    y = number;
    i = *(long *) &y;
    i = 0x5f3759df - (i >> 1);
    y = *(float *) &i;
    y = y * (f - (x * y * y));
    y = y * (f - (x * y * y));
    return number * y;
}
int QuickEstimationSquareRoot(int val)//快速估计平方根
{
    //    float ans;
    int high=(val>>1);
    while(high*high>val)high=high>>1;//不断二分直到high的平方小于等于val
    while((high+1)*(high+1)<val)high++;//不断自增直到high+1的平方大于val
    //现在high的平方小于val而high+1的平方大于val，个位值计算完成
    return high;

    //    float low=(val-high*high)/(2.0f*high);//用残差除以2*个位
    //    ans=high+low;
    //    return ans;
}

const float sinTable[FAST_SIN_TABLE_SIZE + 1] = {
    0.00000000f, 0.01227154f, 0.02454123f, 0.03680722f, 0.04906767f, 0.06132074f,
    0.07356456f, 0.08579731f, 0.09801714f, 0.11022221f, 0.12241068f, 0.13458071f,
    0.14673047f, 0.15885814f, 0.17096189f, 0.18303989f, 0.19509032f, 0.20711138f,
    0.21910124f, 0.23105811f, 0.24298018f, 0.25486566f, 0.26671276f, 0.27851969f,
    0.29028468f, 0.30200595f, 0.31368174f, 0.32531029f, 0.33688985f, 0.34841868f,
    0.35989504f, 0.37131719f, 0.38268343f, 0.39399204f, 0.40524131f, 0.41642956f,
    0.42755509f, 0.43861624f, 0.44961133f, 0.46053871f, 0.47139674f, 0.48218377f,
    0.49289819f, 0.50353838f, 0.51410274f, 0.52458968f, 0.53499762f, 0.54532499f,
    0.55557023f, 0.56573181f, 0.57580819f, 0.58579786f, 0.59569930f, 0.60551104f,
    0.61523159f, 0.62485949f, 0.63439328f, 0.64383154f, 0.65317284f, 0.66241578f,
    0.67155895f, 0.68060100f, 0.68954054f, 0.69837625f, 0.70710678f, 0.71573083f,
    0.72424708f, 0.73265427f, 0.74095113f, 0.74913639f, 0.75720885f, 0.76516727f,
    0.77301045f, 0.78073723f, 0.78834643f, 0.79583690f, 0.80320753f, 0.81045720f,
    0.81758481f, 0.82458930f, 0.83146961f, 0.83822471f, 0.84485357f, 0.85135519f,
    0.85772861f, 0.86397286f, 0.87008699f, 0.87607009f, 0.88192126f, 0.88763962f,
    0.89322430f, 0.89867447f, 0.90398929f, 0.90916798f, 0.91420976f, 0.91911385f,
    0.92387953f, 0.92850608f, 0.93299280f, 0.93733901f, 0.94154407f, 0.94560733f,
    0.94952818f, 0.95330604f, 0.95694034f, 0.96043052f, 0.96377607f, 0.96697647f,
    0.97003125f, 0.97293995f, 0.97570213f, 0.97831737f, 0.98078528f, 0.98310549f,
    0.98527764f, 0.98730142f, 0.98917651f, 0.99090264f, 0.99247953f, 0.99390697f,
    0.99518473f, 0.99631261f, 0.99729046f, 0.99811811f, 0.99879546f, 0.99932238f,
    0.99969882f, 0.99992470f, 1.00000000f, 0.99992470f, 0.99969882f, 0.99932238f,
    0.99879546f, 0.99811811f, 0.99729046f, 0.99631261f, 0.99518473f, 0.99390697f,
    0.99247953f, 0.99090264f, 0.98917651f, 0.98730142f, 0.98527764f, 0.98310549f,
    0.98078528f, 0.97831737f, 0.97570213f, 0.97293995f, 0.97003125f, 0.96697647f,
    0.96377607f, 0.96043052f, 0.95694034f, 0.95330604f, 0.94952818f, 0.94560733f,
    0.94154407f, 0.93733901f, 0.93299280f, 0.92850608f, 0.92387953f, 0.91911385f,
    0.91420976f, 0.90916798f, 0.90398929f, 0.89867447f, 0.89322430f, 0.88763962f,
    0.88192126f, 0.87607009f, 0.87008699f, 0.86397286f, 0.85772861f, 0.85135519f,
    0.84485357f, 0.83822471f, 0.83146961f, 0.82458930f, 0.81758481f, 0.81045720f,
    0.80320753f, 0.79583690f, 0.78834643f, 0.78073723f, 0.77301045f, 0.76516727f,
    0.75720885f, 0.74913639f, 0.74095113f, 0.73265427f, 0.72424708f, 0.71573083f,
    0.70710678f, 0.69837625f, 0.68954054f, 0.68060100f, 0.67155895f, 0.66241578f,
    0.65317284f, 0.64383154f, 0.63439328f, 0.62485949f, 0.61523159f, 0.60551104f,
    0.59569930f, 0.58579786f, 0.57580819f, 0.56573181f, 0.55557023f, 0.54532499f,
    0.53499762f, 0.52458968f, 0.51410274f, 0.50353838f, 0.49289819f, 0.48218377f,
    0.47139674f, 0.46053871f, 0.44961133f, 0.43861624f, 0.42755509f, 0.41642956f,
    0.40524131f, 0.39399204f, 0.38268343f, 0.37131719f, 0.35989504f, 0.34841868f,
    0.33688985f, 0.32531029f, 0.31368174f, 0.30200595f, 0.29028468f, 0.27851969f,
    0.26671276f, 0.25486566f, 0.24298018f, 0.23105811f, 0.21910124f, 0.20711138f,
    0.19509032f, 0.18303989f, 0.17096189f, 0.15885814f, 0.14673047f, 0.13458071f,
    0.12241068f, 0.11022221f, 0.09801714f, 0.08579731f, 0.07356456f, 0.06132074f,
    0.04906767f, 0.03680722f, 0.02454123f, 0.01227154f, 0.00000000f, -0.01227154f,
    -0.02454123f, -0.03680722f, -0.04906767f, -0.06132074f, -0.07356456f,
    -0.08579731f, -0.09801714f, -0.11022221f, -0.12241068f, -0.13458071f,
    -0.14673047f, -0.15885814f, -0.17096189f, -0.18303989f, -0.19509032f,
    -0.20711138f, -0.21910124f, -0.23105811f, -0.24298018f, -0.25486566f,
    -0.26671276f, -0.27851969f, -0.29028468f, -0.30200595f, -0.31368174f,
    -0.32531029f, -0.33688985f, -0.34841868f, -0.35989504f, -0.37131719f,
    -0.38268343f, -0.39399204f, -0.40524131f, -0.41642956f, -0.42755509f,
    -0.43861624f, -0.44961133f, -0.46053871f, -0.47139674f, -0.48218377f,
    -0.49289819f, -0.50353838f, -0.51410274f, -0.52458968f, -0.53499762f,
    -0.54532499f, -0.55557023f, -0.56573181f, -0.57580819f, -0.58579786f,
    -0.59569930f, -0.60551104f, -0.61523159f, -0.62485949f, -0.63439328f,
    -0.64383154f, -0.65317284f, -0.66241578f, -0.67155895f, -0.68060100f,
    -0.68954054f, -0.69837625f, -0.70710678f, -0.71573083f, -0.72424708f,
    -0.73265427f, -0.74095113f, -0.74913639f, -0.75720885f, -0.76516727f,
    -0.77301045f, -0.78073723f, -0.78834643f, -0.79583690f, -0.80320753f,
    -0.81045720f, -0.81758481f, -0.82458930f, -0.83146961f, -0.83822471f,
    -0.84485357f, -0.85135519f, -0.85772861f, -0.86397286f, -0.87008699f,
    -0.87607009f, -0.88192126f, -0.88763962f, -0.89322430f, -0.89867447f,
    -0.90398929f, -0.90916798f, -0.91420976f, -0.91911385f, -0.92387953f,
    -0.92850608f, -0.93299280f, -0.93733901f, -0.94154407f, -0.94560733f,
    -0.94952818f, -0.95330604f, -0.95694034f, -0.96043052f, -0.96377607f,
    -0.96697647f, -0.97003125f, -0.97293995f, -0.97570213f, -0.97831737f,
    -0.98078528f, -0.98310549f, -0.98527764f, -0.98730142f, -0.98917651f,
    -0.99090264f, -0.99247953f, -0.99390697f, -0.99518473f, -0.99631261f,
    -0.99729046f, -0.99811811f, -0.99879546f, -0.99932238f, -0.99969882f,
    -0.99992470f, -1.00000000f, -0.99992470f, -0.99969882f, -0.99932238f,
    -0.99879546f, -0.99811811f, -0.99729046f, -0.99631261f, -0.99518473f,
    -0.99390697f, -0.99247953f, -0.99090264f, -0.98917651f, -0.98730142f,
    -0.98527764f, -0.98310549f, -0.98078528f, -0.97831737f, -0.97570213f,
    -0.97293995f, -0.97003125f, -0.96697647f, -0.96377607f, -0.96043052f,
    -0.95694034f, -0.95330604f, -0.94952818f, -0.94560733f, -0.94154407f,
    -0.93733901f, -0.93299280f, -0.92850608f, -0.92387953f, -0.91911385f,
    -0.91420976f, -0.90916798f, -0.90398929f, -0.89867447f, -0.89322430f,
    -0.88763962f, -0.88192126f, -0.87607009f, -0.87008699f, -0.86397286f,
    -0.85772861f, -0.85135519f, -0.84485357f, -0.83822471f, -0.83146961f,
    -0.82458930f, -0.81758481f, -0.81045720f, -0.80320753f, -0.79583690f,
    -0.78834643f, -0.78073723f, -0.77301045f, -0.76516727f, -0.75720885f,
    -0.74913639f, -0.74095113f, -0.73265427f, -0.72424708f, -0.71573083f,
    -0.70710678f, -0.69837625f, -0.68954054f, -0.68060100f, -0.67155895f,
    -0.66241578f, -0.65317284f, -0.64383154f, -0.63439328f, -0.62485949f,
    -0.61523159f, -0.60551104f, -0.59569930f, -0.58579786f, -0.57580819f,
    -0.56573181f, -0.55557023f, -0.54532499f, -0.53499762f, -0.52458968f,
    -0.51410274f, -0.50353838f, -0.49289819f, -0.48218377f, -0.47139674f,
    -0.46053871f, -0.44961133f, -0.43861624f, -0.42755509f, -0.41642956f,
    -0.40524131f, -0.39399204f, -0.38268343f, -0.37131719f, -0.35989504f,
    -0.34841868f, -0.33688985f, -0.32531029f, -0.31368174f, -0.30200595f,
    -0.29028468f, -0.27851969f, -0.26671276f, -0.25486566f, -0.24298018f,
    -0.23105811f, -0.21910124f, -0.20711138f, -0.19509032f, -0.18303989f,
    -0.17096189f, -0.15885814f, -0.14673047f, -0.13458071f, -0.12241068f,
    -0.11022221f, -0.09801714f, -0.08579731f, -0.07356456f, -0.06132074f,
    -0.04906767f, -0.03680722f, -0.02454123f, -0.01227154f, -0.00000000f
};



//快速正弦 当前测试环境比sin快25倍左右
float FastSin(float x)
{
    float sinVal;
    float fractm;
    float  in; // Temporary variables for input, output
    unsigned short index; // Index variable
    float a, b; // Two nearest output values
    int n;
    float findex;

    // input x is in radians
    // Scale the input to [0 1] range from [0 2*PI] , divide input by 2*pi
    in = x * 0.159154943092f;

    // Calculation of floor value of input
    n = (int) in;

    // Make negative values towards -infinity
    if(x < 0.0f) {
        n--;
    }

    // Map input value to [0 1]
    in = in - (float) n;

    // Calculation of index of the table
    findex = (float) FAST_SIN_TABLE_SIZE * in;
    index = ((unsigned short)findex) & 0x1ff;

    // fractional value calculation
    fractm= findex - (float) index;

    // Read two nearest values of input value from the sin table
    a = sinTable[index];
    b = sinTable[index+1];

    // Linear interpolation process
    sinVal = (1.0f-fractm)*a + fractm*b;

    // Return the output value
    return (sinVal);
}

//快速余弦 当前测试环境比cos快25倍左右
float FastCos(float x)
{
    float cosVal, fractm, in; // Temporary variables for input, output
    unsigned short index; // Index variable
    float a, b; // Two nearest output values
    int n;
    float findex;

    // input x is in radians
    // Scale the input to [0 1] range from [0 2*PI] , divide input by 2*pi, add 0.25 (pi/2) to read sine table
    in = x * 0.159154943092f + 0.25f;

    // Calculation of floor value of input
    n = (int) in;

    // Make negative values towards -infinity
    if(in < 0.0f) {
        n--;
    }

    // Map input value to [0 1]
    in = in - (float) n;

    // Calculation of index of the table
    findex = (float) FAST_SIN_TABLE_SIZE * in;
    index = ((unsigned short)findex) & 0x1ff;

    // fractional value calculation
    fractm = findex - (float) index;

    // Read two nearest values of input value from the cos table
    a = sinTable[index];
    b = sinTable[index+1];

    // Linear interpolation process
    cosVal = (1.0f-fractm)*a + fractm*b;

    // Return the output value
    return (cosVal);
}
//快速正切 当前测试环境比tan快14倍左右
float FastTan(float x)
{
    long n;
    float xn;
    float f, g;
    float x_int, x_fract;
    float result;
    float xnum, xden;

    if ((x > (float)X_MAX) || (x < (float)-X_MAX)) {
        return (float)0.0;
    }

    x_int = (float)((long)(x));
    x_fract = x - x_int;

    g = (float)0.5;
    if (x <= (float)0.0) {
        g = -g;
    }
    n = (long)(x * (float)INV_PI_2 + g);
    xn = (float)(n);

    f = x_int - xn * PI_2_C1;
    f = f + x_fract;
    f = f - xn * PI_2_C2;
    f = f - xn * PI_2_C3;

    if (f < (float)0.0) {
        g = -f;
    }
    else {
        g = f;
    }
    if (g < (float)EPS_FLOAT) {
        if (n & 0x0001) {
            result = -1.0f / f;
        }
        else {
            result = f;
        }
        return result;
    }

    g = f * f;
    xnum = g * TANP_COEF2;
    xnum = xnum + TANP_COEF1;
    xnum = xnum * g;
    xnum = xnum * f;
    xnum = xnum + f;

    xden = g * TANQ_COEF2;
    xden = xden + TANQ_COEF1;
    xden = xden * g;
    xden = xden + TANQ_COEF0;

    if (n & 0x0001) {
        result = xnum;
        xnum = -xden;
        xden = result;
    }
    result = xnum / xden;
    return result;
}
//快速反正弦 当前测试环境比asin快16倍左右
float FastAsin(float x)
{
    float y, g;
    static float num, den, result;
    long i;
    float sign = 1.0;

    y = x;
    if (y < (float)0.0) {
        y = -y;
        sign = -sign;
    }

    if (y > (float)0.5) {
        i = 1;
        if (y > (float)1.0) {
            result = 0.0;
            return result;
        }
        g = (1.0f - y) * 0.5f;
        y = -2.0f * FastSqrt(g);
    }
    else {
        i = 0;
        if (y < (float)EPS_FLOAT) {
            result = y;
            if (sign < (float)0.0) {
                result = -result;
            }
            return result;
        }
        g = y * y;
    }
    num = ((ASINP_COEF3 * g + ASINP_COEF2) * g + ASINP_COEF1) * g;
    den = ((g + ASINQ_COEF2) * g + ASINQ_COEF1) * g + ASINQ_COEF0;
    result = num / den;
    result = result * y + y;
    if (i == 1) {
        result = result + (float)PI_2;
    }
    if (sign < (float)0.0) {
        result = -result;
    }
    return result;
}
//快速反正切 当前测试环境比atan2快9倍左右
float FastAtan2(float y, float x)
{
    float f, g;
    float num, den;
    static float result;
    int n;

    static const float a[4] = {0, (float)PI_6, (float)PI_2, (float)PI_3};

    if (x == (float)0.0) {
        if (y == (float)0.0) {
            result = 0.0;
            return result;
        }

        result = (float)PI_2;
        if (y > (float)0.0) {
            return result;
        }
        if (y < (float)0.0) {
            result = -result;
            return result;
        }
    }
    n = 0;
    num = y;
    den = x;

    if (num < (float)0.0) {
        num = -num;
    }
    if (den < (float)0.0) {
        den = -den;
    }
    if (num > den) {
        f = den;
        den = num;
        num = f;
        n = 2;
    }
    f = num / den;

    if (f > (float)TWO_MINUS_ROOT3) {
        num = f * (float)SQRT3_MINUS_1 - 1.0f + f;
        den = (float)SQRT3 + f;
        f = num / den;
        n = n + 1;
    }

    g = f;
    if (g < (float)0.0) {
        g = -g;
    }

    if (g < (float)EPS_FLOAT) {
        result = f;
    }
    else {
        g = f * f;
        num = (ATANP_COEF1 * g + ATANP_COEF0) * g;
        den = (g + ATANQ_COEF1) * g + ATANQ_COEF0;
        result = num / den;
        result = result * f + f;
    }
    if (n > 1) {
        result = -result;
    }
    result = result + a[n];

    if (x < (float)0.0) {
        result = PI - result;
    }
    if (y < (float)0.0) {
        result = -result;
    }
    return result;
}
//FastAbs与abs都占用非常少的时间
//inline float FastAbs(float x)
//{
//    union {
//        unsigned int i;
//        float f;
//          } y;
//    y.f = x;
//    y.i = y.i & 0x7FFFFFFF;
//    return (float)y.f;
//}

#endif

#if USE_MY_MATH_LIB
//快速求平方根倒数
float invSqrt(float x)
{
    float xhalf = 0.5 * x;
    int i = *(int*)&x; // get bits for floating value
    i = 0x5f3759df - (i >> 1); // gives initial guess
    x = *(float*)&i; // convert bits back to float
    x = x * (1.5 - xhalf * x * x); // Newton step
    return x;
}
//快速求平方根
float mySqrt(float x)
{
    float a = x;
    unsigned int i = *(unsigned int *)&x;
    i = (i + 0x3f76cf62) >> 1;
    x = *(float *)&i;
    x = (x + a / x) * 0.5;
    return x;
}
//float fastSqrt(float x)
//{
//  float a = x;
//  unsigned int i = *(unsigned int *)&x;
//  i = (i + 0x3f800000) >> 1;
//  x = *(float *)&i;
//  x *= g_sqrt_adj_table[(i & 0x7fffff) >> SHR_CNT];
//  return x;
//}
int Taylor_log(int x)
{
    int result = 0;
    if (x == 1) result = 0;
    else result = (x - 1) - (x - 1) * (x - 1) / 2 + (x - 1) * (x - 1) * (x - 1) / 3;
    return result;
}
#define  SIN_PARA_A 1.27323954f
#define  SIN_PARA_B 0.40528473f

inline
float mySin(float x)// 输入取值-pi~pi
{
    if (x< -PI){
        x -= ( (int)((x+PI)*10000) /62832)*2*PI;
    }
    else if (x>  PI){
        x -= ( (int)((x-PI)*10000) /62832+1)*2*PI;
    }
    //compute sine
    if (x< 0)
        return ((SIN_PARA_A + SIN_PARA_B * x)* x);
    else
        return ((SIN_PARA_A - SIN_PARA_B * x)* x);
}

inline
float myCos(float x)
{
    //compute cosine: sin(x + PI/2) = cos(x)
    float HALF_PI = 1.5708;
    x+= HALF_PI;
    if (x< -PI){
        x -= ( (int)((x+PI)*10000) /62832)*2*PI;
    }
    else if (x>  PI){
        x -= ( (int)((x-PI)*10000) /62832+1)*2*PI;
    }

    if (x< 0)
        return ((SIN_PARA_A + SIN_PARA_B * x)* x);
    else
        return ((SIN_PARA_A - SIN_PARA_B * x)* x);
}
const float sin_value[91] = {               //正弦值表格
    0.0000,0.0174,0.0349,0.0523,0.0697,0.0871,0.1045,0.1218,0.1391,0.1564,
    0.1736,0.1907,0.2078,0.2248,0.2418,0.2587,0.2755,0.2922,0.3089,0.3254,
    0.3419,0.3582,0.3744,0.3905,0.4065,0.4224,0.4382,0.4538,0.4693,0.4846,
    0.4998,0.5148,0.5297,0.5444,0.5589,0.5733,0.5875,0.6016,0.6154,0.6291,
    0.6425,0.6558,0.6689,0.6817,0.6944,0.7068,0.7191,0.7311,0.7429,0.7544,
    0.7658,0.7769,0.7877,0.7984,0.8087,0.8189,0.8288,0.8384,0.8478,0.8569,
    0.8658,0.8744,0.8827,0.8908,0.8985,0.9061,0.9133,0.9203,0.9270,0.9334,
    0.9395,0.9453,0.9509,0.9561,0.9611,0.9658,0.9701,0.9742,0.9780,0.9815,
    0.9847,0.9876,0.9902,0.9925,0.9944,0.9961,0.9975,0.9986,0.9994,0.9998,
    1.0000
};
const float cos_value[91] = {               //余弦值表格
    1.0000,0.9998,0.9994,0.9986,0.9976,0.9962,0.9945,0.9926,0.9903,0.9877,
    0.9848,0.9816,0.9782,0.9744,0.9703,0.9660,0.9613,0.9563,0.9511,0.9456,
    0.9398,0.9336,0.9273,0.9206,0.9136,0.9064,0.8989,0.8911,0.8831,0.8747,
    0.8662,0.8573,0.8482,0.8388,0.8292,0.8193,0.8092,0.7988,0.7882,0.7774,
    0.7663,0.7549,0.7434,0.7316,0.7196,0.7074,0.6950,0.6823,0.6694,0.6564,
    0.6431,0.6297,0.6160,0.6022,0.5882,0.5740,0.5596,0.5451,0.5304,0.5155,
    0.5005,0.4853,0.4700,0.4545,0.4389,0.4231,0.4073,0.3913,0.3752,0.3589,
    0.3426,0.3262,0.3096,0.2930,0.2763,0.2595,0.2426,0.2256,0.2086,0.1915,
    0.1743,0.1571,0.1399,0.1226,0.1053,0.0879,0.0705,0.0531,0.0357,0.0182,
    0.0000
};
const float tan_value[91] = {               //正切值表格
    0.0000,0.0174,0.0349,0.0524,0.0699,0.0874,0.1051,0.1227,0.1405,0.1583,
    0.1762,0.1943,0.2124,0.2307,0.2492,0.2678,0.2866,0.3056,0.3247,0.3441,
    0.3638,0.3837,0.4038,0.4242,0.4450,0.4660,0.4874,0.5092,0.5314,0.5540,
    0.5770,0.6005,0.6245,0.6490,0.6741,0.6997,0.7261,0.7530,0.7807,0.8092,
    0.8385,0.8687,0.8997,0.9318,0.9649,0.9992,1.0347,1.0715,1.1097,1.1494,
    1.1907,1.2338,1.2787,1.3258,1.3750,1.4267,1.4810,1.5382,1.5985,1.6623,
    1.7299,1.8018,1.8782,1.9599,2.0474,2.1413,2.2425,2.3520,2.4708,2.6003,
    2.7422,2.8983,3.0710,3.2633,3.4788,3.7222,3.9993,4.3181,4.6887,5.1254,
    5.6479,6.2846,7.0781,8.0952,9.4468,11.3319,14.1460,18.8042,28.0109,
    54.8162,1255.7656,
};
float my_sin(float ang)//输入为角度0-90度
{
    float angle = 0.0;
    float delta = 0.0;
    float sin = 0.0;
    float k = 0.0;

    angle = (ang > 0 ? ang : (-ang));
    delta = sin_value[(int)(ang + 1)] - sin_value[(int)ang];
    k = ang - (int)ang;
    sin = sin_value[(int)ang] + delta * k;

    if(ang >= 0) return sin;
    else return -sin;
}
#endif

#if SOUTHLACKFLASH_LEASTSQAUREMETHOD

//抗扰LSQ,最多30个元素
#define LSQ_ABS(x) ((x)>0?(x):(-(x)))

void ADRLSQ_1_INT(int x[],int y[],int num,float *k,float *b,float *rc)
{
    int sumx=0,sumy=0,sumx2=0,sumxy=0;
    int i;
    float r[30];
    for(i=0;i<num;i++)
    {
        sumx+=x[i];
        sumy+=y[i];
        sumx2+=x[i]*x[i];
        sumxy+=x[i]*y[i];
    }
    *k = (float)(num*sumxy - sumx*sumy)/(num*sumx2 - sumx*sumx);
    *b = (float)(sumx2*sumy - sumx*sumxy)/(num*sumx2-sumx*sumx);
    for(i=0;i<num;i++)
    {
        r[i]=(float)y[i]-((*k)*x[i]+(*b));
    }

    int temp=num/4;
    int j;
    int x2[30];
    int y2[30];
    float maxr=r[0];
    int seq=0;
    for(i=0;i<num;i++)
    {
        x2[i]=x[i];
        y2[i]=y[i];
    }
    while(temp--)
    {//迭代，减少25%残差较大的值
        maxr=LSQ_ABS(r[0]);
        seq=0;
        *rc=0;
        for(j=1;j<num;j++)
        {
            if(LSQ_ABS(r[j])>maxr)
            {
                maxr=r[j];
                seq=j;
            }
        }
        for(j=0;j<num;j++)
        {
             if(j>seq)
            {
                x2[j-1]=x2[j];
                y2[j-1]=y2[j];
            }
        }
        sumx=0,sumy=0,sumx2=0,sumxy=0;
        num--;
        for(i=0;i<num;i++)
        {
            sumx+=x2[i];
            sumy+=y2[i];
            sumx2+=x2[i]*x2[i];
            sumxy+=x2[i]*y2[i];
        }
        *k = (float)(num*sumxy - sumx*sumy)/(num*sumx2 - sumx*sumx);
        *b = (float)(sumx2*sumy - sumx*sumxy)/(num*sumx2-sumx*sumx);
        for(i=0;i<num;i++)
        {
            r[i]=(float)y2[i]-((*k)*x2[i]+(*b));
        }
    }

    //计算残差的绝对值之和
    *rc=0;
    for(i=0;i<num;i++)
    {
        *rc+=LSQ_ABS(r[i]);
    }
    //返回平均残差
    *rc/=num;
}


void LSQ_1_INT(int x[],int y[],int num,float *k,float *b,float *rc)
{
    int sumx=0,sumy=0,sumx2=0,sumxy=0;
    int i;
    float r[30];
    for(i=0;i<num;i++)
    {
        sumx+=x[i];
        sumy+=y[i];
        sumx2+=x[i]*x[i];
        sumxy+=x[i]*y[i];
    }
    *k = (float)(num*sumxy - sumx*sumy)/(num*sumx2 - sumx*sumx);
    *b = (float)(sumx2*sumy - sumx*sumxy)/(num*sumx2-sumx*sumx);
    for(i=0;i<num;i++)
    {
        r[i]=(float)y[i]-((*k)*x[i]+(*b));
    }

    //计算残差的绝对值之和
    *rc=0;
    for(i=0;i<num;i++)
    {
        *rc+=LSQ_ABS(r[i]);
    }
}

#endif

#if GYRO_MATH_LIB

/*******************************************************************************
* 函 数 名         : Sqrt
* 函数功能           : 快速算根值
* 输    入         : number 根号里边的数
* 输    出         : 最大的绝对值
*******************************************************************************/
float gyro_sqrt(float number)
{
    long i;
    float x, y;
    const float f = 1.5F;
    x = number * 0.5F;
    y = number;
    i = * ( long * ) &y;
    i = 0x5f3759df - ( i >> 1 );

    y = * ( float * ) &i;
    y = y * ( f - ( x * y * y ) );
    y = y * ( f - ( x * y * y ) );
    return number * y;
}
/*******************************************************************************
* 函 数 名         : Angle_Translate
* 函数功能           : 将角度转变为-180~180之间
* 输    入         :
* 输    出         :
*******************************************************************************/
float gyro_translateAngle(float angle)
{
    while (angle > gyro_ANGLE_MAX)                   //判断目标角度是否在允许角度范围
        angle -= 360.0f;
    while (angle < gyro_ANGLE_MIN)
        angle += 360.0f;
    return angle;
}
/*******************************************************************************
* 函 数 名         : Sin
* 函数功能           :
* 输    入         :
* 输    出         :
*******************************************************************************/
float gyro_sin(float angle)
{
    float sine, rad;
    angle = gyro_translateAngle(angle);
    rad = angle * gyro_PI / 180.0f;

    sine = (rad < 0) ? rad * (1.27323954f + 0.405284735f * rad) : rad * (1.27323954f - 0.405284735f * rad);
    sine = (sine < 0) ? sine * (-0.225f * (sine + 1) + 1) : sine * (0.225f * (sine - 1) + 1);
    return sine;
}
/*******************************************************************************
* 函 数 名         : Cos
* 函数功能           :
* 输    入         :
* 输    出         :
*******************************************************************************/
float gyro_cos(float angle)
{
    return gyro_sin(angle + 90.0f);
}
/*******************************************************************************
* 函 数 名         : Tan
* 函数功能           :
* 输    入         :
* 输    出         :
*******************************************************************************/
float gyro_tan(float angle)
{
    return gyro_sin(angle) / gyro_cos(angle);
}
/*******************************************************************************
* 函 数 名         : ATan1
* 函数功能           : 反正切 （+- 0.09°）
* 输    入         :
* 输    出         :
*******************************************************************************/
float gyro_arctan1(float tan)
{
    float angle = (gyro_ABS(tan) > 1.0f) ?                                                                                                                                                               \
                                90.0f - gyro_ABS(1.0f / tan) * (45.0f - (gyro_ABS(1.0f / tan) - 1.0f) * (14.0f + 3.83f * gyro_ABS(1.0f / tan)))    : \
                                gyro_ABS(tan) * (45.0f - (gyro_ABS(tan) - 1.0f) * (14.0f + 3.83f * gyro_ABS(tan)));
    return (tan > 0) ? angle : -angle;
}
/*******************************************************************************
* 函 数 名         : ATan2
* 函数功能           : 反正切 （+- 0.09°）
* 输    入         :
* 输    出         :
*******************************************************************************/
float gyro_arctan2(float x, float y)
{
    float tan, angle;

//    if (x == 0 && y == 0)       //不存在
//        return 0;
//
//    if (x == 0)                         //y轴上
//    {
//        if (y > 0)
//            return 90;
//        else
//            return -90;
//    }
//
//    if (y == 0)                         //x轴上
//    {
//        if (x > 0)
//            return 0;
//        else
//            return -180.0f;
//    }
       if (gyro_ABS(x) < 1e-5f && gyro_ABS(y) < 1e-5f)
            return 0.0f;


        if (gyro_ABS(x) < 1e-5f)
        {
            if (y > 0)
                return 90.0f;
            else
                return -90.0f;
        }


        if (gyro_ABS(y) < 1e-5f)
        {
            if (x > 0)
                return 0.0f;
            else
                return -180.0f;
        }

    tan = y / x;
    angle = gyro_arctan1(tan);
    if (x < 0 && angle > 0)
        angle -= 180.0f;
    else if (x < 0 && angle < 0)
        angle += 180.0f;
    return angle;
}
/*******************************************************************************
* 函 数 名         : arcsin1
* 函数功能           : 反正切 （+- 0.09°）
* 输    入         :
* 输    出         :
*******************************************************************************/
float gyro_arcsin(float i)
{
    return gyro_arctan1(i / gyro_sqrt(1 - i * i));
}
/*******************************************************************************
* 函 数 名         : Exp
* 函数功能           : e指数
* 输    入         :
* 输    出         :
*******************************************************************************/
float gyro_exp(float x)  //计算e^x,实现系统的exp()功能?
{
    if (x == 0) return 1;
    if (x<0) return 1 / gyro_exp(-x);

    double y = x, ex_p1 = 0, ex_p2 = 0, ex_p3 = 0, ex_px = 0, ex_tmp = 1, dex_px = 1, tmp;
    int l;
    for (l = 1, tmp = 1; ((ex_px - ex_tmp)>1e-10 || (ex_px - ex_tmp)<-1e-10) && dex_px>1e-10; l++)
    {
        ex_tmp = ex_px;
        tmp *= y;
        tmp = tmp / l;
        ex_p1 += tmp;
        ex_p2 = ex_p1 + tmp*y / (l + 1);
        ex_p3 = ex_p2 + tmp*y*y / (l + 1) / (l + 2);
        dex_px = ex_p3 - ex_p2;
        ex_px = ex_p3 - dex_px*dex_px / (ex_p3 - 2 * ex_p2 + ex_p1);
    }
    return ex_px + 1;
}

#endif








