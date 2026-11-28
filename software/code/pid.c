#include "pid.h"
#include "motor.h"
extern PIDtype_s Left_Motorspeed;
extern int Left_Target_Speed;
extern int Right_Target_Speed;
extern int Measure_Speedz;
extern int Measure_Speedr;
extern float directAim;
int LastErr1,LastErr2,LastErr3;

int Motor_Pwm=0;
int Left_Pwm;
int Right_Pwm;

PIDtype_s Left_Motorspeed;
PIDtype_s Right_Motorspeed;
PIDtype_s Motorspeed;
PIDtype_s turn;




PID_Speed Left_Motor_Speed;
PID_Speed Right_Motor_Speed;
extern float L_Motor_Current;





float increase_pid_Speed_Left(int set)
{
    Left_Motor_Loadin();
    /*计算目标值与实际值的误差*/
    Left_Motor_Speed.NowError = (float)(set - Measure_Speedz );

    Left_Motor_Speed.BoostPwm=(Left_Motor_Speed.Proportion*(Left_Motor_Speed.NowError-Left_Motor_Speed.LastError)
            +Left_Motor_Speed.Integral*Left_Motor_Speed.NowError
            +Left_Motor_Speed.Derivative*(Left_Motor_Speed.NowError-2*Left_Motor_Speed.LastError+Left_Motor_Speed.PrevError)+0.5);

    Left_Motor_Speed.PrevError = Left_Motor_Speed.LastError;//记录上上一次的偏差e[n-2]
    Left_Motor_Speed.LastError = Left_Motor_Speed.NowError;//记录上一次的偏差e[n-1]
    Left_Motor_Speed.Pwm += Left_Motor_Speed.BoostPwm;//累计增量

    if(Left_Motor_Speed.Pwm > 8000)//加速小一些防止加速翘头
    {
        Left_Motor_Speed.Pwm = 8000 ;
    }
    if(Left_Motor_Speed.Pwm < -12000)
    {
        Left_Motor_Speed.Pwm = -12000;
    }

    /*返回当前实际值*/
    return Left_Motor_Speed.Pwm ;
}

float increase_pid_Speed_Right(int set)
{
    Right_Motor_Loadin();
    /*计算目标值与实际值的误差*/
    Right_Motor_Speed.NowError = (float)(set - Measure_Speedr );

    Right_Motor_Speed.BoostPwm=(Right_Motor_Speed.Proportion*(Right_Motor_Speed.NowError-Right_Motor_Speed.LastError)
            +Right_Motor_Speed.Integral*Right_Motor_Speed.NowError
            +Right_Motor_Speed.Derivative*(Right_Motor_Speed.NowError-2*Right_Motor_Speed.LastError+Right_Motor_Speed.PrevError)+0.5);

    Right_Motor_Speed.PrevError = Right_Motor_Speed.LastError;//记录上上一次的偏差e[n-2]
    Right_Motor_Speed.LastError = Right_Motor_Speed.NowError;//记录上一次的偏差e[n-1]
    Right_Motor_Speed.Pwm += Right_Motor_Speed.BoostPwm;//累计增量

    if(Right_Motor_Speed.Pwm > 8000)//加速小一些防止加速翘头
    {
        Right_Motor_Speed.Pwm = 8000;
    }
    if(Right_Motor_Speed.Pwm < -12000)
    {
        Right_Motor_Speed.Pwm = -12000;
    }

    /*返回当前实际值*/
    return Right_Motor_Speed.Pwm;
}

extern int32 Get_gyro_z;
extern int InGarage_speed;
extern int mode;
extern int ready_for_Garge_speed;
extern int32 error_Turning;
extern float speedP_pos;  // 位置式速度环共用 P
extern float speedI_pos;  // 位置式速度环共用 I
extern float speedD_pos;  // 位置式速度环共用 D

#define SPEED_I_OUT_LIMIT   5000.0f  // 积分项最大PWM贡献
#define TURN_I_FREEZE_ERROR 35       // 转向误差超过此值时冻结积分

static PIDtype_s Left_Motorspeed_Pos;
static PIDtype_s Right_Motorspeed_Pos;

float Left_Pos_Pout=0;   // 位置式左轮 P 项输出（调试用）
float Left_Pos_Iout=0;   // 位置式左轮 I 项输出（调试用）
float Right_Pos_Pout=0;  // 位置式右轮 P 项输出（调试用）
float Right_Pos_Iout=0;  // 位置式右轮 I 项输出（调试用）
/*
 * @brief   : PID_Position 位置式控制器输出
 * @param   : pid         : PID参数
 *            actual      : 当前
 *            set         : 目标
 * @return  : int32
 * @example : None
 * @author  : XinnZ
 */
int32  PID_Position(PIDtype_s *pid, int32 actual, int32 set)
{
    int32 iError;   //>当前误差
    int32 Position; //>最后得出的实际输出

    int32 nonlinear_p_out; // 局部变量：临时存储非线性 P 的输出
    float current_I;       // 局部变量：临时存储当前帧的 I 参数 (根据你的结构体，也可能是 int32)

    /*计算当前误差*/
    iError = set - actual;

    /* 累积误差 - 此车模位置式仅使用PD */
    //pid->sumError +=  iError;

    /* 误差限幅 */
    //pid->integrator = PID_Limiter_float(pid->integrator, (float)(0 - pid->integral_limit), (float)(pid->integral_limit));


    // ================= 核心策略修改区域 =================
    // 判断是否触发了直角的强行拉偏（绝对值达到43）
    if (abs(iError) >= 42)
    {
        // 遇到直角：启用非线性P，同时将陀螺仪反馈权重缩小至一半
        nonlinear_p_out = pid->Proportion2 * iError * abs(iError);
        current_I = pid->Integral * 0.7f;
//        current_I=pid->Integral * 0;
    }
    else
    {
        // 正常行驶：关闭非线性P输出设为0，使用原始设定的陀螺仪权重
        nonlinear_p_out = 0;
        current_I = pid->Integral;
    }
    // ====================================================


    /* 增量的计算 */
    Position = (int32)(
              pid->Proportion  * iError
            + nonlinear_p_out                       // 动态切入的非线性P
            + pid->Derivative  * (iError - pid->LastError)
        ) + (int32)(current_I * Get_gyro_z);        // 动态调整的陀螺仪反馈

    //Position = (int32)(pid->Proportion * iError + pid->Integral * pid->sumError + pid->Derivative * (iError - pid->LastError));

    /* 更新上次误差 */
    pid->LastError = iError;

    return Position;
}
int32 PID_Limiter(int32 amt, int32 low, int32 high)
{
    return ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)));
}

int Left_Motor_PID_Pos(int Target_Speed)
{
    // 位置式左右轮共用一套参数
    Left_Motorspeed_Pos.Proportion = speedP_pos;
    Left_Motorspeed_Pos.Integral   = speedI_pos;
    Left_Motorspeed_Pos.Derivative = speedD_pos;

    Left_Motorspeed_Pos.LastError = Left_Motorspeed_Pos.NowError;
    Left_Motorspeed_Pos.NowError  = Target_Speed - Measure_Speedz;

    float error  = (float)Left_Motorspeed_Pos.NowError;
    float p_out  = Left_Motorspeed_Pos.Proportion * error;
    float d_out  = Left_Motorspeed_Pos.Derivative * (error - (float)Left_Motorspeed_Pos.LastError);

    if (Left_Motorspeed_Pos.Integral != 0.0f)
    {
        float old_i_out      = Left_Motorspeed_Pos.Integral * (float)Left_Motorspeed_Pos.sumError;
        float output_before  = p_out + old_i_out + d_out;

        int pushing_sat      = (output_before >=  5000.0f && error > 0.0f) ||
                               (output_before <= -5000.0f && error < 0.0f);
        int big_turn         = error_Turning > TURN_I_FREEZE_ERROR || error_Turning < -TURN_I_FREEZE_ERROR;
        int releasing        = (old_i_out * error) < 0.0f;

        if (!pushing_sat && (!big_turn || releasing))
            Left_Motorspeed_Pos.sumError += (long int)error;

        float i_abs    = Left_Motorspeed_Pos.Integral > 0.0f ? Left_Motorspeed_Pos.Integral : -Left_Motorspeed_Pos.Integral;
        float sum_lim  = SPEED_I_OUT_LIMIT / i_abs;
        if      ((float)Left_Motorspeed_Pos.sumError >  sum_lim) Left_Motorspeed_Pos.sumError = (long int) sum_lim;
        else if ((float)Left_Motorspeed_Pos.sumError < -sum_lim) Left_Motorspeed_Pos.sumError = (long int)(-sum_lim);
    }
    else
    {
        Left_Motorspeed_Pos.sumError = 0;
    }

    float i_out  = Left_Motorspeed_Pos.Integral * (float)Left_Motorspeed_Pos.sumError;
    float output = p_out + i_out + d_out;
    if      (output >  6000.0f) output =  6000.0f;
    else if (output < -6000.0f) output = -6000.0f;

    Left_Pos_Pout = p_out;
    Left_Pos_Iout = i_out;

    Left_Motorspeed_Pos.Pwm = (int)output;
    return Left_Motorspeed_Pos.Pwm;
}

int Right_Motor_PID_Pos(int Target_Speed)
{
    // 位置式左右轮共用一套参数
    Right_Motorspeed_Pos.Proportion = speedP_pos;
    Right_Motorspeed_Pos.Integral   = speedI_pos;
    Right_Motorspeed_Pos.Derivative = speedD_pos;

    Right_Motorspeed_Pos.LastError = Right_Motorspeed_Pos.NowError;
    Right_Motorspeed_Pos.NowError  = Target_Speed - Measure_Speedr;

    float error  = (float)Right_Motorspeed_Pos.NowError;
    float p_out  = Right_Motorspeed_Pos.Proportion * error;
    float d_out  = Right_Motorspeed_Pos.Derivative * (error - (float)Right_Motorspeed_Pos.LastError);

    if (Right_Motorspeed_Pos.Integral != 0.0f)
    {
        float old_i_out      = Right_Motorspeed_Pos.Integral * (float)Right_Motorspeed_Pos.sumError;
        float output_before  = p_out + old_i_out + d_out;

        int pushing_sat      = (output_before >=  9800.0f && error > 0.0f) ||
                               (output_before <= -9800.0f && error < 0.0f);
        int big_turn         = error_Turning > TURN_I_FREEZE_ERROR || error_Turning < -TURN_I_FREEZE_ERROR;
        int releasing        = (old_i_out * error) < 0.0f;

        if (!pushing_sat && (!big_turn || releasing))
            Right_Motorspeed_Pos.sumError += (long int)error;

        float i_abs    = Right_Motorspeed_Pos.Integral > 0.0f ? Right_Motorspeed_Pos.Integral : -Right_Motorspeed_Pos.Integral;
        float sum_lim  = SPEED_I_OUT_LIMIT / i_abs;
        if      ((float)Right_Motorspeed_Pos.sumError >  sum_lim) Right_Motorspeed_Pos.sumError = (long int) sum_lim;
        else if ((float)Right_Motorspeed_Pos.sumError < -sum_lim) Right_Motorspeed_Pos.sumError = (long int)(-sum_lim);
    }
    else
    {
        Right_Motorspeed_Pos.sumError = 0;
    }

    float i_out  = Right_Motorspeed_Pos.Integral * (float)Right_Motorspeed_Pos.sumError;
    float output = p_out + i_out + d_out;
    if      (output >  6000.0f) output =  6000.0f;
    else if (output < -6000.0f) output = -6000.0f;

    Right_Pos_Pout = p_out;
    Right_Pos_Iout = i_out;

    Right_Motorspeed_Pos.Pwm = (int)output;
    return Right_Motorspeed_Pos.Pwm;
}

int Speed_Control  = 0;
int Motor_PID(int Target_Speed)
{
    Motor_Loadin();
    Motorspeed.NowError = Target_Speed - (( Measure_Speedz+Measure_Speedr )/2);//计算此次偏差e[n]

    /*if(Motorspeed.NowError>Speed_Control)//误差限幅，防止启动抬头
    {
        Motorspeed.NowError = Speed_Control;
    }
    if(Motorspeed.NowError<-Speed_Control)//误差限幅，防止启动抬头
    {
        Motorspeed.NowError = -Speed_Control;
    }*/
   // Left_Motorspeed.BoostPwm = (int)(Left_Motorspeed.Proportion * Left_Motorspeed.NowError - Left_Motorspeed.Integral * Left_Motorspeed.LastError + Left_Motorspeed.Derivative * Left_Motorspeed.PrevError + 0.5);//整定参数增量计算

    Motorspeed.BoostPwm=(int)(Motorspeed.Proportion*(Motorspeed.NowError-Motorspeed.LastError)
            +Motorspeed.Integral*Motorspeed.NowError
            +Motorspeed.Derivative*(Motorspeed.NowError-2*Motorspeed.LastError+Motorspeed.PrevError)+0.5);

    Motorspeed.PrevError = Motorspeed.LastError;//记录上上一次的偏差e[n-2]
    Motorspeed.LastError = Motorspeed.NowError;//记录上一次的偏差e[n-1]
    Motorspeed.Pwm += Motorspeed.BoostPwm;//累计增量

    //Motorspeed.last_Pwm = Motor_Pwm;
    Motor_Pwm = Motorspeed.Pwm;
//    if (abs(Motorspeed.Pwm) < 10) {
//        Motor_Pwm = 0; // 在理论输出很小时，彻底关闭电机，保持静止
//    } else {
//        // 只有真正需要动时，才施加补偿
//        Motor_Pwm = (Motorspeed.Pwm > 0) ? (Motorspeed.Pwm + 400) : (Motorspeed.Pwm - 400);
//    }
    int Max_Output = 2500;
    if(Motor_Pwm >  Max_Output) Motor_Pwm =  Max_Output;
    if(Motor_Pwm < -Max_Output) Motor_Pwm = -Max_Output;
//    if(Motorspeed.Pwm  >= Speed_Control*10)//加速限幅防止加速翘头
//    {
//        Motorspeed.Pwm = Speed_Control*10;
//        Motor_Pwm = Motorspeed.Pwm;
//    }
//    if(Motorspeed.Pwm  <= -7000)//限幅
//    {
//        Motorspeed.Pwm = -7000;
//        Motor_Pwm = Motorspeed.Pwm;
//    }
    //if(Motorspeed.Pwm  <=-Speed_Control*10)//加速限幅防止加速翘头
    //{
    //    Motorspeed.Pwm = -Speed_Control*10;
    //    Motor_Pwm = Motorspeed.Pwm;
    //}
      return Motor_Pwm;
}

#define SPEED_FF_K  11    // 速度前馈斜率（占空比/速度，由开环曲线标定）
#define SPEED_FF_B  300   // 速度前馈截距（克服静摩擦的底量）

int Left_Motor_PID(int Target_Speed)
{
    static int last_target = 0;   // 上次目标速度

    Motor_Loadin();

    // 目标速度突变超过 50 时，清除 PID 累积补偿量（由新前馈接管工作点）
    if (abs(Target_Speed - last_target) > 50)
    {
        Left_Motorspeed.Pwm = 0;
    }
    last_target = Target_Speed;

    Left_Motorspeed.NowError = Target_Speed - Measure_Speedz;//计算此次偏差e[n]

   // Left_Motorspeed.BoostPwm = (int)(Left_Motorspeed.Proportion * Left_Motorspeed.NowError - Left_Motorspeed.Integral * Left_Motorspeed.LastError + Left_Motorspeed.Derivative * Left_Motorspeed.PrevError + 0.5);//整定参数增量计算

    Left_Motorspeed.BoostPwm=(int)(Motorspeed.Proportion*(Left_Motorspeed.NowError-Left_Motorspeed.LastError)
            +Motorspeed.Integral*Left_Motorspeed.NowError
            +Motorspeed.Derivative*(Left_Motorspeed.NowError-2*Left_Motorspeed.LastError+Left_Motorspeed.PrevError)+0.5);

    Left_Motorspeed.PrevError = Left_Motorspeed.LastError;//记录上上一次的偏差e[n-2]
    Left_Motorspeed.LastError = Left_Motorspeed.NowError;//记录上一次的偏差e[n-1]
    Left_Motorspeed.Pwm += Left_Motorspeed.BoostPwm;//累计增量

    // 前馈打底 + PID 补偿残差（目标为 0 时前馈关闭，防止静止蠕动）
    int ff = (Target_Speed > 0) ? (SPEED_FF_K * Target_Speed + SPEED_FF_B) : 0;
    Left_Pwm = ff + Left_Motorspeed.Pwm;

    return Left_Pwm;
}


int Right_Motor_PID(int Target_Speed)
{
    static int last_target = 0;   // 上次目标速度

    Motor_Loadin();

    // 目标速度突变超过 50 时，清除 PID 累积补偿量（由新前馈接管工作点）
    if (abs(Target_Speed - last_target) > 50)
    {
        Right_Motorspeed.Pwm = 0;
    }
    last_target = Target_Speed;

    Right_Motorspeed.NowError = Target_Speed - Measure_Speedr;//计算此次偏差e[n]

    //Right_Motorspeed.BoostPwm = (int)(Right_Motorspeed.Proportion * Right_Motorspeed.NowError - Right_Motorspeed.Integral * Right_Motorspeed.LastError + Right_Motorspeed.Derivative * Right_Motorspeed.PrevError + 0.5);//整定参数增量计算

    Right_Motorspeed.BoostPwm=(int)(Motorspeed.Proportion*(Right_Motorspeed.NowError-Right_Motorspeed.LastError)
            +Motorspeed.Integral*Right_Motorspeed.NowError
            +Motorspeed.Derivative*(Right_Motorspeed.NowError-2*Right_Motorspeed.LastError+Right_Motorspeed.PrevError)+0.5);

    Right_Motorspeed.PrevError = Right_Motorspeed.LastError;//记录上上一次的偏差e[n-2]
    Right_Motorspeed.LastError = Right_Motorspeed.NowError;//记录上一次的偏差e[n-1]
    Right_Motorspeed.Pwm += Right_Motorspeed.BoostPwm;//累计增量

    // 前馈打底 + PID 补偿残差（目标为 0 时前馈关闭，防止静止蠕动）
    int ff = (Target_Speed > 0) ? (SPEED_FF_K * Target_Speed + SPEED_FF_B) : 0;
    Right_Pwm = ff + Right_Motorspeed.Pwm;

    return Right_Pwm;
}
