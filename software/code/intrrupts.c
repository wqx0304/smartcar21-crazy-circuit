#include <intrrupts.h>
#include <thread.h>
#include "kernel.h"
#include "processing.h"
//#include "fuzzy_pid.h"
#include "filter.h"
#include "encolder.h"
#include "turn.h"
#include "motor.h"
#include "Key.h"
#include "beep.h"
#include "Brushless.h"
#include "voltage.h"
//#include "usart.h"
#include "pid.h"
#include "grayimagecontour.h"
#include "zf_common_headfile.h"
#include "Gyro_ctrl.h"
#include "Wireless.h"
#include "ladrc.h"
//#include "Current.h"
//#include "ec11.h"

int use_pos_pid = 0;  // 0=增量式  1=位置式

#define ABS(x) ((x)>0?(x):(-(x)))
#define LIMIT(val, min, max)  ((val) < (min) ? (min) : (val) > (max) ? (max) : (val))

#define PWM_MAX_VALUE ( 2600 )//1200 大概175左右   1500 大概230左右

#define SWITCH2     (P33_11)
#define SWITCH1     (P33_12)

extern LADRC_NUM   LeftMotor_LADRC;    //系统需要整定的参数
extern LADRC_NUM   RightMotor_LADRC;    //系统需要整定的参数
extern LADRC_NUM   Motor_LADRC;

//float TOF_Dis = 0;
//float TOF_Dis_Last = 0;
int FPSbuff;
//int temp;
//
int Current_flag;
//
int C_FPS; //
//
int Target_Motor;
int Target_Left=0;
int Target_Right=0;
extern int Target_Speed;
extern int Turn_pwm ;
extern int DebugMotoring;
//float AKM_Target_Angle;
//float AKM_K;//阿克曼补偿系数
//
//int Brush_Speed;
//
//80
//
extern int Left_Target_Speed;
extern int Right_Target_Speed;
extern int Measure_Speedz;
extern int Measure_Speedr;
extern int Measure_speed;
extern float Voltage ;
//extern  int directAim;
//
//extern int steermid;
//
//extern int mode;
//extern int RampTime;
//
extern int stop_flag;
//
//extern float Angle_Z;
//extern  float get_gyro_z;
//
int Normalization_Left_Pwm;
int Normalization_Right_Pwm;
extern int DebugPWM;

//
//extern int DelayStop;
//extern int SlowStop;
//extern int StopDisable;
//
//extern float R_Motor_Current;
//extern float L_Motor_Current;
//
//extern int trackStage;
//
//extern PIDtype_s PID_Angle;
//extern PIDtype_s Steering;
//extern PIDtype_s PID_Angle_ZhangAI;
//extern int Gearshift;
//extern int Mid_Target_Speed;
//
//int start_state=0;
//
static void Task_Run_PID(void);
static void Task_Angle_PID(void);
static void Task_Key_Scan(void);
void Task_Get_Angle(void);
static void Task_MotorExamine(void);
static void Task_BrushlessExamine(void);
//void TOF_Callback();
static void Task_Turn_PID(void);
static void Task_MotorPID(void);
//static void Task_SteerPID(void);
static void Task_flagif(void);
//static void Task_Steer_Gyro_PID(void);
static void Task_Camera_FPS(void);//帧率计算线程
//static void Task_CarWay(void);
static void Task_Brushless(void);
//void Task_Get_Current(void);
static void Task_Parse_VOFA(void);
static void Task_VOFA(void);


volatile Thread_s CarRunPID ={.cycle_ms =  2,.task = Task_Run_PID};
volatile Thread_s CarAnglePID ={.cycle_ms =  6,.task = Task_Angle_PID};
volatile Thread_s CarKeyScan ={.cycle_ms = 19, .task = Task_Key_Scan};
volatile Thread_s Get_Angle_Examine ={.cycle_ms = 3, .task = Task_Get_Angle};
volatile Thread_s CarMotorExamine ={.cycle_ms =  9, .task = Task_MotorExamine};
volatile Thread_s CarBrushlessExamine ={.cycle_ms =  9, .task = Task_BrushlessExamine};
//volatile Thread_s CarBrushlessExamine ={.cycle_ms =  9, .task = Task_BrushlessExamine};
volatile Thread_s CarBrushless ={.cycle_ms =  9, .task = Task_Brushless};
//volatile Thread_s Get_TOF ={.cycle_ms = 19, .task = TOF_Callback};
volatile Thread_s CarMotorPID ={.cycle_ms =  1, .task = Task_MotorPID};
volatile Thread_s Car_Turn_PID ={.cycle_ms =  4, .task = Task_Turn_PID};
//volatile Thread_s CarSteerPID ={.cycle_ms =  3, .task = Task_SteerPID};
volatile Thread_s flagif={.cycle_ms=1,.task=Task_flagif};
//volatile Thread_s CarSteerGyroPID={.cycle_ms=3,.task=Task_Steer_Gyro_PID};
volatile Thread_s CarCameraFPS={.cycle_ms =1000,.task = Task_Camera_FPS    };
//volatile Thread_s CarWay={.cycle_ms =100,.task = Task_CarWay};
//volatile Thread_s Get_Current ={.cycle_ms = 99, .task = Task_Get_Current};
volatile Thread_s VOFASEND ={.cycle_ms = 9, .task = Task_VOFA};
//volatile Frame PID_VOFA ={.tail[0]=0x00,.tail[1]=0x00,.tail[2]=0x80,.tail[3]=0x7f};
volatile Thread_s VofaParseThread = {.cycle_ms = 20, .lastRun_ms = 0, .task = Task_Parse_VOFA};

extern float speedP;
extern float speedI;
extern char vofa_rx_buffer[50];
extern uint8 vofa_rx_flag;

void Task_Parse_VOFA(void)
{
    if (vofa_rx_flag == 1)
    {
        float temp_val = 0.0f;

        // 遍历参数表，逐个尝试匹配
        for (int i = 0; i < vofa_param_count; i++)
        {
            // 使用表中配置的字符串格式（如 "KP:%f"）去匹配
            if (sscanf(vofa_rx_buffer, vofa_map[i].vofa_cmd, &temp_val) == 1)
            {
                if(temp_val >= 0)
                {
                    // 匹配成功，解引用指针，将值赋给对应的实际变量
                    *(vofa_map[i].var_ptr) = temp_val;
                }
                break; // 只要匹配中一个，就跳出循环，节省 CPU 算力
            }
        }

        vofa_rx_flag = 0; // 清除标志位
    }
}

//void Task_Parse_VOFA(void)
//{
//    if (vofa_rx_flag == 1)
//    {
//        float temp_val = 0.0f;
//        if (sscanf(vofa_rx_buffer, "KP:%f", &temp_val) == 1)
//        {
//            if(temp_val >= 0) speedP = temp_val;
//        }
//        else if (sscanf(vofa_rx_buffer, "KI:%f", &temp_val) == 1)
//        {
//            if(temp_val >= 0) speedI = temp_val;
//        }
//
//
//        vofa_rx_flag = 0; // 清除标志位
//    }
//}

//void Task_Get_Current(void)
//{
//     Current_Read();
//     Current_Deal();
//
//     if(ABS(L_Motor_Current)>8000 || ABS(R_Motor_Current)>8000)
//     {
//         Current_flag=1;
//     }
//}

#define STAGE_1_COUNT 120
#define STAGE_2_COUNT 500
#define HOLD_COUNT  100

static void Task_Brushless(void)
{
    static uint32_t counter = 0; // 静态计数器

    if(stop_flag)
    {
        // 只要 stop_flag 为真，计数器就持续累加，达到 STAGE_2_COUNT 后停止
//        if (counter < STAGE_2_COUNT)
//        {
//            counter++;
//        }
//
//        // --- 核心逻辑 ---
//
//        if (counter < STAGE_1_COUNT)
//                {
//                    // 【第一阶段】：初始等待阶段，占空比为 0
//                    Brushless_Set(0);
//                }
//                else if (counter < (STAGE_1_COUNT + HOLD_COUNT))
//                {
//                    // 【第二阶段】：起步阶段，保持在 1000 占空比静止不动一段时间
//                    Brushless_Set(1150);
//                }
//                else
//                {
//                    // 【第三/四阶段】：过了维持时间后，占空比从 1000 开始，随着计数器增加而稳步上升
//                    // 此时计算斜坡时，要扣除前面的【等待时间】和【1000维持时间】
//                    uint32_t duty = 1150 + (counter - STAGE_1_COUNT - HOLD_COUNT) * 10;
//
//                    // 【强烈建议加上限幅保护】
//                    // 防止占空比无限上升。如果你希望最终卡在 1320，可以把这里的注释打开：
//
//                    if (duty > 1360) {
//                        duty = 1360;
//                    }
//
//
//                    Brushless_Set(duty);
//                }

                   counter++;


               // --- 核心逻辑 ---

               if (counter < STAGE_1_COUNT)
                       {
                           // 【第一阶段】：初始等待阶段，占空比为 0
                           Brushless_Set(1000);
                       }
                       else
                       {
                           // 【第二阶段】：起步阶段，保持在 1000 占空比静止不动一段时间
                           Brushless_Set(1480);
                       }

             }
    else
    {
        // 当不满足 stop_flag 时，计数器彻底清零复位
        counter = 0;
        Brushless_Set(1000);
    }
}



//static void Task_CarWay(void)
//{
//
////    if(RampTime>0)
////     {
////         RampTime--;
////     }
//    if(DelayStop)
//        DelayStop--;
//    else if(SlowStop)
//        SlowStop--;
//    if(StopDisable)
//        StopDisable--;
//
//}
//
static void Task_flagif(void)
{

    Beep_Control();//蜂鸣器控制

}
int C_SUDU;
int sudu=0;
static void Task_Camera_FPS(void)//帧率计算线程
{
    C_SUDU=sudu;
    sudu=0;
    C_FPS=FPSbuff;
    FPSbuff=0;
}

//static void Task_Steer_Gyro_PID(void)
//{
//
//   temp=Fuzzy_Steer_Turning_PID(directAim, 0);
//
//   if(temp>520)  temp=540;
//   if(temp<-520) temp=-540; // k=17.33
//   Steer_Set(steermid-temp);
//
//}
//
//float casu_weight=1;
//float temp_k;
//static void Task_SteerPID(void)
//{
//
//    Get_Angle();
//
//    if(mode == 1)
//    {
//
//        temp=Fuzzy_Steer_Turning_PID(directAim, 0);
//
//        if(abs(temp)<100)
//        {
//           temp=temp*temp_k;
//        }
//
//
//
//    }
//
//    if(temp>540)  temp=540;
//    if(temp<-540) temp=-540; // k=17.33
//
//
//    AKM_Target_Angle=temp/AKM_K;
//    Steer_Set(steermid-temp);
//
//
//
//}
//
//
//
static void Task_Turn_PID(void)//转向测试线程
{

      sobel_getImage();//sobel优化二值化
      ImageProcess_Main();//摄像头图像处理

       Get_Encolder();

       Direction_Manage();




}
//
//
static void Task_MotorPID(void)
{
      Get_Encolder();//编码器测速采集
      Measure_speed = (Measure_Speedr+Measure_Speedz)/2;


//     Target_Motor=Motor_PID(DebugMotoring);
//      Speed_Set(Battery_normalization(Target_Motor),Battery_normalization(Target_Motor));

//      DebugMotoring
      Left_Target_Speed=Right_Target_Speed=50+DebugMotoring;
      if (use_pos_pid) {
          Target_Left  = Left_Motor_PID_Pos(Left_Target_Speed);
          Target_Right = Right_Motor_PID_Pos(Right_Target_Speed);
      } else {
          Target_Left  = Left_Motor_PID(Left_Target_Speed);
          Target_Right = Right_Motor_PID(Right_Target_Speed);
      }
      Speed_Set(Battery_normalization(Target_Left),Battery_normalization(Target_Right));


//      LADRC_Loop(&LeftMotor_LADRC,Left_Target_Speed,Measure_Speedz);
//      LADRC_Loop(&RightMotor_LADRC,Right_Target_Speed,Measure_Speedr);
//      Target_Left  = LeftMotor_LADRC.u;
//      Target_Right = RightMotor_LADRC.u;
//      Speed_Set(Target_Left,Target_Right);


//       LADRC_Loop(&LeftMotor_LADRC,150,Measure_speed);
//       Speed_Set(Battery_normalization(LeftMotor_LADRC.u),Battery_normalization(LeftMotor_LADRC.u));


//      LADRC_Loop(&Motor_LADRC,DebugMotoring,Measure_speed);
//      Speed_Set(Battery_normalization(Motor_LADRC.u),Battery_normalization(Motor_LADRC.u));
//      static uint8 send_count = 0;
//         send_count++;
//          if(send_count >= 3)
//          {
//              VOFA_SEND(Measure_Speedz, Measure_Speedr, 50+DebugMotoring);
//              send_count = 0; // 清零重新数
//          }
}

//void TOF_Callback()//TOF测距处理线程
//{
//    //uart_rx_interrupt(TOF_UART, 1);
//    dl1a_get_distance();
//    TOF_Dis_Last = TOF_Dis;
//    TOF_Dis = (float)dl1a_distance_mm/1000;
//    if(dl1a_finsh_flag == 1)
//    {
//        dl1a_finsh_flag = 0;
//    }
//
//}
//
static void Task_MotorExamine(void)
{

    Left_Target_Speed=Right_Target_Speed=DebugPWM;//目标速度设定

    Get_Encolder();
    Speed_Set(DebugPWM,DebugPWM);
    VOFA_SEND(Measure_Speedz, Measure_Speedr, Measure_Speedr);
}
#define TARGET_COUNT 560
static void Task_BrushlessExamine(void)
{
    static uint16_t examine_count = 0; // 执行次数计数器

    if (examine_count < TARGET_COUNT)
    {
        examine_count++;
        Brushless_Set(1400);   // 前 TARGET_COUNT 次保持 1350
    }
    else
    {
        Brushless_Set(1000);   // 达到次数后占空比置于 1000
    }
}

void Task_Get_Angle(void)
{
    Get_Angle();
}


static void Task_Key_Scan(void)//按键处理线程
{
      getKey();
//    Encoder_EC11_Analyze(Encoder_EC11_Scan());

}

static int base_speed = 0;
static int turn_diff = 0;
extern volatile int Start_Delay_ms;
extern PIDtype_s Left_Motorspeed;
extern PIDtype_s Right_Motorspeed;
float target_left_speed = 0;
float target_right_speed = 0;
float k=0;

static void Task_Run_PID(void)
{
    Get_Encolder();
   // Direction_Manage();//转向模式选择
    if(Start_Delay_ms == 1000 && abs(directAim) > 3 )
        {
            stop_flag = 0;
        }

    if (Start_Delay_ms > 0)
    {
            Start_Delay_ms -= 1;

            // 1. 物理层死锁电机：输出0，这时候轮胎抱死，手推不动，车身姿态最稳
            Speed_Set(0, 0);

            // 2. 算法层清空历史遗留：防止在这1秒内摄像头晃动导致PID积分器爆满
            Left_Motorspeed.sumError = 0;
            Left_Motorspeed.LastError = 0;
            Left_Motorspeed.PrevError = 0;
            Left_Motorspeed.NowError = 0;
            Left_Motorspeed.Pwm = 0;       // 增量式PID必须清空累计PWM

            Right_Motorspeed.sumError = 0;
            Right_Motorspeed.LastError = 0;
            Right_Motorspeed.PrevError = 0;
            Right_Motorspeed.NowError = 0;
            Right_Motorspeed.Pwm = 0;      // 增量式PID必须清空累计PWM

            // 3. 拦截完毕直接 return，不执行下方的正常PID计算
            return;

    }
//    if(Start_Delay_ms <= 1000 && abs(directAim) > 3 )
//    {
//        stop_flag = 0;
//    }
   base_speed=0;

   turn_diff = Turn_pwm;
   if (stop_flag == 1)
    {
        // 正常行驶状态
        base_speed = 340;       // 你原本设定的目标速度

        // 缓启动：第一次发车后的前 500 次调度（2ms × 500 = 1 秒）基础速度调低
        static uint16_t soft_start_count = 0;
        if (soft_start_count < 40)
        {
            soft_start_count++;
            base_speed = 200;   // 缓启动阶段的基础速度
        }

        turn_diff = Turn_pwm;   // 正常读取转向偏差
    }
    else
    {
        // 触发保护状态（出界）
        base_speed = 0;         // 目标速度置0，触发 PID 主动刹车
        turn_diff = 0;          // 强行消除转向差速，防止打转
    }
//        if(abs(directAim) ==43&&stop_flag == 1)
//         {
//             base_speed=80;
//             turn_diff = Turn_pwm;
//         }

//     LADRC_Loop(&LeftMotor_LADRC,base_speed-turn_diff,Measure_Speedz);
//     LADRC_Loop(&RightMotor_LADRC,base_speed+turn_diff,Measure_Speedr);
//     Target_Left  = LeftMotor_LADRC.u;
//     Target_Right = RightMotor_LADRC.u;
//     Speed_Set(Battery_normalization(Target_Left),Battery_normalization(Target_Right));
//    Target_Left=Left_Motor_PID(base_speed );
//    Target_Right=Right_Motor_PID(base_speed );

       // --- 核心修改：“加少减多”差速逻辑 ---

       float MAX_TURN_PWM = 50.0f;

       // 将 turn_diff 映射到 -1.0 ~ 1.0 之间
      k = turn_diff / MAX_TURN_PWM;

       // ==================== 2. 限幅保护 ====================
       // 借用你之前问的 range_protect 逻辑，防止 k 超过 -1 到 1 的边界
       // 甚至为了防止内侧轮减速过多，你可以像原代码一样限制在 -0.65 ~ 0.65
       if (k > 0.65f)  k = 0.65f;
       if (k < -0.65f) k = -0.65f;


       // ==================== 4. 乘以基准速度计算 ====================

       if (k >= 0)
       {
           // 左转：左轮是内侧轮（减速），右轮是外侧轮（加速）
           target_left_speed  = base_speed * (1 - k );
           target_right_speed = base_speed * (1+ k*0.2 );
       }
       else
       {
           // 右转：此时 k 是负数，取绝对值方便理解
           float k_abs = -k;

           // 右转：左轮是外侧轮（加速），右轮是内侧轮（减速）
           target_left_speed  = base_speed * (1 + k_abs*0.2);
           target_right_speed = base_speed * (1 - k_abs );
       }

       Target_Left  = Left_Motor_PID(target_left_speed);
       Target_Right = Right_Motor_PID(target_right_speed);

       Speed_Set(Target_Left, Target_Right);
       sudu++;
//    Stop_control();

//    Target_Motor=Motor_PID(base_speed);
//    Speed_Set(Battery_normalization(Target_Motor-turn_diff),Battery_normalization(Target_Motor+turn_diff));
////     Speed_Set(Battery_normalization(Target_Left),Battery_normalization(Target_Right));

}



//static void Task_Run_PID(void)
//{
//    static uint16_t startup_count = 0;   // 起步保持计数器
//    static uint16_t execution_count = 0; // 执行次数计数器
//    static uint8_t  current_gear = 1;    // 当前档位：1, 2, 3
//    static uint8_t  cycle_count = 0;     // 档位循环完成圈数
//
//    Get_Encolder();
//
//    // 1. 起步前保持速度为 0
//    if (startup_count < 1000)
//    {
//        startup_count++;
//        target_left_speed  = 0;
//        target_right_speed = 0;
//        Speed_Set(0, 0);
//        return;
//    }
//
//    // 2. 档位切换逻辑：每执行 1000 次切换一次
//    execution_count++;
//    if (execution_count >= 500)
//    {
//        execution_count = 0; // 计数器清零
//
//        current_gear++;      // 切换到下一个档位
//        if (current_gear > 3)
//        {
//            current_gear = 1; // 如果超过3档，循环回到1档
//            cycle_count++;   // 3档跑完绕回1档，记一圈
//        }
//    }
//
//    // 完成两圈档位循环后，占空比置 0 并停止测试
//    if (cycle_count >= 1)
//    {
//        target_left_speed  = 0;
//        target_right_speed = 0;
//        Speed_Set(0, 0);
//        return;
//    }
//
//    // 3. 根据当前档位，赋予对应的目标速度
//    switch (current_gear)
//    {
//        case 1:
//            target_left_speed  = 250;
//            target_right_speed = 250;
//            break;
//        case 2:
//            target_left_speed  = 300;
//            target_right_speed = 300;
//            break;
//        case 3:
//            target_left_speed  = 300;
//            target_right_speed = 150;
//            break;
//        default:
//            target_left_speed  = 0;
//            target_right_speed = 0;
//            break;
//    }
//    if (use_pos_pid) {
//        Target_Left  = Left_Motor_PID_Pos(target_left_speed);
//        Target_Right = Right_Motor_PID_Pos(target_right_speed);
//    } else {
//        Target_Left  = Left_Motor_PID(target_left_speed);
//        Target_Right = Right_Motor_PID(target_right_speed);
//    }
//    Speed_Set(Target_Left, Target_Right);
//
//}


//#define OPENLOOP_DUTY 7000
//
//static void Task_Run_PID(void)   // 开环占空比-转速测试：2 秒后发车，恒定占空比跑 5 秒后停
//{
//    static uint16_t startup_count = 0;   // 起步保持计数器
//    static uint16_t run_count = 0;       // 恒定占空比运行计数器
//
//    Get_Encolder();   // 读取编码器（Measure_Speedz/r 由 Task_VOFA 发送）
//
//    // 前 2 秒（2ms × 1000 次）保持占空比 0
//    if (startup_count < 1000)
//    {
//        startup_count++;
//        target_left_speed  = 0;
//        target_right_speed = 0;
//        Speed_Set(0, 0);
//        return;
//    }
//
//    // 运行满 5 秒（2ms × 2500 次）后占空比置 0 停止
//    if (run_count >= 500)
//    {
//        target_left_speed  = 0;
//        target_right_speed = 0;
//        Speed_Set(0, 0);
//        return;
//    }
//    run_count++;
//
//    // 2 秒后：恒定占空比开环运行
//    target_left_speed  = OPENLOOP_DUTY;  // 借用目标速度通道在 VOFA 上显示当前占空比
//    target_right_speed = OPENLOOP_DUTY;
//    Speed_Set(OPENLOOP_DUTY, OPENLOOP_DUTY);
//}

static void Task_Angle_PID(void)
{

    Direction_Manage();
}
extern int route_plan_3[];
extern int cross_count;
extern float  Yaw;
extern float Left_Pos_Pout;   // 位置式左轮 P 项（调试）
extern float Left_Pos_Iout;   // 位置式左轮 I 项（调试）
extern float Right_Pos_Pout;  // 位置式右轮 P 项（调试）
extern float Right_Pos_Iout;  // 位置式右轮 I 项（调试）
void Task_VOFA()
{
//
//    PID_VOFA.fdata[0]=-Measure_Speedz;
//
//    PID_VOFA.fdata[1]=-Measure_Speedr;
//
//    PID_VOFA.fdata[2]= Measure_Direction;
//
//    VOFA_Send(PID_VOFA.fdata[0],PID_VOFA.fdata[1],PID_VOFA.fdata[2]);

    VOFA_SEND(Measure_Speedz, Measure_Speedr, target_left_speed,target_right_speed,Target_Left, Target_Right,Yaw);

}
