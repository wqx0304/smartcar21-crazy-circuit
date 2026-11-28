#include "zf_common_headfile.h"
#include "processing.h"
#include "grayImageContour.h"
#include "turn.h"
#include "pid.h"
#include "zf_device_ips114.h"
#include "filter.h"
#include "zf_driver_gpio.h"
#include "encolder.h"
#include "stdio.h"
#include "zf_common_font.h"
#include "Beep.h"
#include "Motor.h"


int ready_for_ramp = 0;

int ready_for_Obstacle=0;

int RampTime=0;

int trackStage=0; //0非特殊元素,1环岛,2斑马线,3三叉,4坡道

// ==================== 岔路口拓扑导航专用全局变量 ====================
// 1. 分别写死三个赛道的拓扑数组 (1左, 2右, 3直行)
int route_plan_1[] = {1, 3, 2};          // 无具体意义
int route_plan_2[] = {2, 1, 3, 1, 2};    // 赛道2参数
//int route_plan_3[] = {2,2, 3, 2, 2, 3, 1, 2, 3, 1, 1, 3, 3, 1,2,2,2,3,3,3,1,1,3,3,2,3,2,2,2,1,1,3,1,3,2};       // 赛道3参数
//int route_plan_3[] = {1, 3, 1, 3,3, 1, 1,1, 2,2,3,2,3};
//int route_plan_3[] = {2,2,3,2,3,2,2,1,1,2,1,2,2,3,2,3,3,2,3,3,3,2,3,2,3,2,3,2,1,2,1,2,2,3,3};
//int route_plan_3[] = {3,3};
int route_plan_3[] = { 3, 1, 1, 2, 1, 2, 1, 3, 1, 3, 1, 3, 1, 3, 3, 3, 1, 3, 3, 1, 3, 1, 1, 2, 1, 2, 2, 1, 1, 3, 1, 3, 1, 1,2};
//int route_plan_3[] = {2, 2, 2, 2, 3};
//int route_plan_3[] ={2,2,2,1,2,2,3};

// 2. 指针与长度默认挂载赛道1
int *active_route_plan = route_plan_1;
int active_route_length = sizeof(route_plan_1) / sizeof(route_plan_1[0]);

// 3. UI 交互专用变量
int current_track_mode = 3; // UI只需改变这个值(1/2/3)，底层自动切换赛道！
int last_track_mode = 1;    // 内部用来检测是否刚发生了切换

// 4. 运行状态变量
int cross_count = 0;        // 记录经过了第几个路口
int cross_state = 0;        // 状态机
int max_road_width = 0;     // 最大宽度
// ====================================================================

int current_running_track = 0; // 记录当前正在运行的赛道编号 (默认0代表没发车)

int mode = 1;//控制模式 0 电磁 1 摄像头 2 障碍 3出库 4入库

#define GRAY_R (1)//这是卷积核的半径
#define GRAY_HS (GRAY_R)
#define GRAY_HE (PIMAGE_H-GRAY_R)
#define GRAY_WS (1)
#define GRAY_WE (PIMAGE_W-1)
int recent_effective_line=1;//初始最近有效行

#define   BASEPOINTSNUM    (6)

#define Scan_Width (12)//扫线范围
float cos_side_turn = 0;

#define BASECONTROLLINE (16)
#define BASEFINDLINE (40)
volatile int ControlLine=BASECONTROLLINE;//控制行,远
volatile int FindLine=BASEFINDLINE;//找线行，近，找到控制行靠下一行

unsigned char processImage[60][93];

int SearchLeft=10;
int SearchMid=46;
int SearchRight=70;

int StartingLine_k;

int Nearline_Control=30;
int Farline_Control=20;//远近控制行
extern float Con_k,Con_b;
extern int Speed_Nor_High;
//extern int raw_env_brightness;


int lineHigh[PIMAGE_W];//每一列的行高

int L_Find = 0;//左边基点
int R_Find = 0;//右边基点
int L_Find_Flag = 0;//左基点标志
int R_Find_Flag = 0;//右基点标志
int L_BaseEnd = 0;//当基点数量达到要求时，记录相应行
int R_BaseEnd = 0;

int Cross_Find_Flag = 0;

extern float Roll,Pitch,Yaw;

int Temp_SpeedAim=0;
extern int speedMin;
extern int speedMax;
extern int Speed_Nor_Low,Speed_Nor_High;

int road_w[60] = {
    7, 7, 7, 7, 7, 7,
    7, 7, 7, 7, 7, 7,
    7, 9, 9, 9, 9, 9,
    9, 9, 9, 10, 10, 10,
    10, 10, 10, 10, 10, 10,
    10, 10, 10, 10, 10, 10,
    10, 10, 10, 10, 10, 10,
    10, 10, 10, 10, 10, 10,
    10, 10, 10, 10, 10, 10,
    10, 11, 11, 11, 11, 11};//模板路宽

int mid[60] = {GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2,
        GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2,
        GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, GRAY_WE/2, };

uint8_t mid_sent[60];

//左线

int left[60] = {43,43,43,43,43,43,43,43,43,43,
                43,43,43,43,43,43,43,43,43,43,
                43,43,43,43,43,43,43,43,43,42,
                42,42,42,42,42,42,42,42,42,42,
                42,42,42,42,42,42,42,42,42,42,
                42,42,42,42,42,41,41,41,41,41,};

uint8_t left_sent[60];
//int qaws[60] = {42,41,40,40,40,40,40,40,40,40,40,40,40,40,40,40,40,40,40,40,40,40,39,39,39,39,39,39,39,39,39,39,39,39,39,39,39,39,39,39,39,39,39,39,39,39,39,39,39,39,39,39,39,38,38,38,38,38,38,37};

//右线

int right[60] = {51,51,51,51,51,51,51,51,51,51,
                 51,51,51,51,51,51,51,51,51,51,
                 51,52,52,52,52,52,52,52,52,52,
                 52,52,52,52,52,52,52,52,52,52,
                 52,52,52,52,52,52,52,52,52,52,
                 52,52,52,52,52,52,52,52,52,52,};

uint8_t right_sent[60];
//uint8_t edrf[60] = {45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45,45};
//用来记录在补线前是否找到了左右线
unsigned char isLeftFind[60] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, };

unsigned char isRightFind[60] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, };

int L_Miss = 0;//左丢线行
int R_Miss = 0;//右丢线行

int Turn_Point_L = 0;//左边拐点
int Turn_Line_L =0;
int Turn_Point_R = 0;//右边拐点
int Turn_Line_R =0;
int Times_L = 1;//找左拐点次数
int Times_R = 1;//找右拐点次数
int Extend_L = 1;//初始左边延伸方向
int Extend_R = 0;//初始右边延伸方向
int Dir_L = 1;//寻线左边延伸方向
int Dir_R = 0;//寻线右边延伸方向

int L_Totol_Line_Dev, L_Line_Dev, R_Totol_Line_Dev, R_Line_Dev;//总偏差和偏差
int Far_point[2], Near_point[2], connect_line[60] = {0};//0是行号x轴，1是列号y轴


int Gearshift;//换挡
int zebra_line = 0;//斑马线标志量
#define L_Boundary (1)
#define R_Boundary (2)
// 因为摄像头中轴方向是切线而弯道上视野左右端在图像内并不等距,所以弯道用一边补另一边线要乘一个补偿系数
#define BEND_C (1.2f)
int StopDisable = 0;//从motor借过来的

_Bool RotaryIsland_ON = 0;
_Bool Rampway_ON = 0;
_Bool Garage_ON = 0;//目前来看除非人为调整不然应该不是1//
_Bool Duandao_ON = 0;
_Bool Zhangai_ON = 0;
_Bool Zhijiao_ON = 0;
_Bool Zhijiao_left_ON = 0;
_Bool Zhijiao_right_ON = 0;

extern int grayImgAve;



void ImageProcess_Main(void)
{
    // ================= 1. 动态赛道挂载与安全清零机制 =================
    // 每次进入先检查 UI 是否切换了赛道模式
    if (current_track_mode != last_track_mode)
    {
        cross_count = 0; // 计步器安全清零！
        cross_state = 0; // 状态机安全复位！
        last_track_mode = current_track_mode; // 更新标记，防止下一帧重复清零

        // 重新挂载对应的赛道数组
        if (current_track_mode == 1)
        {
            active_route_plan = route_plan_1;
            active_route_length = sizeof(route_plan_1) / sizeof(route_plan_1[0]);
        }
        else if (current_track_mode == 2)
        {
            active_route_plan = route_plan_2;
            active_route_length = sizeof(route_plan_2) / sizeof(route_plan_2[0]);
        }
        else if (current_track_mode == 3)
        {
            active_route_plan = route_plan_3;
            active_route_length = sizeof(route_plan_3) / sizeof(route_plan_3[0]);
        }
    }

    // ================= 3. 核心图像处理主流程 =================
    if (Find_Base())
    {
        Find_Side();

        // 拓扑拦截优先于常规补线，防止冲突
        Handle_Y_Crossroad();

        // 如果没有被拦截器强行接管，再放行给原来的补线逻辑
        if (cross_state == 0) {
            Boundary_Analysis();
        }

        Find_Mid();
        CarControl_DirectAimArbitration();
        // CarControl_SpeedAimArbitration(); // 如果你需要速度控制，把这行注释去掉
        return;
    }
}


static int out_of_bounds_count = 0; // 静态变量，记录连续全黑（无路）的帧数
int CONFIRM_FRAMES = 20;             // 设定连续几帧看不到路才停车（根据你的摄像头帧率，通常设为3-5）

int Find_Base(void)
{
    int i, j;
    if (ready_for_ramp > 0)
    {
        ready_for_ramp--;
    }
    if (ready_for_Obstacle > 0)
    {
        ready_for_Obstacle--;
    }

    if (RampTime > 0)
    {
        RampTime--;
    }

    if (RampTime == 0)
    {
        if (mode == 1)
        {
            //============判断车有没有出界==============//
            int is_road_found = 0;              // 标记当前帧是否看到路
            for (j = GRAY_WS; j <= GRAY_WE - 1; j += 2)
                      {
                          if (processImage[52][j] == WROAD || processImage[50][j] == WROAD || processImage[54][j] == WROAD)
                          {
                              is_road_found = 1; // 只要找到一个白点，就说明当前帧还有路
                              break;
                          }
                      }

                      // 多帧防抖逻辑
                      if (is_road_found == 0)
                      {
                          // 当前帧没看到路，计数器累加
                          out_of_bounds_count++;

                          if (out_of_bounds_count >= CONFIRM_FRAMES)
                          {
                              // 真正确认出界：连续 CONFIRM_FRAMES 帧都没看到路
                             //  Beep(8);
                               Motor_Stop();
                              // Car_Stop(1, 0, 1); // 延时时间,减速时间
                              // isUIContine = 1;

                              // 触发停车后清零计数器，防止状态锁死（根据你的业务逻辑也可以不清零）
                              out_of_bounds_count = 0;
                              return 0;
                          }
                      }
                      else
                      {
                          // 核心：只要有一帧看到了路，计数器立刻清零，重新开始计算
                          out_of_bounds_count = 0;
                      }
            //=========================================//
        }
    }

    if (Garage_ON == 1)
    {
        if (StartingLine_k == 0)
        {
            ControlLine = 50;
        }
    }

    L_Find = 0;      // 左边基点
    R_Find = 0;      // 右边基点
    L_Find_Flag = 0; // 左基点标志
    R_Find_Flag = 0; // 右基点标志
    L_BaseEnd = 0;   // 当基点数量达到要求时，记录相应行
    R_BaseEnd = 0;

    L_Miss = 0; // 左丢线行
    R_Miss = 0; // 右丢线行

    Turn_Line_L = 0;  // 左边拐点行号
    Turn_Point_L = 0; // 左边拐点列号
    Turn_Line_R = 0;  // 右边拐点行号
    Turn_Point_R = 0; // 右边拐点
    Times_L = 1;      // 找左拐点次数
    Times_R = 1;      // 找右拐点次数
    Extend_L = 1;     // 初始左边延伸方向
    Extend_R = 0;     // 初始右边延伸方向
    Dir_L = 1;        // 寻线左边延伸方向
    Dir_R = 0;        // 寻线右边延伸方向

    // 行高判断,最近有效行判断
    for (j = GRAY_WS/*1*/; j <= GRAY_WE - 1; j++)
    {
        lineHigh[j] = 58;
        for (i = GRAY_HE - 1; i >= GRAY_HS; i--)
        {
            if (processImage[i][j] == BKOUT)
            {
                lineHigh[j] = i;
                if (i > recent_effective_line)
                {
                    recent_effective_line = i;//首先最靠左，其次最靠下的第一个黑像素点
                }
                break;
            }
        }
    }

    for (i = GRAY_HE - 1; i >= GRAY_HS; i--)
    {
        left[i] = 0;
        isLeftFind[i] = 0;

        right[i] = 92;
        isRightFind[i] = 0;
    }
    //===============================================================

    // 二值化扫线法
    //===========================寻找左线====================================
    for (i = GRAY_HE - 1; i >= BASEFINDLINE/*第一次40*/; i--) // 搜索20行图像寻找两边线基点
    {
        for (j = 0; j <= SearchRight; j++)
        {
            if (processImage[i][j] == BKOUT && processImage[i][j + 1] == BKOUT && processImage[i][j + 2] == WROAD && processImage[i][j + 3] == WROAD) // 找到该行左边界
            {
                left[i] = j + 1; // 记录该行左边界
                L_Find_Flag++;   // 找线标志+1
                isLeftFind[i] = 1; //该行左边界搜寻完毕
                if (i <= GRAY_HE - 1 - 2 && isLeftFind[i + 2])
                {
                    if (left[i] < left[i + 2])
                        Extend_L = 0; // 记录向左延伸方向
                    if (left[i] > left[i + 2])
                        Extend_L = 1; // 记录向右延伸方向
                }
                break;
            }
        }

        //将L_Find变成识别完成的那一行
        if (L_Find == 0 && isLeftFind[i] == 1)

        {
            L_Find = i;
        }

        //找到4次左边界点后认为找到了左边界
        /*行号 | 实际边界 | 填充后边界
           -----|----------|-----------
               55   | 找到 j=10 | j=10
               54   | 未找到    | j=10  ← 填充
               53   | 未找到    | j=10  ← 填充
               52   | 找到 j=12 | j=12
               51   | 找到 j=13 | j=13
               50   | 找到 j=14 | j=14*/
        if (L_Find_Flag == BASEPOINTSNUM)
        {
            L_BaseEnd = i; // 记录此边界
            for (i = L_BaseEnd + 1; i <= GRAY_HE - 1; i++)
            {
                if (isLeftFind[i] == 0)
                {
                    left[i] = left[L_BaseEnd]; // 清理未定义值，填充边界
                }
            }
            break;
        }
    }
    //======================================================================
    //=================================寻找右线，情况如上==================================
    for (i = GRAY_HE - 1; i >= BASEFINDLINE; i--) // 搜索20图像寻找两边线基点
    {
        for (j = 92; j >= SearchLeft; j--) //
        {
            if (processImage[i][j] == BKOUT && processImage[i][j - 1] == BKOUT && processImage[i][j - 2] == WROAD && processImage[i][j - 3] == WROAD) // 找到该行右边界
            {
                right[i] = j - 1; // 记录该行右边界
                R_Find_Flag++;    // 找线标志+1
                isRightFind[i] = 1;
                if (i <= GRAY_HE - 1 - 2 && isRightFind[i + 2])
                {
                    if (right[i] < right[i + 2])
                        Extend_R = 0; // 记录向左延伸方向
                    if (right[i] > right[i + 2])
                        Extend_R = 1; // 记录向右延伸方向
                }
                break;
            }
        }
        if (R_Find == 0 && isRightFind[i] == 1)
        {
            R_Find = i;
        }
        if (R_Find_Flag == BASEPOINTSNUM) // 找到足够边界
        {
            R_BaseEnd = i; // 记录此边界
            for (i = R_BaseEnd + 1; i <= GRAY_HE - 1; i++)
            {
                if (isRightFind[i] == 0)
                {
                    right[i] = right[R_BaseEnd];
                }
            }
            break;
        }
    }
    //===================================================================

    //=====================寻找中心线===================================
    SearchMid = 0; // 计算最近6行中心为下一图像扫描起始点
    for (i = GRAY_HE - 1; i >= GRAY_HE - 1 - BASEPOINTSNUM; i--)
    {
        SearchMid += (left[i] + right[i]) / 2;
    }
    SearchMid /= (BASEPOINTSNUM + 1);//求平均值
    if (SearchMid <= 5)
    {
        SearchMid = 5;
    }
    if (SearchMid >= GRAY_WE - 5)
    {
        SearchMid = GRAY_WE - 5;
    }
    //以下是错误检测
    //============离车辆太远==============
    if (L_Find < 5 && R_Find < 5 && (trackStage == 0))
    {
        // printf("L_Find = %d\n", L_Find);
        // printf("R_Find = %d\n", R_Find);
        // printf("L_BaseEnd = %d\n", L_BaseEnd);
        // printf("R_BaseEnd = %d\n", R_BaseEnd);
        L_BaseEnd = R_BaseEnd = 0;
    }
    //======================================================================
    //=====================================================================
    return 1;
}




int Forecast_Point = 0;
int Scan_Start = 0;
int Scan_End = 0;
volatile int intcrossroad = 0;
int intcrossroad_x = 0;
int Lossline_left_num, Lossline_right_num;
int Straight_judgment = 1; //直道判断标志变量
int cross_turn = 0;
int cross_turn_line = 0;
int Lu_F=0;
int Lu_L=0;
int Lu_R=0;



void Find_Side(void)
{
    int i, j, turn;
//    static float start_yaw_0=0.0f;
    intcrossroad = 0;
    Lossline_left_num = 0, Lossline_right_num = 0;
    Straight_judgment = 0;
    Lu_F=0,Lu_L=0,Lu_R=0;
    // 二值化巡线
    if (L_BaseEnd) // 左边寻到边线
    {
        for (i = L_BaseEnd - 1; i >= 1; i--) // 从最后找线点的下一行开始寻线
        {
            Forecast_Point = left[i + 1];             // 寻线点定为上一边界
            Scan_Start = Forecast_Point - Scan_Width; // 寻线初始点
            Scan_End = Forecast_Point + Scan_Width;   // 寻线终止点
            if (Scan_Start > GRAY_WE - 1 - 1)         // 起始点限幅,最大90（91-1）
                Scan_Start = GRAY_WE - 1 - 1;
            if (Scan_End < GRAY_WS) // 终止点限幅
                Scan_End = GRAY_WS;
                //============================找左边界=====================================
            for (j = Scan_Start; j <= Scan_End; j++)
            {
                if (processImage[i][j-1] == BKOUT && processImage[i][j] == BKOUT && processImage[i][j + 1] == WROAD&& processImage[i][j + 2] == WROAD) // 找到左边界
                {
                    left[i] = j;
                    isLeftFind[i] = 1;//确认这一行已经找到左边界
                    L_Find_Flag++;
                    if (isLeftFind[i + 2])
                    {
                        if (left[i] < left[i + 2])
                            Dir_L = 0; // 向左延伸
                        if (left[i] > left[i + 2])
                            Dir_L = 1; // 向右延伸
                    }
                    break;
                }
            }
              //=========================================================================
              //==========================记录拐点======================================
            if (Dir_L != Extend_L && Times_L && L_Miss == 0 && i < GRAY_HE - BASEPOINTSNUM)
            {
                if (Dir_L) // 由左延伸变为向右延伸
                {
                    if (left[i + 1] > left[i + 2])
                        turn = i + 2; // 取最左边的点为拐点
                    else
                        turn = i + 1;
                }
                else // 由右延伸变为左延伸
                {
                    if (left[i + 1] > left[i + 2])
                        turn = i + 1; // 取最右边的点为拐点
                    else
                        turn = i + 2;
                }
                Turn_Line_L = turn;
                Turn_Point_L = left[turn];
                Times_L = 0;
            }
             //======================================================================
            if (isLeftFind[i] == 0 && L_Miss == 0) // 如果之前没丢线
            {
                L_Miss = i; // 记录丢线
            }
        }

        if (Turn_Line_L >= 5 && Turn_Line_L <= 54)
        {
            cos_side_turn = PointAngleCOSCaculate(Turn_Line_L, Turn_Point_L,
                                                  Turn_Line_L - 5, left[Turn_Line_L - 5],
                                                  Turn_Line_L + 5, left[Turn_Line_L + 5]);
            if (cos_side_turn > -0.7f) // 角度足够尖锐，确认为真实拐点
            {
                L_Miss = Turn_Line_L; // 截断边线
            }
        }
    }

    else
    {
        L_Miss = GRAY_HE - 1;//从最下面就开始丢线
    }

    if (R_BaseEnd)//右边，如上
    {
        for (i = R_BaseEnd - 1; i >= 1; i--) // 从基点开始寻线
        {
            Forecast_Point = right[i + 1]; // 寻线点定为上一边界

            Scan_Start = Forecast_Point + Scan_Width; // 寻线初始点
            Scan_End = Forecast_Point - Scan_Width;   // 寻线终止点
            if (Scan_Start < GRAY_WS + 1)             // 起始点限幅
                Scan_Start = GRAY_WS + 1;
            if (Scan_End > GRAY_WE - 1) // 终止点限幅
                Scan_End = GRAY_WE - 1;

            for (j = Scan_Start; j >= Scan_End; j--)
            {
                if (processImage[i][j - 2] == WROAD &&processImage[i][j - 1] == WROAD && processImage[i][j] == BKOUT&& processImage[i][j + 1] == BKOUT) // 找到右边界左侧
                {
                    right[i] = j;
                    isRightFind[i] = 1;
                    R_Find_Flag++;
                    if (isRightFind[i + 2])
                    {
                        if (right[i] < right[i + 2])
                            Dir_R = 0; // 向左延伸
                        if (right[i] > right[i + 2])
                            Dir_R = 1; // 向右延伸
                    }
                    break;
                }
            }
            if (Dir_R != Extend_R && Times_R && R_Miss == 0 && i < GRAY_HE - BASEPOINTSNUM)
            {
                if (Dir_R) // 由左延伸变为向右延伸
                {
                    if (right[i + 1] > right[i + 2])
                        turn = i + 2; // 取最左边的点为拐点
                    else
                        turn = i + 1;
                }
                else // 由右延伸变为左延伸
                {
                    if (right[i + 1] > right[i + 2])
                        turn = i + 1; // 取最右边的点为拐点
                    else
                        turn = i + 2;
                }
                Turn_Line_R = turn;
                Turn_Point_R = right[turn];
                Times_R = 0;
            }
            if (isRightFind[i] == 0 && R_Miss == 0)
            {
                R_Miss = i;
            }
        }
        if (Turn_Line_R >= 5 && Turn_Line_R <= 54)
        {
            cos_side_turn = PointAngleCOSCaculate(Turn_Line_R, Turn_Point_R,
                                                  Turn_Line_R - 5, right[Turn_Line_R - 5],
                                                  Turn_Line_R + 5, right[Turn_Line_R + 5]);
            if (cos_side_turn > -0.7f)
            {
                R_Miss = Turn_Line_R;
            }
        }
    }

    else
    {
        R_Miss = GRAY_HE - 1;
    }


    // =======================================================================================
   // 【终极进化版】：6列空间拓扑投票雷达（无时滞、强容错，绝杀1秒时滞）
   // =======================================================================================
   if ((L_Miss > 15 || R_Miss > 15) && trackStage != 1)
   {
       // 0帧延迟，每帧进入先清空历史状态
       Lu_L = 0;
       Lu_R = 0;
       Lu_F = 0;

       // -------------------------------------------------------------------
       // 1. 左侧分支 Lu_L：6列空间几何投票
       // -------------------------------------------------------------------
       int valid_cols_L = 0; // 记录投赞成票的列数

       for (j = 5; j <= 10; j++) // 恢复原版高级感：横向扫六列
       {
           int jump_cnt = 0;
           int p1 = -1, p2 = -1;

           for (i = 10; i < 50; i++) // 纵向全图扫描
           {
               if (processImage[i][j] != processImage[i + 1][j])
               {
                   if (jump_cnt == 0)      p1 = i;
                   else if (jump_cnt == 1) p2 = i;

                   jump_cnt++;
                   if (jump_cnt > 2) break; // 超过 2 个跳变说明本列有噪声，直接打断，废弃本列投票！
               }
           }

           // 只有本列刚好只有 2 个跳变点时，才计算其闭环宽度
           if (jump_cnt == 2)
           {
               int w = p2 - p1;
               if (w >= 2 && w <= 7) // 满足你提议的路宽约束
               {
                   valid_cols_L++; // 独立宽度通过，本列投赞成票！
               }
           }
       }

       // 瞬间确认左侧真路开闸，0帧延迟，秒进状态机锁死车头航向！
       if (valid_cols_L >= 5)
       {
           Lu_L = 1;
       }

       // -------------------------------------------------------------------
       // 2. 右侧分支 Lu_R：6列空间几何投票
       // -------------------------------------------------------------------
       int valid_cols_R = 0;

       for (j = 82; j <= 87; j++) // 右侧横向扫六列
       {
           int jump_cnt = 0;
           int p1 = -1, p2 = -1;

           for (i = 10; i < 50; i++)
           {
               if (processImage[i][j] != processImage[i + 1][j])
               {
                   if (jump_cnt == 0)      p1 = i;
                   else if (jump_cnt == 1) p2 = i;

                   jump_cnt++;
                   if (jump_cnt > 2) break;
               }
           }

           if (jump_cnt == 2)
           {
               int w = p2 - p1;
               if (w >= 2 && w <= 7)
               {
                   valid_cols_R++;
               }
           }
       }

       if (valid_cols_R >= 5)
       {
           Lu_R = 1;
       }

       // -------------------------------------------------------------------
       // 3. 前方通路 Lu_F 判断保持原样
       // -------------------------------------------------------------------
       int white_F = 0;
       for (i = 15; i >= 8; i--)
       {
           for (j = 20; j <= 70; j++)
           {
               if (processImage[i][j] == BKOUT && processImage[i][j + 1] == BKOUT && processImage[i][j + 2] == WROAD && processImage[i][j + 3] == WROAD)
                   white_F++;
           }
       }
       if (white_F >= 8)
       {
           Lu_F = 1;
       }
   }
    //======================================================================================
    // if ((L_Find > 55 || R_Find > 55) && L_Miss > 48 && R_Miss > 48)
    // {
    //     L_BaseEnd = R_BaseEnd = 0;
    // }

//    // 左直道、弯道预判断
//    if (L_Find)
//    {
//        L_Totol_Line_Dev = 0;
//        L_Line_Dev = 0;
//
//        int far_row_L = L_Miss + 5;//
//        if (far_row_L > 59) far_row_L = 59;//防越界
//
//        Far_point[0] = L_Miss + 5;
//        Far_point[1] = left[L_Miss + 5];
//        Near_point[0] = L_Find;
//        Near_point[1] = left[L_Find];
//        Connect_Line(Far_point, Near_point);//在 Far_point 和 Near_point 之间生成一条直线，并将直线上每个Y坐标（行号）对应的X坐标（列号）存储在 connect_line 数组中
//
//        for (i = L_Find; i >= L_Miss + 5; i--)
//        {
//            L_Totol_Line_Dev += (int)(left[i] - connect_line[i]);//该行的位置-理想直线在该行的位置
//        }
//        //计算左边界相对于理想直线的平均偏差，并放大10倍以便于整数处理和阈值判断。//
//        if ((L_Find - L_Miss - 5) != 0)
//            L_Line_Dev = (int)(10 * L_Totol_Line_Dev / abs(L_Find - L_Miss - 5));
//    }
//        //================================================================//
//
//    // 右直道、弯道预判断  如上
//    if (R_Find)
//    {
//        R_Totol_Line_Dev = 0;
//        R_Line_Dev = 0;
//        Far_point[0] = R_Miss + 5;
//        Far_point[1] = right[R_Miss + 5];
//        Near_point[0] = R_Find;
//        Near_point[1] = right[R_Find];
//        Connect_Line(Far_point, Near_point);
//        for (i = R_Find; i >= R_Miss + 5; i--)
//        {
//            R_Totol_Line_Dev += (int)(right[i] - connect_line[i]);
//        }
//        if ((R_Find - R_Miss - 5) != 0)
//            R_Line_Dev = (int)(10 * R_Totol_Line_Dev / abs(R_Find - R_Miss - 5));
//    }
//    //=======================================================================//
//
//    if (abs(L_Line_Dev) <= 20 && abs(R_Line_Dev) <= 20)
//    {
//        Straight_judgment = 1;
//    }
//
//    if (trackStage != 0)
//        return;    // 仅在非特殊元素触发决策
//    Gearshift = 0; // 常速
//    zebra_line = 0;
//    int Distance = GRAY_HE - 1;
//
//    if (Straight_judgment == 1)
//    {
//       //==================判断为直道之后进行详细的速度判定=============================
//        for (j = 43; j <= 50; j++) // 判断是否极速(图像中心宽9,长40-2)  此时j为竖行
//        {
//            for (i = (GRAY_HE - 1) / 2; i >= 1; i--)
//            {
//                if (processImage[i][j] == BKOUT)
//                    break;
//            }
//            if (i < Distance) // 最远行
//                Distance = i;
//        }
//
//        if (Distance <= 3 && (L_Miss < 5 || R_Miss < 5))
//            Gearshift = 4; // 极速
//
//        else               // 判断是否全速(图像中心宽9,长40-7)
//        {
//            Distance = GRAY_HE - 1;//清除极速判断的结果
//
//            for (j = 41; j <= 52; j++)
//            {
//                for (i = (GRAY_HE - 1) / 2; i >= 1; i--)
//                {
//                    if (processImage[i][j] == BKOUT)
//                        break;
//                }
//                if (i < Distance)
//                    Distance = i;
//            }
//            if (Distance <= 5 && (L_Miss < 8 || R_Miss < 8))
//                Gearshift = 3; // 全速
//
//            else               // 判断是否高速(图像中心宽11,长80-12)
//            {
//                Distance = GRAY_HE - 1;//清除判断的结果
//                for (j = 39; j <= 53; j++)
//                {
//                    for (i = (GRAY_HE - 1) / 2; i >= 1; i--)
//                    {
//                        if (processImage[i][j] == BKOUT)
//                            break;
//                    }
//                    if (i < Distance)
//                        Distance = i;
//                }
//                if (Distance <= 8)
//                    Gearshift = 2; // 高速
//                else               // 判断是否加速(图像中心宽11,长80-12)
//                {
//                    Distance = GRAY_HE - 1;//清除判断的结果
//                    for (j = 37; j <= 55; j++)
//                    {
//                        for (i = (GRAY_HE - 1) / 2; i >= 1; i--)
//                        {
//                            if (processImage[i][j] == BKOUT)
//                                break;
//                        }
//                        if (i < Distance)
//                            Distance = i;
//                    }
//                    if (Distance <= 13)
//                        Gearshift = 1; // 加速
//                }
//           }
//        }
        //==========================================================
//    }
}




int img_type = 0;
float Lsm_k = 0, Lsm_b = 0; // 最小二乘法计算参数
float Lsm_r = 0;
int Lsm_count = 0;
int Lsm_x[6];
int Lsm_y[6];
float Lsm_k_last = 0, Lsm_b_last = 0; // 最小二乘法计算参数
float Lsm_r_last = 0;
int Lsm_count_last = 0;
int Lsm_x_last[6];
int Lsm_y_last[6];
float Lsm_k_Secondary = 0, Lsm_b_Secondary = 0; // 最小二乘法计算参数
float Lsm_r_Secondary = 0;
int Lsm_count_Secondary = 2;
int fit_Miss = 0;

float BASE_BEDN_COMPENSATE_K = BEND_C;


void Boundary_Analysis(void)
{
    int i, j;
    float compensate_k;         // 赛道宽度补偿比例

    // 静态声明近端超宽计数器，用作全局分支流控
    int wide_base_rows = 0;
    if (L_BaseEnd && R_BaseEnd && cross_state == 0)
    {
        for (i = 58; i >= 53; i--)
        {
            if (right[i] - left[i] > 16) wide_base_rows++;
        }
    }

    // =======================================================================================
    // 【第一优先：近端基准超宽复勘 —— 极限高空推进版（125Hz 5点空间拟合+时序滤波版）】
    //  修改点：寻找 5 个黄金点，并将搜索窗口整体向前（图像上方远景区）移至 14 ~ 3 行
    // =======================================================================================
    if (wide_base_rows >= 3 && L_BaseEnd && R_BaseEnd && cross_state == 0 && Lu_L == 0 && Lu_R == 0)
    {
        int temp_left[60] = {0}; //
        int temp_right[60] = {0}; //
        _Bool row_valid[60] = {0}; //

        // 核心微调：真中轴探测点同步前移至第 6 行，完美避开低空分叉肚子的干扰
        int true_center_row6 = 46;
        int l_edge = -1, r_edge = -1;
        for (int c = 1; c < 92; c++) //
        {
            if (processImage[6][c] == BKOUT && processImage[6][c+1] == WROAD && l_edge == -1) l_edge = c + 1;
            if (processImage[6][c] == WROAD && processImage[6][c+1] == BKOUT) r_edge = c;
        }
        if (l_edge != -1 && r_edge != -1 && (r_edge - l_edge >= 2) && (r_edge - l_edge <= 15))
        {
            true_center_row6 = (l_edge + r_edge) / 2;
        }

        // 核心微调：搜索点前移，纵向平铺扫描范围从 14~5 移动并加深至 14 ~ 3 行
        for (i = 14; i >= 3; i--)
        {
            temp_left[i] = GRAY_WS - 1; //
            temp_right[i] = GRAY_WE + 1; //

            // 【左线检索】：基于前移的第 6 行真中轴线进行安全限幅控制
            int scan_end_L = true_center_row6 + road_w[i] / 2 + 4; //
            if (scan_end_L > 90) scan_end_L = 90; //

            for (j = GRAY_WS; j <= scan_end_L; j++) //
            {
                if (processImage[i][j] == BKOUT && processImage[i][j + 1] == BKOUT && processImage[i][j + 2] == WROAD && processImage[i][j + 3] == WROAD) //
                {
                    temp_left[i] = j + 1; //
                    break;
                }
            }

            // 【右线检索】
            int scan_end_R = true_center_row6 - road_w[i] / 2 - 4; //
            if (scan_end_R < 2) scan_end_R = 2; //

            for (j = GRAY_WE - 1; j >= scan_end_R; j--) //
            {
                if (processImage[i][j] == BKOUT && processImage[i][j - 1] == BKOUT && processImage[i][j - 2] == WROAD && processImage[i][j - 3] == WROAD) //
                {
                    temp_right[i] = j - 1; //
                    break;
                }
            }

            // 验证高空这一行线段的合法性（前移后最远端标准路宽仍大于 2 像素）
            int w = temp_right[i] - temp_left[i]; //
            if (temp_left[i] >= GRAY_WS && temp_right[i] <= GRAY_WE - 1 && w >= 2 && w <= 12) //
            {
                row_valid[i] = 1; //
            }
        }

        // 核心微调：连续寻找 5 行完全纯净的黄金拟合区域，起始搜索行号也顺应前移到第 3 行
        int HIGH_BASE_NUM = 5;
        int clean_start_row = -1; //
        for (i = 3; i <= 14 - HIGH_BASE_NUM; i++) // 窗口自下往上滑动寻找
        {
            _Bool block_ok = 1; //
            for (int k = 0; k < HIGH_BASE_NUM; k++) { //
                if (!row_valid[i + k]) { block_ok = 0; break; } //
            }
            if (block_ok) { clean_start_row = i; break; } //
        }

        // 5点二乘法矩阵外推与时序防抽搐重写
        if (clean_start_row != -1) //
        {
            float sum_x = 0, sum_y_L = 0, sum_y_R = 0; //
            float sum_xx = 0, sum_xy_L = 0, sum_xy_R = 0; //

            for (i = clean_start_row; i < clean_start_row + HIGH_BASE_NUM; i++) //
            {
                sum_x    += i; //
                sum_y_L  += temp_left[i]; //
                sum_y_R  += temp_right[i]; //
                sum_xx   += (float)i * i; //
                sum_xy_L += (float)i * temp_left[i]; //
                sum_xy_R += (float)i * temp_right[i]; //
            }

            float den = HIGH_BASE_NUM * sum_xx - sum_x * sum_x; //
            float k_L = 0, b_L = 0, k_R = 0, b_R = 0; //

            if (fabs(den) > 1e-5f) //
            {
                k_L = (HIGH_BASE_NUM * sum_xy_L - sum_x * sum_y_L) / den; //
                b_L = (sum_y_L - k_L * sum_x) / HIGH_BASE_NUM; //
                k_R = (HIGH_BASE_NUM * sum_xy_R - sum_x * sum_y_R) / den; //
                b_R = (sum_y_R - k_R * sum_x) / HIGH_BASE_NUM; //
            }

            float k_stable = (k_L + k_R) / 2.0f; //
            float avg_x = sum_x / HIGH_BASE_NUM; //
            float avg_left_y = sum_y_L / HIGH_BASE_NUM; //
            float avg_right_y = sum_y_R / HIGH_BASE_NUM; //

            // 125Hz 极高帧率下的时序平滑滤网，彻底熨平高空长杠杆引发的微动抽搐
            static float last_k_stable = 0.0f;
            k_stable = last_k_stable * 0.65f + k_stable * 0.35f; // 一阶低通滑动滤波
            last_k_stable = k_stable;

            if (k_stable > 0.18f)  k_stable = 0.18f; // 刚性斜率硬限幅大闸
            if (k_stable < -0.18f) k_stable = -0.18f;

            float b_L_stable = avg_left_y - k_stable * avg_x; //
            float b_R_stable = avg_right_y - k_stable * avg_x; //

            for (i = 58; i >= 0; i--) //
            {
                left[i]  = (int)(k_stable * i + b_L_stable + 0.5f); //
                right[i] = (int)(k_stable * i + b_R_stable + 0.5f); //
            }

            L_BaseEnd = clean_start_row; //
            R_BaseEnd = clean_start_row; //
            L_Find = 58; R_Find = 58; //
            return; // 极限洗图成功，直接秒退，保护本帧数据
        }
    }

    // =======================================================================================
    // 【第二优先：中景区全时膨胀大闸门】
    // =======================================================================================
    if (wide_base_rows < 3 && Lu_L == 0 && Lu_R == 0) //
    {
        int mid_zone_bloat = 0; //
        for (i = 55; i >= 15; i--) //
        {
            if (right[i] - left[i] > 17) mid_zone_bloat++; //
        }

        if (mid_zone_bloat >= 2) //
        {
            for (i = 58; i >= 0; i--) //
            {
                left[i]  = left[58]; //
                right[i] = right[58]; //
            }
            return; // 拦截成功，直接秒退！
        }
    }

    // =======================================================================================
    // 【核心一阶差分消噪手术】
    // =======================================================================================
    if (Lu_L == 0 && Lu_R == 0) //
    {
        for (i = 57; i >= L_Miss + 1; i--) //
        {
            int diff = left[i] - left[i + 1]; //
            if (abs(diff) > 2) //
            {
                if (diff < 0) left[i] = left[i + 1] - 1; //
                else          left[i] = left[i + 1] + 1; //
            }
        }

        for (i = 57; i >= R_Miss + 1; i--) //
        {
            int diff = right[i] - right[i + 1]; //
            if (abs(diff) > 2) //
            {
                if (diff > 0) right[i] = right[i + 1] + 1; //
                else          right[i] = right[i + 1] - 1; //
            }
        }
    }

    // =======================================================================================
    // 【常规二乘法单边互补逻辑】
    // =======================================================================================
    if (L_BaseEnd && R_BaseEnd) //
    {
        if (L_Miss < R_Miss)  img_type = 0; //
        else                  img_type = 1; //
    }
    else if (L_BaseEnd)       img_type = 2; //
    else if (R_BaseEnd)       img_type = 3; //
    else if (trackStage != 4)  img_type = 4; //
    else                      img_type = 5; //

    switch (img_type) //
    {
    case 0:
    case 2:
    {
        if (R_Find) //
        {
            int safe_row = (R_Miss + 1 > 59) ? 59 : R_Miss + 1; //
            compensate_k = (float)(right[safe_row] - left[safe_row]) / road_w[safe_row]; //
        }
        else
            compensate_k = BASE_BEDN_COMPENSATE_K; //

        Least_Square_Method(L_Boundary, L_Miss + 1); //
        for (i = L_Miss; i >= 0; i--) //
        {
            left[i] = (int)(Lsm_k * i + Lsm_b + 0.5f); //
        }
        for (i = R_Miss; i >= 0; i--) //
        {
            right[i] = (int)(left[i] + compensate_k * road_w[i] + 0.5f); //
        }
        break;
    }
    case 1:
    case 3:
    {
        if (L_Find) //
            compensate_k = (float)(right[L_Miss + 1] - left[L_Miss + 1]) / road_w[L_Miss + 1]; //
        else
            compensate_k = BASE_BEDN_COMPENSATE_K; //

        Least_Square_Method(R_Boundary, R_Miss + 1); //
        for (i = R_Miss; i >= 0; i--) //
        {
            right[i] = (int)(Lsm_k * i + Lsm_b + 0.5f); //
        }
        for (i = L_Miss; i >= 0; i--) //
        {
            left[i] = (int)(right[i] - compensate_k * road_w[i] + 0.5f); //
        }
        break;
    }
    case 4: //
    {
        if (trackStage == 0) //
        {
            if (Crossroad()) return; //
        }
        break;
    }
    default:
        break;
    }

    if (!StopDisable) {} //
}

void Handle_Y_Crossroad(void)
{
    static float target_heading = 0.0f; // 核心：全局目标航向
    static int current_turn_dir = 0;    // 1左, 2右, 3直行
    static int has_expanded = 0;        // 记录直行时路宽是否发生过真实膨胀

    // 静态最高丢线行锁存器（仅用于拐弯分支防缩回）
    static int max_unified_miss = 0;

    if (trackStage != 0) return; //

    // =========================================================================
    // 前置计算：全图动态扫描，寻找最大相对膨胀量
    // =========================================================================
    int max_expansion = 0; //
    for(int i = 15; i <= 55; i++) //
    {
        if (left[i] <= 1 && right[i] >= 91) continue; //
        int current_width = right[i] - left[i]; //
        int expansion = current_width - road_w[i]; //
        if (expansion > max_expansion) { //
            max_expansion = expansion; //
        }
    }


    // =========================================================================
    // 【第一阶段：判断是否出状态】
    //  逻辑核心：若当前在状态1，满足条件则当场摘除标签，回归普通赛道状态0，放行控制流
    // =========================================================================
    if (cross_state == 1) //
    {
        float heading_error = Yaw - target_heading; //
        while (heading_error > 180.0f)  heading_error -= 360.0f; //
        while (heading_error < -180.0f) heading_error += 360.0f; //

        _Bool exit_trigger = 0;

        if (current_turn_dir == 1 || current_turn_dir == 2) // 弯道退出判定
        {
            if (fabs(heading_error) <= 45.0f) exit_trigger = 1; //
        }
        else if (current_turn_dir == 3) // 直行退出判定
        {
            if (has_expanded == 1 && max_expansion < 3 && (L_Miss < 16 || R_Miss < 16))                                    exit_trigger = 1; //
        }

        if (exit_trigger)
        {
            cross_count++;    // 计步器累加
            Beep(-1);         // 蜂鸣器提示
            cross_state = 0;  // 瞬间复位为常规状态！
            has_expanded = 0; // 清空直行膨胀标志位
        }
    }


    // =========================================================================
    // 【第二阶段：判断是否进状态】
    //  逻辑核心：无 else 拦截！若上阶段刚出状态，此时 cross_state 已变为 0，
    //            控制流会直接撞进本块，实现同帧无时滞“连续路口重新抢入”！
    // =========================================================================
    if (cross_state == 0) //
    {
        max_unified_miss = 0; // 只要处于状态0，最高丢线锁存器死死重置为0

        if ((Lu_L || Lu_R)  && max_expansion > 1) //
        {
            Beep(-1); //

            if (cross_count == 0) { //
                target_heading = Yaw; //
            }

            if (cross_count < active_route_length) { //
                current_turn_dir = active_route_plan[cross_count]; //
            } else {
                current_turn_dir = 3; //
            }

            if (current_turn_dir == 1)      target_heading -= 90.0f; //
            else if (current_turn_dir == 2) target_heading += 90.0f; //

            while (target_heading > 180.0f)  target_heading -= 360.0f; //
            while (target_heading < -180.0f) target_heading += 360.0f; //

            cross_state = 1; // 当场打上状态1标签，控制流继续无阻碍向下推进！
        }
    }


    // =========================================================================
    // 【第三阶段：针对最终当前状态进行拉线】
    //  逻辑核心：只负责执行。若前两阶段发生了 1 -> 0 -> 1 的极限剧变，
    //            本阶段拿到的也是最新状态的路径规划，确保吐给控制环的数据绝对无毒。
    // =========================================================================
    if (cross_state == 1) //
    {
        // 1. 基础限幅与统一丢线计算
        int safe_L_miss = (L_Miss < 0) ? 0 : ((L_Miss > 58) ? 58 : L_Miss); //
        int safe_R_miss = (R_Miss < 0) ? 0 : ((R_Miss > 58) ? 58 : R_Miss); //
        int unified_miss = (safe_L_miss > safe_R_miss) ? safe_L_miss : safe_R_miss; //
        if (unified_miss == 0) unified_miss = 58; //

        // 2. 解耦过滤：只有拐弯分支（状态1和2）才激活单向最高行滤网，直走分支完全解耦
        if (current_turn_dir == 1 || current_turn_dir == 2)
        {
            if (unified_miss < max_unified_miss) unified_miss = max_unified_miss; //
            else                                 max_unified_miss = unified_miss; //
        }

        // 3. 靶向执行具体拉线
        if (current_turn_dir == 1) // 左转拉线
        {
            for (int i = unified_miss; i >= 0; i--) { left[i] = 0; right[i] = 5; } //
        }
        else if (current_turn_dir == 2) // 右转拉线
        {
            for (int i = unified_miss; i >= 0; i--) { left[i] = 87; right[i] = 92; } //
        }
        else if (current_turn_dir == 3) // 直行拉线
        {
            if (max_expansion > 25) { //
                has_expanded = 1;     //
            }

            if (unified_miss >= 40) // 近端防错标准数组拉直
            {
                for (int i = unified_miss; i >= 0; i--)
                {
                    left[i]  = (i < 29) ? 43 : ((i < 55) ? 42 : 41); //
                    right[i] = (i < 21) ? 51 : 52;                  //
                }
            }
            else // 中远景单边锚点刚性平移
            {
                if (Lu_L && !Lu_R) //
                {
                    int anchor_R = right[30]; //
                    for (int i = unified_miss; i >= 0; i--) //
                    {
                        right[i] = anchor_R; left[i] = right[i] - road_w[i]; //
                    }
                }
                else if (!Lu_L && Lu_R) //
                {
                    int anchor_L = left[30]; //
                    for (int i = unified_miss; i >= 0; i--) //
                    {
                        left[i] = anchor_L; right[i] = left[i] + road_w[i]; //
                    }
                }
                else //
                {
                    for (int i = unified_miss; i >= 0; i--) //
                    {
                        left[i] = left[58]; right[i] = right[58]; //
                    }
                }
            }
        }
    }
}

void Find_Mid(void)
{
    int i;
    Filter_1D_Edge(left, 0);   // 假设左边默认值/丢线值是 0
    Filter_1D_Edge(right, 92); // 假设右边默认值/丢线值是 92
    for (i = 1; i <= 58; i++)
    {
        mid[i] = (int)((left[i] + right[i]) * 0.5 + 0.5f);
    }
}


int Cross_L_Find_Flag = 0;
int Cross_R_Find_Flag = 0;
// 沿用电磁数据或者干脆最远行
int Crossroad(void)
{
    int Mid, road_cross, i, j;
    int way = 0, long_line = GRAY_HE - 1;
    Cross_L_Find_Flag = 0;
    Cross_R_Find_Flag = 0;
    if (intcrossroad == 1)
    {
        for (i = L_Miss; i >= GRAY_HS; i--)
        {
            left[i] = 0;
            isLeftFind[i] = 0;
        }
        for (i = R_Miss; i >= GRAY_HS; i--)
        {
            right[i] = GRAY_WE;
            isRightFind[i] = 0;
        }
        if (L_Miss < 50 && R_Miss < 50)
        {
            Least_Square_Method(L_Boundary, L_Miss + 1);
            for (i = L_Miss; i >= 0; i--)
            {
                left[i] = (int)(Lsm_k * i + Lsm_b + 0.5f); // 由拟合直线计算横坐标
            }
            Least_Square_Method(R_Boundary, R_Miss + 1);
            for (i = R_Miss; i >= 0; i--)
            {
                right[i] = (int)(Lsm_k * i + Lsm_b + 0.5f); // 由拟合直线计算横坐标
            }
        }
        else if (L_Miss < 50 && R_Miss >= 50)
        {
            Least_Square_Method(L_Boundary, L_Miss + 1);
            for (i = L_Miss; i >= 0; i--)
            {
                left[i] = (int)(Lsm_k * i + Lsm_b + 0.5f); // 由拟合直线计算横坐标
            }
            for (i = R_Miss; i >= 0; i--)
            {
                right[i] = (int)(left[i] + road_w[i] + 0.5f);
            }
        }
        else if (L_Miss >= 50 && R_Miss < 50)
        {
            Least_Square_Method(R_Boundary, R_Miss + 1);
            for (i = R_Miss; i >= 0; i--)
            {
                right[i] = (int)(Lsm_k * i + Lsm_b + 0.5f); // 由拟合直线计算横坐标
            }
            for (i = L_Miss; i >= 0; i--)
            {
                left[i] = (int)(right[i] - road_w[i] + 0.5f);
            }
        }
        else
        {
            intcrossroad = 0;
            Cross_Find_Flag = 1;
        }
    }
    if (intcrossroad == 0)
    {
        for (j = 16; j <= 75; j++) // 找最远白线
        {
            for (i = GRAY_HE - 1; i > 0; i--)
            {
                if (processImage[i][j] == BKOUT)
                    break;
            }
            if (i < long_line) // 更远
            {
                long_line = i; // 记录当前最远直线长度
                way = j;       // 记录最远列
            }
        }
        if (way > GRAY_WS + 5 && way < GRAY_WE - 1 - 5)
        {
            for (i = GRAY_HE - 1; i > 0; i--)
            {
                if (processImage[i][way - 5] == BKOUT)
                    break;
            }
            for (j = GRAY_HE - 1; j > 0; j--)
            {
                if (processImage[j][way + 5] == BKOUT)
                    break;
            }
            if (i < j) // 左边更远
                Mid = way - 5;
            else if (i > j)
                Mid = way + 5;
            else
                Mid = way;
            for (i = GRAY_HE / 2; i >= 1; i--) // 从一半图像开始向远处搜索
            {
                left[i] = GRAY_WS - 1;
                right[i] = GRAY_WE + 1;

                for (j = Mid; j >= GRAY_WS; j--) // 从上次中心点向左搜索
                {
                    if (processImage[i][j] == BKOUT && processImage[i][j + 1] == WROAD) // 找到该行左边界
                    {
                        left[i] = j;
                        break;
                    }
                }
                for (j = Mid; j <= GRAY_WE - 1; j++) // 从上次中心点向右搜索
                {
                    if (processImage[i][j - 1] == WROAD && processImage[i][j] == BKOUT) // 找到该行右边界
                    {
                        right[i] = j;
                        break;
                    }
                }
            }
            for (i = GRAY_HE / 2; i >= 10; i--)
            {
                road_cross = right[i] - left[i];
                if (left[i] >= GRAY_WS - 1 && right[i] <= GRAY_WE + 1 && road_cross > road_w[i] * 2 / 3 && road_cross < road_w[i] * 4 / 3)
                {
                    L_Find = R_Find = i - 6;
                    Least_Square_Method(L_Boundary, L_Find);
                    for (i = L_Find; i <= GRAY_HE - 1; i++)
                    {
                        left[i] = (int)(Lsm_k * i + Lsm_b + 0.5f); // 由拟合直线计算横坐标
                    }
                    Least_Square_Method(R_Boundary, R_Find);
                    for (i = R_Find; i <= GRAY_HE - 1; i++)
                    {
                        right[i] = (int)(Lsm_k * i + Lsm_b + 0.5f); // 由拟合直线计算横坐标
                    }
                    break;
                }
            }
        }
    }

       else if (intcrossroad == 2)//标志识别到直角
        {
         return 1;

        }
        return 1;
}

// 专治高增益下的边缘抖动和狗牙 (滑动中值滤波)
void Filter_1D_Edge(int *line_array, int invalid_val)
{
    int temp[60];
    for (int i = 0; i < 60; i++) temp[i] = line_array[i]; // 备份

    for (int i = 2; i < 58; i++)
    {
        // 如果当前点是丢线状态，不参与滤波
        if (temp[i] == invalid_val) continue;

        int window[5] = {temp[i-2], temp[i-1], temp[i], temp[i+1], temp[i+2]};

        // 5点冒泡排序找中值
        for (int a = 0; a < 3; a++) {
            for (int b = a + 1; b < 5; b++) {
                if (window[a] > window[b]) {
                    int t = window[a]; window[a] = window[b]; window[b] = t;
                }
            }
        }
        line_array[i] = window[2]; // 写回滤波后的平滑值
    }
}


//-------------------------------------------------------------------------------------------------------------------
//  @brief      计算三点角度
//  @param      int xO,int yO,int xA,int yA,int xB,int yB
//  @return     float
//  @since      v1.0
//  Sample usage:
//  @note       O A B cosAOB
//-------------------------------------------------------------------------------------------------------------------
float PointAngleCOSCaculate(int xO, int yO, int xA, int yA, int xB, int yB)
{
    float a, b, c, Cos_AOB;
    a = sqrtf((float)(xB - xO) * (xB - xO) + (yB - yO) * (yB - yO));
    b = sqrtf((float)(xA - xO) * (xA - xO) + (yA - yO) * (yA - yO));
    c = sqrtf((float)(xA - xB) * (xA - xB) + (yA - yB) * (yA - yB));
    Cos_AOB = (a * a + b * b - c * c) / (2 * a * b);
    return Cos_AOB;
}

float AngleCaculate(int side, int point, int len)
{
    // 初始化所有变量为默认值
    int x1 = 0, x2 = 0, x3 = 0, y1 = 0, y2 = 0, y3 = 0;
    float a, b, c, Cos_c;

    if (side == 0)
    { // 0左
        y2 = point;
        x2 = left[y2];
        y1 = point - len;
        x1 = left[y1];
        y3 = point + len;
        x3 = left[y3];
    }
    else if (side == 1)
    { // 1右
        y2 = point;
        x2 = right[y2];
        y1 = point - len;
        x1 = right[y1];
        y3 = point + len;
        x3 = right[y3];
    }
    else
    {
        // 无效的side值处理
        // 可以记录错误或返回特定值
        return -2.0f; // 返回无效值，因为余弦值范围是[-1,1]
    }

    // 检查点是否有效（防止除以零）
    if (len <= 0)
    {
        return -2.0f; // 无效长度
    }

    a = sqrtf((float)(x1 - x2) * (x1 - x2) + (y1 - y2) * (y1 - y2));
    b = sqrtf((float)(x2 - x3) * (x2 - x3) + (y2 - y3) * (y2 - y3));
    c = sqrtf((float)(x1 - x3) * (x1 - x3) + (y1 - y3) * (y1 - y3));

    // 防止除零错误
    if (a * b < 1e-6f)
    {
        return -2.0f; // 点之间距离太近，无法计算角度
    }

    Cos_c = (a * a + b * b - c * c) / (2 * a * b);

    // 确保结果在有效范围内
    if (Cos_c > 1.0f)
        Cos_c = 1.0f;
    else if (Cos_c < -1.0f)
        Cos_c = -1.0f;

    return Cos_c;
}


////-------------------------------------------------------------------------------------------------------------------
////  @brief      连接两点作线段
////  @param      uint8 Boundary,uint8 Line
////  @return     void
////  @since      v1.0
////  Sample usage:
////  @note       Lsm_k,Lsm_b
////---------------------------------------------------------------------------------------------------
void Connect_Line(int Point0[2], int Point1[2])
{
    int Start, End, i;
    float C_k, C_b;

    Start = Point0[0] > Point1[0] ? Point0[0] : Point1[0]; // Point1[0]行，Point1[1]列
    End = Point0[0] > Point1[0] ? Point1[0] : Point0[0];
    if ((Point0[0] - Point1[0]) == 0)
        C_k = 0;
    else
        C_k = (float)(Point0[1] - Point1[1]) / (Point0[0] - Point1[0]);

    C_b = Point0[1] - C_k * Point0[0];

    for (i = Start; i >= End; i--) // 15-70
    {
        if (i < 0 || i > 59) continue;//新增防越界
        connect_line[i] = (int)(C_k * i + C_b + 0.5);
    }
}


//-------------------------------------------------------------------------------------------------------------------
//  @brief      最小二乘法
//  @param      uint8 Boundary,uint8 Line
//  @return     void
//  @since      v1.0
//  Sample usage:
//  @note       Lsm_k,Lsm_b
//-------------------------------------------------------------------------------------------------------------------
void Least_Square_Method(int Boundary, int Line) // 最小二乘法
{
    uint8 i;
    int Lsm_X[BASEPOINTSNUM], Lsm_Y[BASEPOINTSNUM];                     // 最小二乘法横纵坐标
    float Lsm_ave_x = 0, Lsm_ave_y = 0, Numerator = 0, Denominator = 0; // 最小二乘法X,Y均值,最小二乘法计算中的分子,分母

//    if (Boundary == L_Boundary)
//    {
//        for (i = 0; i < BASEPOINTSNUM; i++)
//        {
//            Lsm_X[i] = Line + i + 1;
//            Lsm_Y[i] = left[Line + i + 1];
//        }
//    }
//    if (Boundary == R_Boundary)
//    {
//        for (i = 0; i < BASEPOINTSNUM; i++)
//        {
//
//            Lsm_X[i] = Line + i + 1;
//            Lsm_Y[i] = right[Line + i + 1];
//        }
//    }
    if (Boundary == L_Boundary)
        {
            for (i = 0; i < BASEPOINTSNUM; i++)
            {
                // 增读取限制
                int target_line = Line + i + 1;
                if (target_line > 59) target_line = 59;

                Lsm_X[i] = target_line;
                Lsm_Y[i] = left[target_line];
            }
        }
    if (Boundary == R_Boundary)
       {
           for (i = 0; i < BASEPOINTSNUM; i++)
           {
               int target_line = Line + i + 1;
               if (target_line > 59) target_line = 59;
               Lsm_X[i] = target_line;
               Lsm_Y[i] = right[target_line];
           }
       }
    for (i = 0; i < BASEPOINTSNUM; i++)
    {
        Lsm_ave_x += Lsm_X[i];
        Lsm_ave_y += Lsm_Y[i];
    }
    Lsm_ave_x /= BASEPOINTSNUM;
    Lsm_ave_y /= BASEPOINTSNUM;
    for (i = 0; i < BASEPOINTSNUM; i++)
    {
        Denominator += Lsm_X[i] * Lsm_X[i];
    }
    Denominator -= (float)(BASEPOINTSNUM * Lsm_ave_x * Lsm_ave_x);

    for (i = 0; i < BASEPOINTSNUM; i++)
    {
        Numerator += Lsm_X[i] * Lsm_Y[i];
    }
    Numerator -= (float)(BASEPOINTSNUM * Lsm_ave_x * Lsm_ave_y);

    Lsm_k = Numerator / Denominator;
    Lsm_b = (float)Lsm_ave_y - Lsm_k * Lsm_ave_x;
}
void Straight_line_equations(int x1, int y1, int x2, int y2, float *line_k, float *line_b)
{

    *line_k = (float)(y2 - y1) / (float)(x2 - x1);
    *line_b = (float)(y1 - (*line_k * x1));
}

unsigned int m_sqrt(unsigned int x)
{
    unsigned int ans = 0, p = 0x80;
    while (p != 0)
    {
        ans += p;
        if (ans * ans > x)
        {
            ans -= p;
        }
        p = (unsigned int)(p / 2);
    }
    return (ans);
}


//-------------------------------------------------------------------------------------------------------------------
//  @brief      发送边界
//  @param
//  @return     void
//  @since      v1.0
//  Sample usage:
//  @note
//-------------------------------------------------------------------------------------------------------------------
void image_sent(void)
{
    static uint8_t initialized = 0;

    if(!initialized)
    {
        seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_WIFI_SPI);
        initialized = 1;

    }
    for(int k=0; k<60; k++)
    {
        // 先限幅，再强制转换
        left_sent[k] = (uint8_t)((left[k] > 92) ? 92 : (left[k] < 0 ? 0 : left[k]));
        right_sent[k] = (uint8_t)((right[k] > 92) ? 92 : (right[k] < 0 ? 0 : right[k]));
        mid_sent[k] = (uint8_t)((mid[k] > 92) ? 92 : (mid[k] < 0 ? 0 : mid[k]));

    }
    seekfree_assistant_camera_information_config(SEEKFREE_ASSISTANT_MT9V03X, imageOut[0], 93, 60);
    seekfree_assistant_camera_boundary_config(X_BOUNDARY,60,left_sent,right_sent,mid_sent,NULL,NULL,NULL);
    seekfree_assistant_camera_send();
    seekfree_assistant_data_analysis ();
}

extern int directAim_speed;
//unsigned char CarControl_DirectAimArbitration(void)
//{
//        int i;
//        float cen=0;
//        float cen_speed=0;
//
//
//   ControlLine=(int)(Con_k *Temp_SpeedAim+Con_b+0.5);
//
//   if(ControlLine>Nearline_Control) ControlLine=Nearline_Control;
//
//   if(ControlLine<Farline_Control) ControlLine=Farline_Control;
//
//
//  for(i=ControlLine+1;i>=ControlLine-1;i--)
//  {
//    cen+=(float)(left[i]+right[i])/2;
//  }
//  cen/=3;
//
//  directAim=-(int)(cen-46.5+0.5);
//
//  for(i=ControlLine-4;i>=ControlLine-6;i--)
//  {
//      cen_speed+=(float)(left[i]+right[i])/2;
//  }
//  cen_speed/=3;
//
//  directAim_speed=-(int)(cen_speed-46.5+0.5);
//}

unsigned char CarControl_DirectAimArbitration(void)
{
        int i;
        float cen=0;





  for(i=20+1;i>=20-1;i--)
  {
    cen+=(float)(left[i]+right[i])/2;
  }
  cen/=3;

  directAim=-(int)(cen-46.5+0.5);

return 1;

}

extern int Measure_Direction;

int speedADD=0;
int speedDown=0;


unsigned char CarControl_SpeedAimArbitration(void)
{
if((trackStage == 0 || trackStage == 4))
{
    float p_spdaim=1.0f;
    float p_diraim=1.0f;
    Temp_SpeedAim = 0;

    if(Gearshift==4&&abs(directAim)>3)Gearshift=3;
    if(Gearshift==3&&abs(directAim)>5)Gearshift=2;
    if(Gearshift==2&&abs(directAim)>10)Gearshift=1;
    if(Gearshift==1&&abs(directAim)>15)Gearshift=0;

        switch(Gearshift)
        {
            case -5://怠速
                p_spdaim=-2.5f;
                p_diraim=1.0f;
                Temp_SpeedAim=speedMax+speedDown*p_spdaim;
                speedMin=Speed_Nor_Low+speedDown*p_spdaim;
                break;
            case -4://怠速
                p_spdaim=-1.5f;
                p_diraim=1.0f;
                Temp_SpeedAim=speedMax+speedDown*p_spdaim;
                speedMin=Speed_Nor_Low+speedDown*p_spdaim;
                break;
            case -3://怠速
                p_spdaim=-1.0f;
                p_diraim=1.0f;
                Temp_SpeedAim=speedMax+speedDown*p_spdaim;
                speedMin=Speed_Nor_Low+speedDown*p_spdaim;
                break;
            case -2://怠速
                p_spdaim=-0.75f;
                p_diraim=1.0f;
                Temp_SpeedAim=speedMax+speedDown*p_spdaim;
                speedMin=Speed_Nor_Low+speedDown*p_spdaim;
                break;
            case -1://减速
                p_spdaim=-0.5f;
                p_diraim=1.0f;
                Temp_SpeedAim=speedMax+speedDown*p_spdaim;
                speedMin=Speed_Nor_Low+speedDown*p_spdaim;
                break;
            case 0://常速
                p_spdaim=0.0f;
                p_diraim=1.0f;
                Temp_SpeedAim=speedMax+speedADD*p_spdaim;
                speedMin=Speed_Nor_Low+speedADD*p_spdaim;
            break;
            case 1://加速
                p_spdaim=0.2f;
                p_diraim=1.0f;
                Temp_SpeedAim=speedMax+speedADD*p_spdaim;
                speedMin=Speed_Nor_Low+speedADD*p_spdaim;
            break;
            case 2://高速
                p_spdaim=1.0f;
                p_diraim=1.0f;
                Temp_SpeedAim=speedMax+speedADD*p_spdaim;
                speedMin=Speed_Nor_Low+speedADD*p_spdaim;
            break;
            case 3://全速
                p_spdaim=2.0f;
                p_diraim=1.0f;
                Temp_SpeedAim=speedMax+speedADD*p_spdaim;
                speedMin=Speed_Nor_Low+speedADD*p_spdaim;
            break;
            case 4://极速
                p_spdaim=3.0f;
                p_diraim=1.0f;
                Temp_SpeedAim=speedMax+speedADD*p_spdaim;
                speedMin=Speed_Nor_Low+speedADD*p_spdaim;
            break;
}

    }





    return 1;
}

void Value_show(uint16 x,uint16 y,const char dat[],char buff[],int val)
{
    ips114_show_string(x,y,dat);
    sprintf(buff,"%2d",val);
    ips114_show_string(x+40,y,buff);
}
int show_image_number = 0;
extern int midthreshold;
void ProcessImage_Values()
{
    char buff[16];
    extern int16 C_FPS; //摄像头帧率
    Value_show(0,16,"PL:",buff,Turn_Point_L);
    Value_show(0,32,"PR:",buff,Turn_Point_R);
    Value_show(0,48,"TLL:",buff,Turn_Line_L);
    Value_show(0,64,"TLR:",buff,Turn_Line_R);
    Value_show(170,16,"LM:",buff,L_Miss);
    Value_show(170,32,"RM:",buff,R_Miss);
    Value_show(170,48,"LF:",buff,L_Find);
    Value_show(170,64,"RF:",buff,R_Find);
    if(show_image_number == 0)
    {
        ips114_set_color(RGB565_YELLOW, RGB565_BLACK);
        ips114_show_string(0,80,"Line:");
        ips114_set_color(RGB565_WHITE, RGB565_BLACK);
        Value_show(0,96,"gray:",buff,grayImgAve);
       // Value_show(0,112,"gray:",buff,raw_env_brightness);
        ips114_show_string(60,96,"AD:");
        ips114_show_int(90,96,directAim,2);
        Value_show(120,96,"plan3:",buff,route_plan_3[cross_count]);
        Value_show(120,112,"cross:",buff,cross_count);
//        Value_show(60,112,"DS",buff,directAim_speed);
//        Value_show(180,96,"SA:",buff,speedAim);
//        Value_show(180,112,"tC:",buff,Straight_judgment);
        Value_show(00,112,"FPS",buff,C_FPS);
        Value_show(60,112,"ll",buff,Lu_L);
        Value_show(180,96,"im:",buff,img_type);
        Value_show(180,112,"in:",buff,intcrossroad);


    }

//    else if(show_image_number == 1)
//    {
//        ips114_set_color(RGB565_YELLOW, RGB565_BLACK);
//        ips114_show_string(0,5,"Crossroad&&Garage:");
//        ips114_set_color(RGB565_WHITE, RGB565_BLACK);
//        Value_show(0,6,"JP",buff,jump_point);
//        Value_show(0,7,"Start",buff,Starting);
//        Value_show(60,6,"ic",buff,intcrossroad);
//        ips114_show_string(60,7,"Lk:");
//        ips114_show_float(90,7,Lsm_k,1,2);
//        ips114_show_string(120,6,"Lb:");
//        ips114_show_float(150,6,Lsm_b,1,2);
//        Value_show(120,7,"zl",buff,zebra_line);
//    }
//
//    else if(show_image_number == 2)
//    {
//        ips114_set_color(RGB565_YELLOW, RGB565_BLACK);
//        ips114_show_string(0,5,"RotaryIsland:");
//        ips114_set_color(RGB565_WHITE, RGB565_BLACK);
//        Value_show(0,6,"RL:",buff,Rounding_L);
//        Value_show(0,7,"RR:",buff,Rounding_R);
//        ips114_show_string(60,6,"CS:");
//        ips114_show_float(90,6,Cos_Angle,1,2);
//        Value_show(60,7,"IT:",buff,IslandType);
//        Value_show(120,6,"Rs:",buff,Rounding_size);
//    }
//
//    else if(show_image_number == 3)
//    {
//        ips114_set_color(RGB565_YELLOW, RGB565_BLACK);
//        ips114_show_string(0,5,"Rampway:");
//        ips114_set_color(RGB565_WHITE, RGB565_BLACK);
//        Value_show(0,6,"Ro:",buff,Roll);
//        ips114_show_string(0,7,"curvature:");
//        ips114_show_float(80, 7, curvature, 1, 3);
//        Value_show(60,6,"lc:",buff,left[ControlLine]);
//        Value_show(160,6,"Rc:",buff,right[ControlLine]);
//
//    }
//
//    else if(show_image_number == 4)
//    {
//        ips114_set_color(RGB565_YELLOW, RGB565_BLACK);
//        ips114_show_string(0,5,"Zhangai:");
//        ips114_set_color(RGB565_WHITE, RGB565_BLACK);
//        Value_show(0,6,"Lof",buff,L_Obstacle_Flag);
//        ips114_show_string(0,7,"Rof:");
//        ips114_show_int(25,7,R_Obstacle_Flag,1);
//        Value_show(60,6,"TAO",buff,Turn_avoid_once);
//        ips114_show_string(60,6,"TD:");
//        ips114_show_float(90,6,TOF_Dis,1,2);
//        Value_show(60,7,"LL:",buff,L_Line_Dev);
//        Value_show(120,6,"RL:",buff,R_Line_Dev);
//        Value_show(170,7,"OM:",buff,Obstacle_Mid );
//    }



}

void showline(int i,int line_w,unsigned char col)
{
    int lt,rt;
    lt=line_w-1;
    rt=line_w+1;
    if(lt<GRAY_WS)lt=GRAY_WS;
    else if(lt>GRAY_WE-1)lt=GRAY_WE-1;
    if(rt<GRAY_WS)rt=GRAY_WS;
    else if(rt>GRAY_WE-1)rt=GRAY_WE-1;
    if(line_w<GRAY_WS)line_w=GRAY_WS;
    else if(line_w>GRAY_WE-1)line_w=GRAY_WE-1;
    processImage[i][line_w]=col;
    processImage[i][lt]=WROAD;
    processImage[i][rt]=WROAD;
}

char imgDisplayMode=0;
void ProcessImage_Display(unsigned char startXray,unsigned char startYray)
{
    int i,j;
    unsigned short color[256];

    color[2]=0x03E0;         //深绿
    color[3]=0x03EF;         //深青
    color[4]=0x7800;         //深红
    color[5]=0x780F;         //紫
    color[6]=0x7BE0;         //橄榄绿
    color[7]=0xC618;         //灰白
    color[8]=0x7BEF;         //深灰
    color[9]=0x001F;         //蓝色
    color[10]=0x07E0;        //绿
    color[11]=0x07FF;        //青
    color[12]=0xF800;        //红
    color[13]=0xF81F;        //品红
    color[14]=0xFFE0;        //黄
    color[15]=0x0000;        //黑
    color[16]=0xffff;        //白

    color[WROAD]=0xffff;
    color[BKOUT]=0x0000;
    color[EDGEP]=0x7BE0;

    switch(3)
    {
    case 3:
        //显示控制行
        for(j=GRAY_WS;j<GRAY_WE;j++)
        {
            processImage[ControlLine][j]=14;
        }
        for(j=GRAY_WS;j<GRAY_WE;j+=4)
        {
            processImage[50][j]=8;
            processImage[40][j]=8;
            processImage[30][j]=8;
            processImage[20][j]=8;
            processImage[10][j]=8;
        }
        //显示找到的左线右线
        for(i=58;i>=GRAY_HS;i--)
        {
                showline(i,left[i],12);//红左
                showline(i,right[i],9);//蓝右
        }

        //显示补出来的中线
        for(i=58;i>=GRAY_HS;i--)
        {
            showline(i,mid[i],5);//紫色中线
        }

    break;
    }

    IPS114_CS(0);

    ips114_set_region(startXray, startYray, startXray - 1 + GRAY_WE-1, startYray - 1 + 58);
    for(i = GRAY_HS; i < GRAY_HE; i++)
    {
        for(j=1;j<GRAY_WE;j++)
        {
            unsigned short temp=(color[processImage[i][j]]);
            ips114_write_16bit_data (temp);
        }
    }
    return;

}



