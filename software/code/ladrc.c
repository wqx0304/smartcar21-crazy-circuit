/*
 * ladrc.c
 *
 *  Created on: 2023年9月30日
 *      Author: yangzhuo
 */

#include "LADRC.h"
LADRC_NUM   LeftMotor_LADRC;    //系统需要整定的参数
LADRC_NUM   RightMotor_LADRC;    //系统需要整定的参数
LADRC_NUM   Motor_LADRC;


/**
   *@Brief default 参数表
   *@Brief 根据经验 ts在0.2~0.3之间 Wo与Wc选定后从小到大整定b0
   *@Date@WangShun 2022-05-28 2022-07-03补充
---------------------------------------------------
              LADRC default参数表
---------------------------------------------------
---------------------------------------------------
    ts  |   h   |   r   |   wc   |   w0  |  b0
---------------------------------------------------
    0.1 |   h   |   r   |  100   |  400  |  b0
---------------------------------------------------
   0.157|   h   |   r   |   64   |  224~255  |  b0
---------------------------------------------------
   0.158|   h   |   r   |   63   |  253  |  b0
---------------------------------------------------
   0.159|   h   |   r   |   63   |  252  |  b0
---------------------------------------------------
    0.16|   h   |   r   |   63   |  250  |  b0
---------------------------------------------------
    0.17|   h   |   r   |   59   |  235  |  b0
---------------------------------------------------
    0.18|   h   |   r   |   56   |  222  |  b0
---------------------------------------------------
    0.2 |   h   |   r   |   50   |  200  |  b0
---------------------------------------------------
    0.21|   h   |   r   |   48   |  190  |  b0
---------------------------------------------------
    0.22|   h   |   r   |   45   |  182  |  b0
---------------------------------------------------
    0.23|   h   |   r   |   43   |  174  |  b0
---------------------------------------------------
    0.24|   h   |   r   |   42   |  167  |  b0
---------------------------------------------------
    0.25|   h   |   r   |   40   |  160  |  b0
---------------------------------------------------
    0.26|   h   |   r   |   38   |  154  |  b0
---------------------------------------------------
    0.27|   h   |   r   |   37   |  148 |   b0
---------------------------------------------------
    0.28|   h   |   r   |   36   |  144  |  b0
---------------------------------------------------
    0.29|   h   |   r   |   34   |  138  |  b0
---------------------------------------------------
    0.3 |   h   |   r   |   33   |  133  |  b0
---------------------------------------------------
    0.4 |   h   |   r   |   25   |  100  |  b0
---------------------------------------------------
    0.5 |   h   |   r   |   20   |   80  |  b0
---------------------------------------------------
---------------------------------------------------
*/
//参数区，这11个就是需要用户整定的参数
/****************TD**********/

//左轮
float r_LADRC   = 100,//快速跟踪因子
      h_LADRC   = 0.002;//滤波因子,系统调用步长
float b0_LADRC  = 250,//系统系数
      wc_LADRC  = 50,//delta为fal（e，alpha，delta）函数的线性区间宽度
      w0_LADRC  = 200;//扩张状态观测器反馈增益1
//右轮
float r_LADRC_R   = 100,//快速跟踪因子
      h_LADRC_R   = 0.002;//滤波因子,系统调用步长
float b0_LADRC_R  = 250,//系统系数
      wc_LADRC_R  = 50,//delta为fal（e，alpha，delta）函数的线性区间宽度
      w0_LADRC_R  = 200;//扩张状态观测器反馈增益1

/**
    r:类似于kp，r越大跟踪速度越快

    h:滤波因子，可取采样周期

    b0：从较小开始往上整定，知道控制效果稳定

    观测器带宽w0：决定了观测器的跟踪速度，w0越大，观测器估计精度越高，抗干扰能力越强，瞬态响应速度加快，但是w0过大，会引入高频噪声，系统不稳定。w0参数应该考虑估计性能和噪声容许量。

    控制器带宽wc：决定了控制器的响应速度，wc越大，系统响应速度越快，但是wc过大会导致系统超调甚至不稳定。过大会引入更多噪声，所以满足控制性能时，应选择较小的wc。

    扰动补偿b0：表示控制对象的特性，可以由阶跃对象的初始加速度导出，b0越大，抗干扰能力越弱，为了使系统保持稳定，b0不能过大也不能过小。

    w0和wc的关系：近似有w0=（2~10）wc或w0=（3~5）wc一般取w0=4wc

    LADRC参数整定方法
    1.设置一个较小的b0，使系统运行，逐渐增大b0，直到控制效果相对稳定。

    2.设置较小的wc，较大的w0。

    2.逐渐增大wc，期间如果系统不稳定，观察系统是否发生抖动，则重新增大b0。

*/


 /**
  * 函数说明 LADRC初始参考值
  *         WangShun于2022-07-03创建
  */
const float LADRC_Unit[5][5]=
{
    {0.005,20,100,400,0.5},
    {0.001,20,33,133,8},
    {0.005,100,20,80,0.5},
    {0.005,100,14,57,0.5},
    {0.005,100,50,10,1}
};
float speed_err;
float speed_change=0;
/**
  * 函数说明：LADRC初始化
  *         WangShun于2022-07-03创建
  */
void LADRC_Init(LADRC_NUM *LADRC_TYPE1,LADRC_NUM *LADRC_TYPE2)
{
    LADRC_TYPE1->h= h_LADRC; //定时时间及时间步长
    LADRC_TYPE1->r =r_LADRC; //跟踪速度参数
    LADRC_TYPE1->wc=wc_LADRC; //观测器带宽
    LADRC_TYPE1->w0=w0_LADRC; //状态误差反馈率带宽
    LADRC_TYPE1->b0=b0_LADRC; //系统参数

    LADRC_TYPE2->h= h_LADRC_R; //定时时间及时间步长
    LADRC_TYPE2->r =r_LADRC_R; //跟踪速度参数
    LADRC_TYPE2->wc=wc_LADRC_R; //观测器带宽
    LADRC_TYPE2->w0=w0_LADRC_R; //状态误差反馈率带宽
    LADRC_TYPE2->b0=b0_LADRC_R; //系统参数
}
/**
  * 函数说明：LADRC缺省
  *         WangShun于2022-07-03创建
  */
void LADRC_REST(LADRC_NUM *LADRC_TYPE1)
{
    LADRC_TYPE1->z1= 0; //定时时间及时间步长
    LADRC_TYPE1->z2 =0; //跟踪速度参数
    LADRC_TYPE1->z3=0; //观测器带宽

}
/**
  * 函数名：void ADRC_TD(LADRC_NUM *LADRC_TYPE1,float Expect)
  * 函数说明：LADRC跟踪微分部分
  * @param[in]  入口参数，期望值Expect(v0)输出值v1,v2
  * @par 修改日志
  *         WangShun于2022-05-28创建
  */
void LADRC_TD(LADRC_NUM *LADRC_TYPE1,float Expect)
{
    float fh= -LADRC_TYPE1->r*LADRC_TYPE1->r*(LADRC_TYPE1->v1-Expect)-2*LADRC_TYPE1->r*LADRC_TYPE1->v2;
    LADRC_TYPE1->v1+=LADRC_TYPE1->v2*LADRC_TYPE1->h;
    LADRC_TYPE1->v2+=fh*LADRC_TYPE1->h;
}
/**
  * 函数名：LADRC_ESO(LADRC_NUM *LADRC_TYPE1,float FeedBack)
  * 函数说明：LADRC线性状态观测器
  * @param[in]
  * @par 修改日志
  *         WangShun于2022-07-03创建
  */
void LADRC_ESO(LADRC_NUM *LADRC_TYPE1,float FeedBack)
{
    float Beita_01=3*LADRC_TYPE1->w0;
    float Beita_02=3*LADRC_TYPE1->w0*LADRC_TYPE1->w0;
    float Beita_03=LADRC_TYPE1->w0*LADRC_TYPE1->w0*LADRC_TYPE1->w0;

    float e= LADRC_TYPE1->z1-FeedBack;
    LADRC_TYPE1->z1+= (LADRC_TYPE1->z2 - Beita_01*e)*LADRC_TYPE1->h;
    LADRC_TYPE1->z2+= (LADRC_TYPE1->z3 - Beita_02*e + LADRC_TYPE1->b0*LADRC_TYPE1->u)*LADRC_TYPE1->h;
    LADRC_TYPE1->z3+=-Beita_03*e*LADRC_TYPE1->h;
}
float decelerate_max = 10000;
float increase_max = 9800;
/**
   *@Brief  LADRC_LSEF
   *@Date   线性控制率
            WangShun于2022-07-03创建
   */
void LADRC_LF(LADRC_NUM *LADRC_TYPE1)
{
    float Kp=LADRC_TYPE1->wc*LADRC_TYPE1->wc;
    float Kd=2*LADRC_TYPE1->wc;
    /**
       *@Brief  按自抗扰入门书上kd = 2wc
       *@Before Kd=3*LADRC_TYPE1->wc;
       *@Now    Kd=2*LADRC_TYPE1->wc;
       *@WangShun  2022-04-27  注释
       */
    float e1=LADRC_TYPE1->v1-LADRC_TYPE1->z1;
    float e2=LADRC_TYPE1->v2-LADRC_TYPE1->z2;
    float u0=Kp*e1+Kd*e2;
    LADRC_TYPE1->u=(u0-LADRC_TYPE1->z3)/LADRC_TYPE1->b0+speed_change;
    if(LADRC_TYPE1->u>increase_max)
        LADRC_TYPE1->u=increase_max;
    else if(LADRC_TYPE1->u<-decelerate_max)
        LADRC_TYPE1->u=-decelerate_max;
}
/**
  * LADRC控制函数 .
  * 将其置于任务循环中即可
  * @par 其它
  * @par 修改日志
  * @WangShun  2022-07-03  注释
  */
void LADRC_Loop(LADRC_NUM *LADRC_TYPE1,float Expect,float RealTimeOut)
{
    float  Expect_Value = Expect;
    float  Measure = RealTimeOut;
//    speed_err=RealTimeOut-Expect;
//    if(speed_err>16)   speed_change=-1000;
//    //    else if(speed_err<-20)  speed_change=8000;
//      else speed_change=0;
    LADRC_TD(LADRC_TYPE1,Expect_Value);
    LADRC_ESO(LADRC_TYPE1,Measure);
    LADRC_LF(LADRC_TYPE1);
}




