#include "task.h"
#include "UI.h"
#include "key.h"
#include "processing.h"
#include "motor.h"
#include "voltage.h"
#include "Wireless.h"
#include "grayimagecontour.h"
#include <thread.h>
#include "kernel.h"
#include "ladrc.h"
#include "valuecontrol.h"
#include "zf_common_headfile.h"
#include "zf_driver_pit.h"
#include "zf_device_ips114.h"
#include "zf_device_mt9v03x.h"
#include "zf_driver_timer.h"
#include "zf_common_font.h"
#include "wifi.h"
#include "Beep.h"
#include "Brushless.h"
#include "filter.h"
#include "zf_device_imu660rc.h"

extern vuint8    mt9v03x_finish_flag;

extern Thread_s Cpu0sys;
extern Thread_s Cpu1sys;
extern Thread_s Cpu0sysIntrrupt_ms;//当前CPU0中断根节点
extern Thread_s Cpu1sysIntrrupt_ms;//当前CPU1中断根节点

extern LADRC_NUM   LeftMotor_LADRC;    //系统需要整定的参数
extern LADRC_NUM   RightMotor_LADRC;    //系统需要整定的参数


IfxCpu_mutexLock mutexCpu0InitIsOk = 1; /** CPU0 初始化完成标志位  */

Thread_s CarInit = {.cycle_ms = 0, .lastRun_ms = 0, .task = Task_Car_Init};
Thread_s CarConfig = {.cycle_ms = 0, .lastRun_ms = 0, .task = Task_Config};
Thread_s CarRun={.cycle_ms=0,.lastRun_ms=0,.task=Task_CarRun};
Thread_s CarImageProcess = {.cycle_ms =8, .lastRun_ms = 0, .task = Task_ImageProcess};

extern Thread_s CarKeyScan;
extern Thread_s CarRunPID;
extern Thread_s CarAnglePID;
extern Thread_s Get_Angle_Examine;
//extern Thread_s CarSteerPID;
extern Thread_s flagif;
extern Thread_s CarCameraFPS;
//extern Thread_s Get_TOF;
//extern Thread_s CarWay;
extern Thread_s CarBrushless;
extern Thread_s CarBrushlessExamine;
//extern Thread_s Get_Current;
extern Thread_s VOFASEND;
//extern _Bool Runing_ISP_ON ;

extern unsigned char processImage[60][93];

//extern Thread_s Get_Angle_Examine;

extern unsigned char keyFlag;
extern int FPSbuff;
extern void Voltage_Init(void);

void Cpu0starttask(void)//cup0只执行车的初始化
{
    Create_Thread(&CarInit,&Cpu0sys);
    Create_Thread(&CarCameraFPS,&Cpu0sysIntrrupt_ms);
//    Create_Thread(&CarKeyScan,&Cpu0sys);
//    Create_Thread(&Get_Current,&Cpu1sysIntrrupt_ms);

}
void Cpu1starttask(void)//cup1执行按键扫描和且进入ui循环，退出循环，且删线程然后跑车
{

    Create_Thread(&CarConfig,&Cpu1sys);
//    Create_Thread(&CarKeyScan,&Cpu1sys);
    Create_Thread(&CarKeyScan,&Cpu1sysIntrrupt_ms);
//    Create_Thread(&CarBrushless,&Cpu0sysIntrrupt_ms);
}

void  Task_Car_Init(void)
{
//    wifi_init();
//    pwm_init(ATOM1_CH0_P21_2, 17000,0);
    ips114_set_dir(IPS114_PORTAIT);
    ips114_set_color(RGB565_WHITE, RGB565_BLACK);
    ips114_init();
//    ips114_set_font(IPS114_8X16_FONT);
    Motor_Init();
//    EC11_Init(0);
    Voltage_Init();
//    wifi_init();//没联上则屏幕不会亮
//    Clear_data();
//    Current_ADC_Init();
    geteeprom();
    Key_Init();
   Beep_Init();//蜂鸣器初始化
//    Beep(1);
     vofa_init();//初始化上位机无线串口
     mt9v03x_init();//初始化摄像头
//     imu660ra_init();//初始化陀螺仪
     imu660rc_init(IMU660RC_QUARTERNION_120HZ);
    Brushless_Drive_Init();

    //dl1a_init();

    LADRC_Init(&LeftMotor_LADRC,&RightMotor_LADRC);
//    enableInterrupts();
//    offset_init();

    pit_init(CCU60_CH0, 1000);//初始化CPU0中断
    pit_init(CCU61_CH1, 1000);//初始化CPU1中断

    IfxCpu_releaseMutex(&mutexCpu0InitIsOk); //告诉cpu1已经初始化完成
    Delete_Thread(&CarInit);

}

void Task_Config(void)
{

    Pages_Scheculer();
    Delete_Thread(&CarKeyScan);//执行完后删除线程(不在调参界面不需要按键检测，按键检测是调参界面的子线程)
    Delete_Thread(&CarConfig);//执行完后删除线程

    Create_Thread(&CarRun,&Cpu1sys);//开始跑车车


}
volatile int Start_Delay_ms = 0;
void Task_CarRun(void)
{
    Create_Thread(&CarImageProcess,&Cpu1sys);//开始图像处理线程
    Create_Thread(&CarBrushless,&Cpu0sysIntrrupt_ms);

    Start_Delay_ms = 2000;
    Motor_Init();


    Create_Thread(&CarRunPID,&Cpu1sysIntrrupt_ms);
    Create_Thread(&CarAnglePID,&Cpu1sysIntrrupt_ms);
    Create_Thread(&flagif,&Cpu0sysIntrrupt_ms);//蜂鸣器

//    Create_Thread(&CarWay,&Cpu0sysIntrrupt_ms);//
//    Create_Thread(&Get_Angle_Examine,&Cpu0sysIntrrupt_ms);
 //   Create_Thread(&CarCameraFPS,&Cpu0sysIntrrupt_ms);

    Create_Thread(&VOFASEND,&Cpu0sysIntrrupt_ms);

//    Create_Thread(&Get_TOF,&Cpu0sysIntrrupt_ms);
    Delete_Thread(&CarRun);
}


void Task_ImageProcess(void)
{

    while(mt9v03x_finish_flag!=1);

     sobel_getImage();//sobel优化二值化
     ImageProcess_Main();//摄像头图像处理
     FPSbuff++;//计算帧率


//     sendimg_binary_CHK(processImage, 93, 60,0,50);
     mt9v03x_finish_flag=0;

}

void Task_Look_Image(void)
{

//    sobel_getImage();//sobel优化二值化
//    ImageProcess_Main();//摄像头图像处理
//    image_sent();
    while(mt9v03x_finish_flag!=1);
    FPSbuff++;//计算帧率

    sobel_getImage();//sobel优化二值化
    ImageProcess_Main();//摄像头图像处理
//    image_sent();
    ProcessImage_Display(70,20);
    ProcessImage_Values();


    mt9v03x_finish_flag=0;

}

//void Task_Image_Transmission(void)
//{
//    while(mt9v03x_finish_flag!=1);
//    FPSbuff++;//计算帧率
//    sobel_getImage();//sobel优化二值化
//    ImageProcess_Main();//摄像头图像处理
//
//    ProcessImage_Display_SWJ();
//    ProcessImage_Values_SWJ();
//
//    sendimg_binary_CHK(processImage, 93, 60,0,50);
//
//    mt9v03x_finish_flag=0;
//
//
//}
