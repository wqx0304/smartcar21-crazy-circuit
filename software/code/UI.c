#include "zf_common_headfile.h"
#include "key.h"
#include "task.h"
#include "zf_device_ips114.h"
#include "stdio.h"
#include "ui.h"
#include "valuecontrol.h"
#include "kernel.h"
#include "voltage.h"
#include "thread.h"
#include "Wireless.h"
#include "zf_device_imu660rc.h"

extern Thread_s Cpu1sysIntrrupt_ms;//当前CPU1中断根节点
extern Thread_s Cpu0sysIntrrupt_ms;//当前CPU0中断根节点
extern Thread_s Get_Angle_Examine;
extern Thread_s CarMotorExamine;
extern Thread_s CarBrushlessExamine;
extern Thread_s CarBrushless;
extern Thread_s CarMotorPID;
extern Thread_s Car_Turn_PID;
extern Thread_s VofaParseThread;
extern Thread_s flagif;
//extern Thread_s CarCameraFPS;
extern Thread_s CarImageProcess;
extern Thread_s VOFASEND;
extern Thread_s Cpu1sys;
extern Thread_s Cpu0sys;

extern float canshu;

extern unsigned char keyFlag;
extern unsigned char KeyBuffer;
extern float Voltage;
int DebugPWM=0;
int DebugTurning;
int DebugSteering;

extern int Binarization_threshold_Min;
extern int Binarization_threshold_Max;

extern float Roll,Pitch,Yaw;
extern int Measure_Speedr;
extern int Measure_Speedz;
extern int32 Turn_pwm;
extern int Motor_Pwm;

extern float get_gyro_z;

extern int speedMin;
extern int speedMax;
extern int speedADD;
extern int speedDown;
extern int Speed_Control;
extern int show_image_number;

extern float speedP;
extern float speedI;
extern float speedD;

extern float speedPz;
extern float speedIz;
extern float speedDz;

extern float speedPr;
extern float speedIr;
extern float speedDr;

extern float AngleP;
extern float AngleP2;
extern float AngleI;
extern float AngleD;

extern float r_LADRC,//快速跟踪因子
       h_LADRC;//滤波因子,系统调用步长
extern float b0_LADRC,//系统系数
       wc_LADRC,//delta为fal（e，alpha，delta）函数的线性区间宽度
       w0_LADRC;//扩张状态观测器反馈增益1

extern float r_LADRC_R,//快速跟踪因子
       h_LADRC_R;//滤波因子,系统调用步长
extern float b0_LADRC_R,//系统系数
       wc_LADRC_R,//delta为fal（e，alpha，delta）函数的线性区间宽度
       w0_LADRC_R;//扩张状态观测器反馈增益1


extern int Left_Pwm;
extern int Right_Pwm;

extern int   Get_gyro_z;
extern int eer_data;
int row_number,add_row = 0;

_Bool PID_CC_Turn_ON = 0;
_Bool Fuzzy_Turn_ON = 0;


extern int Nearline_Control;
extern int Farline_Control;//远近控制行

extern float Err_k_C ;
extern float Err_k_I ;

#define CURTYPE0 "*"
#define CURTYPE1 ">"
#define MSG6 ips114_show_string
#define WAIT while(KeyBuffer!=0)
#define UPL(col,val,MIN,MAX);   val-=(val)>(MIN)?1:1*((MIN)-(MAX));
#define DOWNL(col,val,MIN,MAX) ;(val)+=(val)<(MAX)?1:(MIN)-(MAX);

static uint32 lasttime=0;//配合按键长按使用

#define CLSR ips114_clear()




typedef struct{
    char str[16];
    void (*fun)(void);//该条信息链接到的位置，要去往的下一个界面，或者功能
    void* val;//需要改变的变量
    char format[6];
    datatype type;
    Data step;//改变时的变量的幅值
    Data max;
    Data min;
    void* next;//下一级页面
    unsigned short word;//字顔色
    unsigned short back;//背景顔色
}tftmsg_s;//每个页面的数据库

typedef struct{
    unsigned char size;
    unsigned char activeline;
    unsigned char maxline;
    unsigned char minline;
    unsigned char isClearScreen;
    tftmsg_s *linemsg;
    void (*displayway)(uint16 x, uint16 y,const char dat[]);
    unsigned char row;//列
}page_s;//页面，一个页面只支持一种文资渲染方式

volatile page_s *currentpage;

char isUIContine=1;

void ui_nothing(void)
{//占位用的，防止函数指针是野指针
    CLSR;
    return;
}
void ui_return(void)
{
    isUIContine=0;
}

void ui_Parameters(void);
void ui_nothing(void);
void ui_TurnExamine(void);
void ui_MotorExamine(void);
void ui_BrushlessExamine(void);
void ui_image_display(void);
void ui_changePage(void);
//void ui_Current_Motor_Examine(void);
void ui_MotorDebug(void);
void ui_TurnDebug(void);
void ui_VofaTune(void);
void ui_Brushlessrun(void);


page_s MainPage;
page_s ConfigPage;
page_s ExaminePage;
page_s DebugPage;
page_s configChooseTurnPage;
page_s configMotorPage;
page_s configControlPage;
page_s configSettingPage;
page_s configSettingPage;
page_s configTurn_PID_Cascade_Control_Page;
page_s configMotoLADRCPage;
page_s configMotorPIDPage;
page_s configMOTORControlPage;
page_s configPROCESSSControlPage;
page_s configTurnSettingPage;
page_s configSystemSettingPage;
page_s configElementSettingPage;


//******************主界面******************//
tftmsg_s MainPageData[]={
    {"    Main    ",ui_nothing},
    {"Run         ",ui_return},
    {"Start       ",ui_Brushlessrun},
    {"Config      ",ui_changePage,.next=&ConfigPage},
    {"Camera      ",ui_image_display},
    {"Examine     ",ui_changePage,.next=&ExaminePage},
    {"Debug       ",ui_changePage,.next=&DebugPage},
//    {"Img_Tra       ",ui_Image_Transmission},

    {"Read        ",geteeprom},
    {"Write       ",writeeeprom},
    {"Write_data  ",writeeeprom_data},

};

page_s MainPage={
    .size=sizeof(MainPageData)/sizeof(tftmsg_s),      //18.9  19.55
    .activeline=1,
    .maxline=sizeof(MainPageData)/sizeof(tftmsg_s)-1,
    .minline=1,
    .displayway=MSG6,
    .isClearScreen=1,
    .linemsg=MainPageData,
    .row=12,
};
///****************config******************///
tftmsg_s ConfigPageData[]={
    {"      Config",ui_nothing},
    {"Turn        ",ui_changePage,.next=&configChooseTurnPage},
    {"Motor       ",ui_changePage,.next=&configMotorPage},
    {"Control     ",ui_changePage,.next=&configControlPage},
    {"Setting     ",ui_changePage,.next=&configSettingPage},
    {"return      ",ui_changePage,.next=&MainPage},
};
page_s ConfigPage={
    .size=sizeof(ConfigPageData)/sizeof(tftmsg_s),
    .activeline=1,
    .maxline=sizeof(ConfigPageData)/sizeof(tftmsg_s)-1,
    .minline=1,
    .displayway=MSG6,
    .isClearScreen=1,
    .linemsg=ConfigPageData,
    .row=12,
};
////****************turn******************////
tftmsg_s configChooseTurnPageData[]={
    {"    Turn    ",ui_nothing},
    {"CamTurn     ",ui_changePage,.next=&configTurn_PID_Cascade_Control_Page},
    {"return      ",ui_changePage,.next=&ConfigPage},
};

page_s configChooseTurnPage={
    .size=sizeof(configChooseTurnPageData)/sizeof(tftmsg_s),
    .activeline=1,//此处的位置必须是最后一个
    .maxline=sizeof(configChooseTurnPageData)/sizeof(tftmsg_s)-1,
    .minline=1,
    .displayway=MSG6,
    .isClearScreen=1,
    .linemsg=configChooseTurnPageData,
    .row=12,
};

tftmsg_s configTurn_PID_Cascade_Control_PageData[]={
    {" PID_Turn_CC",ui_nothing},
    {"P_a         ",ui_Parameters,&AngleP,"%5.2f",data_f,.step.f=0.01f},
    {"P2_a         ",ui_Parameters,&AngleP2,"%5.2f",data_f,.step.f=0.01f},
    {"I_a         ",ui_Parameters,&AngleI,"%5.2f",data_f,.step.f=0.01f},
    {"D_a         ",ui_Parameters,&AngleD,"%5.2f",data_f,.step.f=0.01f},
    {"return      ",ui_changePage,.next=&configChooseTurnPage},
};
page_s configTurn_PID_Cascade_Control_Page={
    .size=sizeof(configTurn_PID_Cascade_Control_PageData)/sizeof(tftmsg_s),
    .activeline=6,//此处的位置必须是最后一个
    .maxline=sizeof(configTurn_PID_Cascade_Control_PageData)/sizeof(tftmsg_s)-1,
    .minline=1,
    .displayway=MSG6,
    .isClearScreen=1,
    .linemsg=configTurn_PID_Cascade_Control_PageData,
    .row=12,
};
////****************motor******************////
tftmsg_s configMotorPageData[]={
    {"     Motor",ui_nothing},
    {"LADRC        ",ui_changePage,.next=&configMotoLADRCPage},
    {"PID       ",ui_changePage,.next=&configMotorPIDPage},
    {"return      ",ui_changePage,.next=&ConfigPage},
};
page_s configMotorPage={
    .size=sizeof(configMotorPageData)/sizeof(tftmsg_s),
    .activeline=1,
    .maxline=sizeof(configMotorPageData)/sizeof(tftmsg_s)-1,
    .minline=1,
    .displayway=MSG6,
    .isClearScreen=1,
    .linemsg=configMotorPageData,
    .row=12,
};

tftmsg_s configMotorLADRCPageData[]={
    {" LADRC_Motor",ui_nothing},
    {"r           ",ui_Parameters,&r_LADRC,"%5.2f",data_f,.step.f=1.0f},
    {"h           ",ui_Parameters,&h_LADRC,"%1.4f",data_f,.step.f=0.001f},
    {"b0          ",ui_Parameters,&b0_LADRC,"%5.2f",data_f,.step.f=1.0f},
    {"wc          ",ui_Parameters,&wc_LADRC,"%5.2f",data_f,.step.f=1.0f},
    {"w0          ",ui_Parameters,&w0_LADRC,"%5.2f",data_f,.step.f=1.0f},
    {"r_R           ",ui_Parameters,&r_LADRC_R,"%5.2f",data_f,.step.f=1.0f},
    {"h_R           ",ui_Parameters,&h_LADRC_R,"%1.4f",data_f,.step.f=0.001f},
    {"b0_R         ",ui_Parameters,&b0_LADRC_R,"%5.2f",data_f,.step.f=1.0f},
    {"wc_R          ",ui_Parameters,&wc_LADRC_R,"%5.2f",data_f,.step.f=1.0f},
    {"w0_R          ",ui_Parameters,&w0_LADRC_R,"%5.2f",data_f,.step.f=1.0f},
    {"return      ",ui_changePage,.next=&configMotorPage},
};
page_s configMotoLADRCPage={
    .size=sizeof(configMotorLADRCPageData)/sizeof(tftmsg_s),
    .activeline=1,
    .maxline=sizeof(configMotorLADRCPageData)/sizeof(tftmsg_s)-1,
    .minline=1,
    .displayway=MSG6,
    .isClearScreen=1,
    .linemsg=configMotorLADRCPageData,
    .row=12,
};

tftmsg_s configMotorPIDPageData[]={
    {"   PID_Motor",ui_nothing},
    {"P          ",ui_Parameters,&speedP,"%5.2f",data_f,.step.f=0.01f},
    {"I          ",ui_Parameters,&speedI,"%5.2f",data_f,.step.f=0.01f},
    {"D          ",ui_Parameters,&speedD,"%5.2f",data_f,.step.f=0.01f},
    {"Pz         ",ui_Parameters,&speedPz,"%5.2f",data_f,.step.f=0.01f},
    {"Iz         ",ui_Parameters,&speedIz,"%5.2f",data_f,.step.f=0.01f},
    {"Dz         ",ui_Parameters,&speedDz,"%5.2f",data_f,.step.f=0.01f},
    {"Pr         ",ui_Parameters,&speedPr,"%5.2f",data_f,.step.f=0.01f},
    {"Ir         ",ui_Parameters,&speedIr,"%5.2f",data_f,.step.f=0.01f},
    {"Dr         ",ui_Parameters,&speedDr,"%5.2f",data_f,.step.f=0.01f},
    {"return      ",ui_changePage,.next=&ConfigPage},
};
page_s configMotorPIDPage={
    .size=sizeof(configMotorPIDPageData)/sizeof(tftmsg_s),
    .activeline=1,
    .maxline=sizeof(configMotorPIDPageData)/sizeof(tftmsg_s)-1,
    .minline=1,
    .displayway=MSG6,
    .isClearScreen=1,
    .linemsg=configMotorPIDPageData,
    .row=12,
};
////****************control******************////
tftmsg_s configControlPageDatap[]={
        {"     Control",ui_nothing},
        {"Motor       ",ui_changePage,.next=&configMOTORControlPage},//关于我的最高低速，直道加速和弯道减速
        {"Prosess    ",ui_changePage,.next=&configPROCESSSControlPage},//远近行控制和阈值范围
//        {"Turn        ",ui_changePage,.next=&configTURNControlPage},
        {"return      ",ui_changePage,.next=&ConfigPage},
};

page_s configControlPage={
    .size=sizeof(configControlPageDatap)/sizeof(tftmsg_s),
    .activeline=1,
    .maxline=sizeof(configControlPageDatap)/sizeof(tftmsg_s)-1,
    .minline=1,
    .displayway=MSG6,
    .isClearScreen=1,
    .linemsg=configControlPageDatap,
    .row=12,
};

tftmsg_s configMOTORControlPageDatap[]={
        {"     MOTOR_C",ui_nothing},
        {"Max         ",ui_Parameters,&speedMax,"%5d",data_d,.step.d=1},
        {"Min         ",ui_Parameters,&speedMin,"%5d",data_d,.step.d=1},
        {"SpeedAdd    ",ui_Parameters,&speedADD,"%5d",data_d,.step.d=1},
        {"SpeedDown   ",ui_Parameters,&speedDown,"%5d",data_d,.step.d=1},
        {"Err_k_C     ",ui_Parameters,&Err_k_C,"%1.3f",data_f,.step.f=0.01f},
        {"Err_k_I     ",ui_Parameters,&Err_k_I,"%1.3f",data_f,.step.f=0.01f},
        {"S_Control   ",ui_Parameters,&Speed_Control,"%5d",data_d,.step.d=1},
//        {"K1        ",ui_Parameters,&K1,"%5.2f",data_f,.step.f=0.01f},
//        {"K2        ",ui_Parameters,&K2,"%5.2f",data_f,.step.f=0.01f},
//        {"Brush_v     ",ui_Parameters,&Brush_Speed,"%5d",data_d,.step.d=10},
//        {"Ramp_delay  ",ui_Parameters,&Rampway_delay,"%5d",data_d,.step.d=1},
        {"return      ",ui_changePage,.next=&configControlPage},
};
page_s configMOTORControlPage={
    .size=sizeof(configMOTORControlPageDatap)/sizeof(tftmsg_s),
    .activeline=1,
    .maxline=sizeof(configMOTORControlPageDatap)/sizeof(tftmsg_s)-1,
    .minline=1,
    .displayway=MSG6,
    .isClearScreen=1,
    .linemsg=configMOTORControlPageDatap,
    .row=12,
};

tftmsg_s configPROCESSSControlPageDatap[]={
        {"  PROCESSS-C",ui_nothing},
        {"NearControl ",ui_Parameters,&Nearline_Control,"%5d",data_d,.step.d=1},
        {"FarControl  ",ui_Parameters,&Farline_Control,"%5d",data_d,.step.d=1},
        {"th_min      ",ui_Parameters,&Binarization_threshold_Min,"%5d",data_d,.step.d=1},
        {"th_max      ",ui_Parameters,&Binarization_threshold_Max,"%5d",data_d,.step.d=1},
        {"return      ",ui_changePage,.next=&configControlPage},
};
page_s configPROCESSSControlPage={
    .size=sizeof(configPROCESSSControlPageDatap)/sizeof(tftmsg_s),
    .activeline=1,
    .maxline=sizeof(configPROCESSSControlPageDatap)/sizeof(tftmsg_s)-1,
    .minline=1,
    .displayway=MSG6,
    .isClearScreen=1,
    .linemsg=configPROCESSSControlPageDatap,
    .row=12,
};
////****************setting******************////
tftmsg_s configSettingPageDatap[]={
        {"    Setting",ui_nothing},
        {"TurnSwitch",ui_changePage,.next=&configTurnSettingPage },//转向控制方式
        {"System     ",ui_changePage,.next=&configSystemSettingPage},//run时开启ips和flash页面选择
        {"EleSwitch  ",ui_changePage,.next=&configElementSettingPage},//元素选择
        {"return     ",ui_changePage,.next=&ConfigPage},
};

page_s configSettingPage={
    .size=sizeof(configSettingPageDatap)/sizeof(tftmsg_s),
    .activeline=1,
    .maxline=sizeof(configSettingPageDatap)/sizeof(tftmsg_s)-1,
    .minline=1,
    .displayway=MSG6,
    .isClearScreen=1,
    .linemsg=configSettingPageDatap,
    .row=12,
};

tftmsg_s configTurnSettingPageDatap[]={
        {"  TurnSwitch",ui_nothing},
        {"PID_CC      ",ui_Parameters,&PID_CC_Turn_ON,"%1d",data_bool,.step.d=1},
//        {"Fuzzy_Turn  ",ui_Parameters,&Fuzzy_Turn_ON,"%1d",data_bool,.step.d=1},
        {"return      ",ui_changePage,.next=&configSettingPage},
};

page_s configTurnSettingPage={
    .size=sizeof(configTurnSettingPageDatap)/sizeof(tftmsg_s),
    .activeline=1,
    .maxline=sizeof(configTurnSettingPageDatap)/sizeof(tftmsg_s)-1,
    .minline=1,
    .displayway=MSG6,
    .isClearScreen=1,
    .linemsg=configTurnSettingPageDatap,
    .row=12,
};

tftmsg_s configSystemSettingPageDatap[]={
        {"SystemSwitch",ui_nothing},
        //{"RunIPSShow  ",ui_Parameters,&Runing_ISP_ON,"%1d",data_bool,.step.d=1},
        {"EERData    ",ui_Parameters,&eer_data,"%5d",data_d,.step.d=1},
        {"return      ",ui_changePage,.next=&configSettingPage},
};

tftmsg_s configElementSettingPageDatap[]={
        {"   EleSwitch",ui_nothing},
//        {"RotaryIsland",ui_Parameters,&RotaryIsland_ON,"%1d",data_bool,.step.d=1},
//        {"Garage      ",ui_Parameters,&Garage_ON,"%1d",data_bool,.step.d=1},
//        {"Duandao     ",ui_Parameters,&Duandao_ON,"%1d",data_bool,.step.d=1},
//        {"Zhangai     ",ui_Parameters,&Zhangai_ON,"%1d",data_bool,.step.d=1},
//        {"Rampway     ",ui_Parameters,&Rampway_ON,"%1d",data_bool,.step.d=1},
        {"return      ",ui_changePage,.next=&configSettingPage},
};

page_s configElementSettingPage={
    .size=sizeof(configElementSettingPageDatap)/sizeof(tftmsg_s),
    .activeline=1,
    .maxline=sizeof(configElementSettingPageDatap)/sizeof(tftmsg_s)-1,
    .minline=1,
    .displayway=MSG6,
    .isClearScreen=1,
    .linemsg=configElementSettingPageDatap,
    .row=12,
};
///****************examine******************///
tftmsg_s ExaminePageData[]={
    {"     Examine",ui_nothing},
    {"Turn        ",ui_TurnExamine},//imu
    {"Motor       ",ui_MotorExamine},
    {"Brushless   ",ui_BrushlessExamine},
    {"return      ",ui_changePage,.next=&MainPage},
};
page_s ExaminePage={
    .size=sizeof(ExaminePageData)/sizeof(tftmsg_s),
    .activeline=1,
    .maxline=sizeof(ExaminePageData)/sizeof(tftmsg_s)-1,
    .minline=1,
    .displayway=MSG6,
    .isClearScreen=1,
    .linemsg=ExaminePageData,
    .row=12,
};
///****************debug******************///
tftmsg_s DebugPageDatap[]={
        {"       Debug",ui_nothing},
        {"Motor       ",ui_MotorDebug},
        {"Turn        ",ui_TurnDebug},
        {"Vofa        ",ui_VofaTune},
        {"return      ",ui_changePage,.next=&ConfigPage},
};
page_s DebugPage={
    .size=sizeof(DebugPageDatap)/sizeof(tftmsg_s),
    .activeline=1,
    .maxline=sizeof(DebugPageDatap)/sizeof(tftmsg_s)-1,
    .minline=1,
    .displayway=MSG6,
    .isClearScreen=1,
    .linemsg=DebugPageDatap,
    .row=12,
};

void ui_Brushlessrun(void)
{
    CLSR;
    //Create_Thread(&CarBrushless,&Cpu0sysIntrrupt_ms);
    Create_Thread(&CarImageProcess,&Cpu1sys);
   // Create_Thread(&VOFASEND,&Cpu0sysIntrrupt_ms);
    while(1)
            {
           ips114_show_string(0, 0, "run");
                switch(keyFlag)
                {
                    case(key0short):
                    ui_return();
                    CLSR;
                    keyFlag=0;
                    return;
                    break;


           }

       }
}

void ui_image_display(void)
{
    CLSR;
//         imu660ra_init();
//    imu660rc_init(IMU660RC_QUARTERNION_120HZ);
        Create_Thread(&flagif,&Cpu1sysIntrrupt_ms);
//        Create_Thread(&Get_TOF,&Cpu0sysIntrrupt_ms);//测距
        Create_Thread(&Get_Angle_Examine,&Cpu0sysIntrrupt_ms);

        while(1)
         {

             switch(keyFlag)
             {
                 case(key2short):
     //                 Garage_ON = 0;
                      Task_Look_Image();
     //                 WAIT;
                      keyFlag=0;
                      if(keyFlag==key1short)
                           {
                             show_image_number++;
                             if(show_image_number>4)
                             {
                                 show_image_number = 0;
                             }
     //                        WAIT;
                             keyFlag=0;
                             CLSR;
                            }
                      break;
                 case(key2long):
                       while(1)
                       {
     //                      Garage_ON = 0;
                           Task_Look_Image();
                           if(keyFlag==key2short)
                           break;
                           if(keyFlag==key1short)
                                {
                                show_image_number++;
                                if(show_image_number>4)
                                {
                                    show_image_number = 0;
                                }
     //                             WAIT;
                                  keyFlag=0;
                                  CLSR;
                                 }

                       }
                 keyFlag=0;
                 break;

                 case(key0long):
                      CLSR;
                      keyFlag=0;
                      return;
                      break;


             }

         }

}

void ui_TurnExamine(void)
{
    CLSR;
          char buff[60];
//          imu660ra_init();//初始化陀螺仪
//
//          Get_Angle();
          Create_Thread(&Get_Angle_Examine,&Cpu0sysIntrrupt_ms);
          while(1)
          {
//              Get_Angle();
              sprintf(buff,"%5d",Get_gyro_z);
              MSG6(2,0,buff);
              sprintf(buff,"%2.3f",Roll);
              MSG6(2,16,buff);
              sprintf(buff,"%2.3f",Yaw);
              MSG6(2,32,buff);

              switch(keyFlag)
                      {

                          case key2short:
                              WAIT;
                              keyFlag=0;
                              break;
                          case key1short:
                              WAIT;
                              keyFlag=0;
                              break;
                          case key0short:
                              WAIT;
                              keyFlag=0;
                              return;
                      }
          }

}

void ui_MotorExamine(void)
{

        CLSR;
              char buff[60];
              pwm_init(ATOM0_CH4_P02_4, 17000,0);
              gpio_init(P02_6, GPO, 1, GPO_PUSH_PULL);
              pwm_init(ATOM0_CH7_P02_7, 17000,0);
              gpio_init(P02_5, GPO, 1, GPO_PUSH_PULL);
              encoder_dir_init(TIM4_ENCODER, TIM4_ENCODER_CH1_P02_8, TIM4_ENCODER_CH2_P00_9);
              encoder_dir_init(TIM6_ENCODER, TIM6_ENCODER_CH1_P20_3, TIM6_ENCODER_CH2_P20_0);
              Create_Thread(&CarMotorExamine,&Cpu0sysIntrrupt_ms);
              while(1)
            {
                  sprintf(buff,"%5d",Measure_Speedz);
                  MSG6(2,0,buff);
                  sprintf(buff,"%5d",Measure_Speedr);
                  MSG6(2,16,buff);
                  sprintf(buff,"%5d",DebugPWM);
                  MSG6(2,32,buff);
                  switch(keyFlag)
                          {

                              case key2short:
                                  DebugPWM+=200;
                                  WAIT;
                                  keyFlag=0;
                                  break;
                              case key1short:
                                  DebugPWM-=200;
                                  WAIT;
                                  keyFlag=0;
                                  break;
                              case key0short:
                                  WAIT;
                                  keyFlag=0;
                                  return;
                          }
            }

    }

void ui_BrushlessExamine(void)
{

        CLSR;
              char buff[60];
              pwm_init(ATOM1_CH0_P21_2, 100,0);
              Create_Thread(&CarBrushlessExamine,&Cpu0sysIntrrupt_ms);
              while(1)
            {

                  sprintf(buff,"%5d",3000);
                  MSG6(2,32,buff);
                  switch(keyFlag)
                          {

//                              case key2short:
//                                  DebugPWM+=200;
//                                  WAIT;
//                                  keyFlag=0;
//                                  break;
//                              case key1short:
//                                  DebugPWM-=200;
//                                  WAIT;
//                                  keyFlag=0;
//                                  break;
                              case key0short:
                                  WAIT;
                                  keyFlag=0;
                                  return;
                          }
            }

    }


int DebugMotoring=0;
extern int Target_Left;
extern int Target_Right;
void ui_MotorDebug()
{

        CLSR;
              char buff[60];
              pwm_init(ATOM0_CH4_P02_4, 17000,0);
              gpio_init(P02_6, GPO, 1, GPO_PUSH_PULL);
              pwm_init(ATOM0_CH7_P02_7, 17000,0);
              gpio_init(P02_5, GPO, 1, GPO_PUSH_PULL);
              encoder_dir_init(TIM4_ENCODER, TIM4_ENCODER_CH1_P02_8, TIM4_ENCODER_CH2_P00_9);
              encoder_dir_init(TIM6_ENCODER, TIM6_ENCODER_CH1_P20_3, TIM6_ENCODER_CH2_P20_0);
              Create_Thread(&CarMotorPID,&Cpu1sysIntrrupt_ms);
              while(1)
            {
                  sprintf(buff,"%5d",Measure_Speedz);
                  MSG6(2,0,buff);
                  sprintf(buff,"%5d",Measure_Speedr);
                  MSG6(2,16,buff);
                  sprintf(buff,"%5d",DebugMotoring);
                  MSG6(2,32,buff);

//                  sprintf(buff,"%5d",Motor_Pwm);
//                  MSG6(2,80,buff);
                  sprintf(buff,"%5d",Target_Left);
                  MSG6(2,80,buff);
                  sprintf(buff,"%5d",Target_Right);
                  MSG6(2,96,buff);
                  sprintf(buff,"%5d",Motor_Pwm);
                  MSG6(2,112,buff);
                  switch(keyFlag)
                          {

                              case key2short:
                                  DebugMotoring+=50;
                                  WAIT;
                                  keyFlag=0;
                                  break;
                              case key1short:
                                  DebugMotoring-=50;
                                  WAIT;
                                  keyFlag=0;
                                  break;
                              case key0short:
                                  WAIT;
                                  keyFlag=0;
                                  return;
                          }
            }

 }

void ui_TurnDebug()
{
CLSR;
      char buff[60];
      mt9v03x_init();
      pwm_init(ATOM0_CH6_P02_6, 17000,0);
      gpio_init(P02_4, GPO, 1, GPO_PUSH_PULL);
      pwm_init(ATOM0_CH7_P02_7, 17000,0);
      gpio_init(P02_5, GPO, 1, GPO_PUSH_PULL);
      encoder_dir_init(TIM4_ENCODER, TIM4_ENCODER_CH1_P02_8, TIM4_ENCODER_CH2_P00_9);
      encoder_dir_init(TIM6_ENCODER, TIM6_ENCODER_CH1_P20_3, TIM6_ENCODER_CH2_P20_0);
      Create_Thread(&Car_Turn_PID,&Cpu0sysIntrrupt_ms);
      while(1)
    {

          sprintf(buff,"%5d",Turn_pwm);
          MSG6(2,0,buff);


    }
      }
//
//void ui_VofaTune(void)
//{
//    CLSR; // 清屏
//    char buff[30];
//
//    // 【进场核心】：进入页面的瞬间，把 VOFA 解析线程挂载到系统里运行！
//    // 注意替换 &Cpu0sys 为你工程里实际的普通任务链表头指针
//    Create_Thread(&VofaParseThread, &Cpu0sys);
//
//    while(1)
//    {
//        // 1. 实时屏幕刷新：让你在电脑上拖滑动条时，小车屏幕上的数字跟着实时变！
//        ips114_show_string(0, 0, "--- VOFA Tuning ---");
//
//        sprintf(buff, "Speed P: %6.2f  ", speedP); // 留几个空格防残影
//        MSG6(0, 32, buff);
//
//        sprintf(buff, "Speed I: %6.2f  ", speedI);
//        MSG6(0, 48, buff);
//
//
//
//        // 2. 按键逻辑
//        switch(keyFlag)
//        {
//            // 长按 KEY1：安全保存
//            case key1long:
//                // 安全第一：关门打狗
//                disableInterrupts();
//
//                // 执行 Flash 写入
//                writeeeprom();
//
//                // 开门放狗
//                enableInterrupts();
//
//                // 给个屏幕反馈
//                ips114_show_string(10, 96, " * SAVED OK! * ");
//                system_delay_ms(600);
//                ips114_show_string(10, 96, "               "); // 擦掉提示
//
//                WAIT;
//                keyFlag = 0;
//                break;
//
//            // 短按 KEY0：退出该界面
//            case key0short:
//                // 【退场核心】：退出页面时，彻底卸载 VOFA 解析线程！
//                Delete_Thread(&VofaParseThread);
//
//                WAIT;
//                keyFlag = 0;
//                return; // 结束死循环，退回上一级菜单
//        }
//    }
//}

void ui_VofaTune(void)
{
    CLSR; // 清屏
    char buff[30];

    // 挂载解析线程
    Create_Thread(&VofaParseThread, &Cpu0sys);

    while(1)
    {
//        ips114_show_string(0, 0, "--- VOFA Tuning ---");

        // 自动遍历参数表并向下排布显示
        for (int i = 0; i < vofa_param_count; i++)
                {
                    // 【核心排版算法修改】
                    // 假设一列放 8 个数据：
                    int col = i / 8;   // 0~7得0(左列), 8~15得1(右列)
                    int row = i % 8;   // 0~7 循环

                    // 计算具体的 X 和 Y 坐标
                    // 屏幕宽 240，左列从 X=0 开始，右列从 X=120 开始
                    uint16 x = (uint16)(col * 120);

                    // 【行高修改】
                    // 从 Y=0 开始，每行间隔 16 像素
                    // 第1行 Y=0, 第2行 Y=16 ... 第8行 Y=112
                    uint16 y = (uint16)(row * 16);

                    // 拼接字符串
                    sprintf(buff, "%s%6.2f ", vofa_map[i].ui_label, *(vofa_map[i].var_ptr));

                    // 调用显示函数
                    ips114_show_string(x, y, buff);
                }

        // 极简按键逻辑：只保留长按保存，去掉多余反馈，去掉了退出逻辑
        if (keyFlag == key1long)
        {
            disableInterrupts(); // 关门打狗
            writeeeprom();       // 执行 Flash 写入
            enableInterrupts();  // 开门放狗

            WAIT;
            keyFlag = 0;
            // 此时不用显示提示，因为肉眼看电脑上的 VOFA 数据或小车状态即可
        }

        // 其它按键不管，想退出直接按板子上的 Reset 硬件复位
    }
}

#define setParam(dty,type,p); \
    datatemp.dty=*(type*)(p->val);\
    currentpage->displayway(0,currentpage->activeline-add_row,CURTYPE1);\
    while (1)\
    {\
        switch (keyFlag)\
        {\
            case key0short :\
                WAIT;\
                keyFlag=0;\
                *(type*)(p->val)=datatemp.dty;\
                currentpage->displayway(0,currentpage->activeline-add_row," ");\
                return;\
            case key2short :\
                datatemp.dty+=p->step.dty;\
                WAIT;\
                keyFlag=0;\
                break;\
            case key1short :\
                datatemp.dty-=p->step.dty;\
                WAIT;\
                keyFlag=0;\
                break;\
            case key2long:\
            while(!(getOSCLC()>(lasttime+5)));\
                datatemp.dty+=p->step.dty;\
                lasttime=getOSCLC();\
                break;\
            case key1long :\
            while(!(getOSCLC()>(lasttime+5)));\
                datatemp.dty-=p->step.dty;\
                lasttime=getOSCLC();\
                break;\
        }\
        sprintf(buff,p->format,datatemp.dty);\
        currentpage->displayway(156,currentpage->activeline-add_row,buff);\
    }

void ui_Parameters(void)
{
    tftmsg_s *p=(currentpage->linemsg+currentpage->activeline);
    char buff[8];
    Data datatemp;
    switch(p->type)
       {
           case data_bool:
               *(char*)(p->val)=*(char*)(p->val)?0:1;
               break;
           case data_d8:
               setParam(d8,char,p);
               break;
           case data_u16:
               setParam(u16,uint16,p);
               break;
           case data_d:
               setParam(d,int,p);
               break;
           case data_f:
               setParam(f,float,p);
               break;
           default:break;
       }

}

void ui_changePage(void)
{
//    unsigned char i;
//    tftmsg_s *p;
    if(((page_s*)((currentpage->linemsg+currentpage->activeline)->next))->isClearScreen)
    {//如果进入下一个页面需要清屏
        //把屁股擦干净了再走
        unsigned char i;
        tftmsg_s *p;
        if(currentpage->size<=0)return;//如果没有需要显示的东西
        else{
            char buff[16];
            for(i=0;i<(row_number);i++)
            {
                p=currentpage->linemsg+i;
                if(p->val!=NULL)
                {
                    sprintf(buff,"%s","                           ");
                    currentpage->displayway(16,i * 16,buff);
                }
            }
        }
        for(i=0;i<row_number;i++)
        {
//            p=currentpage->linemsg+i;
            currentpage->displayway(currentpage->row,i * 16,"                        ");
        }

    }

    currentpage=(currentpage->linemsg+currentpage->activeline)->next;

}


void ui_display(void)
{
    unsigned char i;
    tftmsg_s *p;
    if (currentpage->size <= 0)
        return;
    else
    {
        char buff[16];
        if (currentpage->size >= 7)
        {
            row_number = 7;
        }
        else
        {
            row_number = currentpage->size;
        }
        if (currentpage->activeline > 6)
        {
            add_row = currentpage->activeline - 6;
        }
        else
        {
            add_row = 0;
        }
        for (i = 0; i < (row_number); i++)
        {
            p = currentpage->linemsg + i + add_row;

            if (p->val != NULL)
            {
                switch (p->type)
                {
                case data_bool:
                    // ips200_show_char(130,i,*(char*)p->val);
                    if (*(char *)(p->val) == 0)
                        sprintf(buff, "%s", "OFF");
                    if (*(char *)(p->val) == 1)
                        sprintf(buff, "%s", "ON ");
                    break;
                case data_d8:
                    // ips200_show_char(130,i,*(char*)p->val);
                    sprintf(buff, p->format, *(char *)p->val);
                    break;
                case data_u16:
                    // ips200_show_int(130,i,*(unsigned short*)p->val,3);
                    sprintf(buff, p->format, *(unsigned short *)p->val);
                    break;
                case data_d:
                    // ips200_show_int(130,i,*(int*)p->val,3);
                    sprintf(buff, p->format, *(int *)p->val);
                    break;
                case data_f:
                    // ips200_show_float(130,i,*(float*)p->val,3,3);
                    sprintf(buff, p->format, *(float *)p->val);
                    break;
                default:
                    break;
                }
                currentpage->displayway(156, i * 16, buff);
            }
            else
            {
                currentpage->displayway(156, i * 16, "          ");
            }
        }
    }
    for (i = 0; i < row_number; i++)
    {
        p = currentpage->linemsg + i + add_row;
        currentpage->displayway(currentpage->row, i * 16, p->str);
    }
}

void ui_control(void)
{
    unsigned char temp;
    if (currentpage->isClearScreen)
        temp = 0;
    else
        temp = 8;
    currentpage->displayway(temp, (currentpage->activeline - add_row) * 16, CURTYPE0);
    if (1)
    {
        switch (keyFlag)
        {
        case key0short:

            //                WAIT;
            keyFlag = 0;
            currentpage->displayway(temp, (currentpage->activeline - add_row) * 16, " ");
            (currentpage->linemsg + currentpage->activeline)->fun();
            return;
            break;

        case key1short:
            currentpage->displayway(temp, (currentpage->activeline - add_row) * 16, " ");
            UPL(temp, currentpage->activeline, currentpage->minline, currentpage->maxline);
            //                WAIT;
            keyFlag = 0;
            break;
        case key2short: // 下移动行
            currentpage->displayway(temp, (currentpage->activeline - add_row) * 16, " ");
            DOWNL(temp, currentpage->activeline, currentpage->minline, currentpage->maxline);
            //                WAIT;
            keyFlag = 0;
            break;
        }
    }
}


int Pages_Scheculer(void)
{
     currentpage=&MainPage;
     CLSR;

     while(isUIContine)
         {

             Status_bar_init();
             ui_display();
             ui_control();
         }

     isUIContine=1;
        currentpage=&MainPage;
        CLSR;
        return 0;
}
void Status_bar_init(void)//状态栏
{
    ips114_draw_line(0,115,240-1,115,RGB565_WHITE);
    ips114_draw_line(0,115,0,135-1,RGB565_WHITE);
    ips114_draw_line(0,135-1,240-1,135-1,RGB565_WHITE);
    ips114_draw_line(240-1,135-1,240-1,115,RGB565_WHITE);
//    ips114_show_int_Status_bar(12,117,data,2);//扇区显示
//    ips114_show_int_Status_bar(40,117,SPEED_MAX,5);//扇区显示
    ips114_show_string(125,117,"Voltage:");
    ips114_show_float(190,117,Voltage,2,1);//电压显示
//    ips114_show_binary_image(150,117,gImage_battery,32,18,32,18);
}
