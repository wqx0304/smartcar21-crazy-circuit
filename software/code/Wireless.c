#include <Wireless.h>
#include "zf_device_wireless_uart.h"
#include "zf_device_ble6a20.h"
#include "zf_driver_pwm.h"
#include "zf_driver_gpio.h"
#include "zf_driver_uart.h"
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
extern float AngleP;
extern float AngleP2;
extern float AngleI;
extern float AngleD;
extern float kp_max_Turning;       //比例系数 kp 上限值
extern float kp_min_Turning;    //比例系数 kp 下限值
extern float ki_max_Turning;     //积分系数 ki 上限值
extern float ki_min_Turning;    //积分系数 ki 下限值
extern float speedP_pos;  // 位置式速度环共用 P
extern float speedI_pos;  // 位置式速度环共用 I
extern float speedD_pos;  // 位置式速度环共用 D

void vofa_init()
{
    wireless_uart_init();
 //   ble6a20_init();
}

VofaParamMap_t vofa_map[] = {
    {"KP:%f", "Spd P:", &speedP},
    {"KI:%f", "Spd I:", &speedI},
//    {"LR:%f",  "L_r: ",  &r_LADRC},   // VOFA指令: LR:%f\n
//    {"LB0:%f", "L_b0:",  &b0_LADRC},  // VOFA指令: LB0:%f\n
//    {"LWC:%f", "L_wc:",  &wc_LADRC},  // VOFA指令: LWC:%f\n
//    {"LW0:%f", "L_w0:",  &w0_LADRC},  // VOFA指令: LW0:%f\n
//    {"RR:%f",  "R_r: ",  &r_LADRC_R}, // VOFA指令: RR:%f\n
//    {"RB0:%f", "R_b0:",  &b0_LADRC_R},// VOFA指令: RB0:%f\n
//    {"RWC:%f", "R_wc:",  &wc_LADRC_R},// VOFA指令: RWC:%f\n
//    {"RW0:%f", "R_w0:",  &w0_LADRC_R},// VOFA指令: RW0:%f\n
    {"AP:%f", "Ang_P:", &AngleP}, // VOFA指令: AP:%f\n
    {"AP2:%f", "Ang_P2:", &AngleP2},
    {"AI:%f", "Ang_I:", &AngleI},
    {"AD:%f", "Ang_D:", &AngleD}, // VOFA指令: AD:%f\n
    {"PP:%f", "Pos P:", &speedP_pos}, // 位置式速度环 P，VOFA指令: PP:%f\n
    {"PI:%f", "Pos I:", &speedI_pos}, // 位置式速度环 I，VOFA指令: PI:%f\n
//    {"PD:%f", "Pos D:", &speedD_pos}, // 位置式速度环 D，VOFA指令: PD:%f\n
//    {"APa:%f", "Pa:", &kp_max_Turning},
//    {"APi:%f", "Pi:", &kp_min_Turning},
//    {"AIa:%f", "Ia:", &ki_max_Turning},
//    {"AIi:%f", "Ii:", &ki_min_Turning},
};


const int vofa_param_count = sizeof(vofa_map) / sizeof(vofa_map[0]);

/*
 * @brief   : VOFA_Send()   向上位机发送数据
 * @param   : data1
 *            data2
 * @return  : None
 * @example : None
 * @author  : XinnZ
 */

//void VOFA_Send(float data1, float data2, float data3)
//{
//    float datas[3];
//    uint8 data[16];
//    datas[0] = data1;
//    datas[1] = data2;
//    datas[2] = data3;
//
//    memcpy(data, (uint8 *)datas, sizeof(datas));
//
//    data[12] = 0x00;
//    data[13] = 0x00;
//    data[14] = 0x80;
//    data[15] = 0x7f;
//
//    wireless_uart_send_buffer(data, 16);
//}

void VOFA_Send(const float *data, int count)
{
    uint8 tail[4] = {0x00, 0x00, 0x80, 0x7f};
    ble6a20_send_buffer((uint8 *)data, (uint32)(count * 4));
    ble6a20_send_buffer(tail, 4);
}


