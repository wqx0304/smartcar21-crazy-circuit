#include "zf_common_headfile.h"
#include "navigation.h"
#include "valuecontrol.h" // 引用 valuecontrol 以使用 flash_Nag_Write 等函数

int32 Nav_read[Read_MaxSize];//按5cm算的话,1000可以跑50m
Nag N;
volatile uint8 flag_need_write_flash = 0;

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     惯性导航系统核心执行函数
// 使用示例     放在主循环或定时器中断中，紧跟在姿态解算逻辑之后
//-------------------------------------------------------------------------------------------------------------------
void Nag_System() {
    // 卫保护：如果没开启惯导或已经停止，直接退出
    if(!N.Nag_SystemRun_Index || N.Nag_Stop_f) return;

    switch(N.Nag_SystemRun_Index) {
        case 1: // 【模式1：录制模式】
            // 1. 累加平均里程（左右轮平均脉冲/距离）
            N.Mileage_All += (R_Mileage + L_Mileage) / 2.0f;

            // 2. 达到设定的记录间隔（如 5cm）
            if(N.Mileage_All >= Nag_Set_mileage) {
                // 将当前从valuecontrol获取的 Nag_Yaw 存入缓冲区
                flash_union_buffer[N.size++].int32_type = (int32)(Nag_Yaw * 100);
                N.Save_index++;

                // 3. 缓冲区满（500个点），触发一次物理写入 Flash
                if(N.size >= MaxSize) {
                    flag_need_write_flash = 1;
                    N.size = 0;
                    N.Flash_page_index++; // 存储页码自动递增
                }
                N.Mileage_All -= Nag_Set_mileage;
            }
            break;

        case 3: // 【模式3：路径复现模式】
            N.Mileage_All += (R_Mileage + L_Mileage) / 2.0f;
            if(N.Mileage_All >= Nag_Set_mileage) {
                if(N.Run_index < N.Save_index - 2) {
                    N.Run_index++;
                    // 从内存数组中提取录制时的历史角度
                    N.Angle_Run = Nav_read[N.Run_index] / 100.0f;
                } else {
                    N.Nag_Stop_f = 1; // 路径跑完了，标志位停止
                }
                N.Mileage_All -= Nag_Set_mileage;
            }
            // 4. 计算核心偏差：当前车头角度 - 录制时的角度
            // 将此 Final_Out 叠加到你的转向 PID 中
            N.Final_Out = Nag_Yaw - N.Angle_Run;
            break;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     一次性将 Flash 数据加载到内存
//-------------------------------------------------------------------------------------------------------------------
void NagFlashRead()
{
    if(N.Save_state) return;

    N.Flash_page_index = Nag_Start_Page; // 从起始页开始（Page 6）
    flash_Nag_Read();

    uint8 page_turn_count = 0;
    for(int index = 0; index < N.Save_index; index++) {
        int temp_index = index - (MaxSize * page_turn_count);

        if(temp_index >= MaxSize) {
            N.Flash_page_index++;
            flash_Nag_Read(); // 分页加载
            page_turn_count++;
            temp_index = 0;
        }
        Nav_read[index] = flash_union_buffer[temp_index].int32_type;
    }
    N.Save_state = 1;
}



