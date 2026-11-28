#include "valuecontrol.h"
#include "zf_driver_flash.h"
#include "stdio.h"
#include "string.h"
#include "navigation.h"

// TC264新库逻辑页共12页（0-11），每页可存储1024个32位数据
int data = 0;      // 当前用于存储参数的逻辑页编号
int eer_data = 0;  // 扇区编号缓存

// 示例参数定义
extern float speedP;
extern float speedI;
extern float speedD;
extern float speedPz;
extern float speedIz;
extern float speedDz;
extern float speedPr;
extern float speedIr;
extern float speedDr;
extern float speedP_pos;
extern float speedI_pos;
extern float speedD_pos;
extern float AngleP;
extern float AngleP2;
extern float AngleI;
extern float AngleD;
extern float kp_max_Turning;       //比例系数 kp 上限值
extern float kp_min_Turning;    //比例系数 kp 下限值
extern float ki_max_Turning;     //积分系数 ki 上限值
extern float ki_min_Turning;    //积分系数 ki 下限值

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


// 修改枚举成员名，避免与编译器关键字 bool 冲突
typedef enum {
    TYPE_BOOL,
    TYPE_UU32,
    TYPE_UU16,
    TYPE_I16,
    TYPE_FF,
} types;

typedef struct {
    void *evalue;
    types type;
} valuenumber;

// 待保存的参数列表
static valuenumber list[] = {
    {&speedP, TYPE_FF},
    {&speedI, TYPE_FF},
    {&speedD, TYPE_FF},
    {&speedPz, TYPE_FF},
    {&speedIz, TYPE_FF},
    {&speedDz, TYPE_FF},
    {&speedPr, TYPE_FF},
    {&speedIr, TYPE_FF},
    {&speedDr, TYPE_FF},
    {&AngleP, TYPE_FF},
    {&AngleI, TYPE_FF},
    {&AngleD, TYPE_FF},
    {&r_LADRC,TYPE_FF},
    {&h_LADRC,TYPE_FF},
    {&b0_LADRC,TYPE_FF},
    {&wc_LADRC,TYPE_FF},
    {&w0_LADRC,TYPE_FF},
    {&r_LADRC_R,TYPE_FF},
    {&h_LADRC_R,TYPE_FF},
    {&b0_LADRC_R,TYPE_FF},
    {&wc_LADRC_R,TYPE_FF},
    {&w0_LADRC_R,TYPE_FF},
    {&AngleP2, TYPE_FF},
    {&kp_max_Turning, TYPE_FF},
    {&kp_min_Turning, TYPE_FF},
    {&ki_max_Turning, TYPE_FF},
    {&ki_min_Turning, TYPE_FF},
    // 追加到末尾：位置式速度环共用参数（保持原有 Flash 布局不变）
    {&speedP_pos, TYPE_FF},
    {&speedI_pos, TYPE_FF},
    {&speedD_pos, TYPE_FF},
};

int number = sizeof(list) / sizeof(valuenumber);

//------------------------------------ 写入参数 ---------------------------------------
void writeeeprom(void)
{
    // 1. 清空库自带的 Flash 数据缓冲区
    flash_buffer_clear();

    int i;
    valuenumber *current;
    for(i = 0; i < number; i++)
    {
        current = &list[i];
        // 2. 根据类型将数据填入缓冲区对应的共用体成员中
        switch(current->type)
        {
            case TYPE_BOOL:
                flash_union_buffer[i].uint8_type = *(_Bool*)current->evalue;
                break;
            case TYPE_I16:
                flash_union_buffer[i].int32_type = *(int*)current->evalue;
                break;
            case TYPE_FF:
                flash_union_buffer[i].float_type = *(float*)current->evalue;
                break;
            default:
                break;
        }
    }

    // 3. 将缓冲区的数据一次性写入指定的逻辑页
    // 注意：flash_write_page_from_buffer 内部会自动处理页面擦除
    flash_write_page_from_buffer(0, data);
}

//------------------------------------ 保存当前扇区号 -----------------------------------
void writeeeprom_data(void)
{
    // 使用逻辑页 5 来存储当前活跃的“参数页编号”
    flash_buffer_clear();
    flash_union_buffer[0].int32_type = eer_data;
    flash_write_page_from_buffer(0, 5);
}

//------------------------------------ 读取参数 ---------------------------------------
void geteeprom(void)
{
    int i;
    valuenumber *current;
    uint32 temp_sector_idx;

    // 1. 从逻辑页 5 读取当前应该使用的参数页编号
    flash_read_page(0, 5, &temp_sector_idx, 1);
    data = (int)temp_sector_idx;

    // 如果读取到的是 Flash 初始值(0xFFFFFFFF)，强制指向第 0 页
    if(data < 0 || data >= EEPROM_PAGE_NUM) data = 0;

    // 2. 将指定页的数据全部读入缓冲区
    flash_read_page_to_buffer(0, data);

    // 3. 将缓冲区中的值分发回各个全局变量
    for(i = 0; i < number; i++)
    {
        current = &list[i];
        switch(current->type)
        {
            case TYPE_BOOL:
                *(_Bool*)current->evalue = flash_union_buffer[i].uint8_type;
                break;
            case TYPE_FF:
            // *(float*)current->evalue = flash_union_buffer[i].float_type;
            {
                float temp = flash_union_buffer[i].float_type;
                // 检查是否为 nan (nan 特点：不等于自身) 或 Flash 擦除态 0xFFFFFFFF
                if (temp != temp || *((unsigned int*)&temp) == 0xFFFFFFFF)
                {
                    // 如果读取到的是无效值，强制赋值为 0.0f，防止按键修改失效
                    *(float*)current->evalue = 0.0f;
                }
                else
                {
                    *(float*)current->evalue = temp;
                }
            }
                break;
            case TYPE_I16:
                *(int*)current->evalue = (int)flash_union_buffer[i].int32_type;
                break;
            default:
                break;
        }
    }
    eer_data = data;
}

void flash_Nag_Write(void)
{
    // 1. 擦除并写入当前数据页（TC264 写入前必须确保页面已擦除）
    flash_erase_page(0, N.Flash_page_index);
    flash_write_page_from_buffer(0, N.Flash_page_index);

    // 2. 如果是录制结束，在结束页（Nag_End_Page）保存总点数索引
    if(N.End_f == 1)
    {
        flash_buffer_clear();
        // 将总点数存入缓冲区第一个位置
        flash_union_buffer[0].uint32_type = N.Save_index;
        flash_erase_page(0, Nag_End_Page);
        flash_write_page_from_buffer(0, Nag_End_Page);
    }

    // 写完立即清空全局缓冲区，防止残留数据污染 valuecontrol 的普通调参变量
    flash_buffer_clear();
}

//---------------------------------- 从 Flash 读取惯导数据 ----------------------------------
void flash_Nag_Read(void)
{
    flash_buffer_clear();
    static uint8 Index_R_f = 0;

    // 第一次读取时，先获取总共有多少个点
    if(0 == Index_R_f)
    {
        flash_read_page_to_buffer(0, Nag_End_Page);
        uint32 temp_save_index = flash_union_buffer[0].uint32_type;

        // 检查是否为 Flash 擦除态或超过了内存数组的最大值
        if (temp_save_index == 0xFFFFFFFF || temp_save_index > Read_MaxSize)
        {
            N.Save_index = 0;
        }
        else
        {
            N.Save_index = (uint16)temp_save_index; // 显式转换消除 W560 截断警告
        }
        Index_R_f = 1;
        flash_buffer_clear();
    }

    // 读取具体的数据页到缓冲区
    flash_read_page_to_buffer(0, N.Flash_page_index);
}
