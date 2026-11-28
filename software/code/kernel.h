#ifndef SOUTHLACKFLASH_KERNEL_H
#define SOUTHLACKFLASH_KERNEL_H

#include <Platform_Types.h>


//放CPU0主函数里
_Noreturn void CPU0_TasksRun(void);

//放CPU1主函数里
_Noreturn void CPU1_TasksRun(void);

//cpu1的启动线程，程序会先进入这个线程，然后就不会再进入这个线程了
void Cpu0starttask(void);

//cpu0的启动线程
void Cpu1starttask(void);

uint32 getOSCLC(void);
uint64 getOSCLC_us(void);
#endif

