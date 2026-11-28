#include "thread.h"
#include "IfxStm_regdef.h"
#include "IfxCpu.h"
#include "task.h"
#include "kernel.h"
#include "zf_driver_timer.h"


#define OSCLC_001us (uint64)(((uint64)((Ifx_STM*)0xF0000000u)->TIM0.U)|(((uint64)((Ifx_STM*)0xF0000000u)->CAP.U)<<32))
#define OSCLC_us (uint64)((((uint64)( (Ifx_STM*)0xF0000000u)->TIM0.U  )|(((uint64)((Ifx_STM*)0xF0000000u)->CAP.U)<<32))/100)
#define OSCLC_ms (uint64)(system_getval()/100000)
#define OSCLC_s (uint64)((((uint64)((Ifx_STM*)0xF0000000u)->TIM0.U)|(((uint64)((Ifx_STM*)0xF0000000u)->CAP.U)<<32))/100000000)

uint32 getOSCLC(void)
{
//    uint32 result=(uint32)OSCLC_ms;
//    return result;
    return (uint32)OSCLC_ms;
}

uint64 getOSCLC_us(void)
{
//    uint32 result=(uint32)OSCLC_ms;
//    return result;
    return OSCLC_us;
}


//CPU启动函数
//void Cpu0starttask(void);
void Cpu0systask(void);
//void Cpu1starttask(void);
void Cpu1systask(void);

volatile unsigned long int cpu0Time_ms;//cpu0通过1ms的定时器更新该时间
volatile unsigned long int cpu1Time_ms;//cpu0通过1ms的定时器更新该时间

//cpu0的启动线程，仅在启动时会被调用一次
Thread_s Cpu0start={
    .head=NULL,
    .next=NULL,
    .task=Cpu0starttask,
    .cycle_ms=0,
    .lastRun_ms=0,
};
//cpu0的启动线程，仅在启动时会被调用一次
Thread_s Cpu1start={
    .head=NULL,
    .next=NULL,
    .task=Cpu1starttask,
    .cycle_ms=0,
    .lastRun_ms=0,
};

//系统线程
Thread_s Cpu0sys={
    .head=NULL,
    .next=NULL,
    .task=Cpu0systask,
    .cycle_ms=10,
    .lastRun_ms=0,
};
Thread_s Cpu1sys={
    .head=NULL,
    .next=NULL,
    .task=Cpu1systask,
    .cycle_ms=10,
    .lastRun_ms=0,
};





//---------------------------Base----------------------------------------
Thread_s *Cpu0thread=&Cpu0sys;//当前CPU0执行的线程
Thread_s *Cpu1thread=&Cpu1sys;//当前CPU1执行的线程
//没有任务时会不断轮询系统线程
void Cpu0systask(void)
{
//    static uint32 time=0;
//    char buff[8];
//    if(OSCLC_ms>time+50)
//    {
//        sprintf(buff,"%lu",time);
//        UART_PutStr(UART0,buff);
//        time=(uint32)OSCLC_ms;
//    }
}

void Cpu1systask(void)
{
//    static uint32 time=0;
//    char buff[8];
//    if(OSCLC_ms>time+50)
//    {
//        sprintf(buff,"%lu",time);
//        UART_PutStr(UART0,buff);
//        time=(uint32)OSCLC_ms;
//    }
}



//CPU0的任务就在这里执行，程序不会再回调
_Noreturn void CPU0_TasksRun(void)
{
    Cpu0start.next=&Cpu0sys;
    Cpu0sys.next=&Cpu0sys;
    Cpu0sys.head=&Cpu0sys;
    Cpu0start.task();
    //链表方便任务的添加和删除
    while(1)
    {
        cpu0Time_ms=(uint32)OSCLC_ms;//获取CPU时钟
        if(cpu0Time_ms>=Cpu0thread->lastRun_ms+Cpu0thread->cycle_ms)
        {
            Cpu0thread->lastRun_ms=cpu0Time_ms;

            Cpu0thread->task();

        }
        Cpu0thread=Cpu0thread->next;
    }
}

//CPU1的任务就在这里执行，程序不会再回调
_Noreturn void CPU1_TasksRun(void)
{
    Cpu1start.next=&Cpu1sys;
    Cpu1sys.next=&Cpu1sys;
    Cpu1sys.head=&Cpu1sys;
    Cpu1start.task();
    //链表方便任务的添加和删除
    while(1)
    {
        cpu1Time_ms=(uint32)OSCLC_ms;//获取CPU时钟，时间是一样的，分开存是为了读取方便
        if(cpu1Time_ms>=Cpu1thread->lastRun_ms+Cpu1thread->cycle_ms)
        {
            Cpu1thread->lastRun_ms=cpu1Time_ms;
//            Cpu1thread->start_us=OSCLC_us;
            Cpu1thread->task();
//            Cpu1thread->end_us=OSCLC_us;
//            Cpu1thread->cost_us=(uint32)Cpu1thread->end_us-Cpu1thread->start_us;//计算开销，不需要的话可以去掉减少内核消耗
        }
        Cpu1thread=Cpu1thread->next;
    }
}





//----------------IntrruptFun-------------------------------------------------------

void Cpu0sysIntrruptTask_ms(void)
{
//    static uint32 time=0;
//    char buff[8];
//    if(OSCLC_ms>time+50)
//    {
//        sprintf(buff,"%lu",time);
//        UART_PutStr(UART0,buff);
//        time=(uint32)OSCLC_ms;
//    }
    return;//嘛都没有，当循环链表的根节点凑数，本身也不会执行
}
void Cpu1sysIntrruptTask_ms(void)
{
//    static uint32 time=0;
//    char buff[8];
//    if(OSCLC_ms>time+50)
//    {
//        sprintf(buff,"%lu",time);
//        UART_PutStr(UART0,buff);
//        time=(uint32)OSCLC_ms;
//    }
    return;//嘛都没有，当循环链表的根节点凑数，本身也不会执行
}


//cpu中断函数根节点，单向链表
Thread_s Cpu0sysIntrrupt_ms={
    .head=NULL,
    .next=NULL,
    .cycle_ms=10,
    .lastRun_ms=0,
    .task=Cpu0sysIntrruptTask_ms,
};

Thread_s Cpu1sysIntrrupt_ms={
    .head=NULL,
    .next=NULL,
    .cycle_ms=10,
    .lastRun_ms=0,
    .task=Cpu1sysIntrruptTask_ms,
};


unsigned long int cpu0_ms=0,cpu1_ms=0;
Thread_s *Cpu0Intrupt=&Cpu0sysIntrrupt_ms;//当前CPU0中断执行的线程
Thread_s *Cpu1Intrupt=&Cpu1sysIntrrupt_ms;//当前CPU1中断执行的线程
//CPU0 毫米级中断服务调度函数
void CPU0InterruptScheduler_ms()
{
    cpu0_ms++;
    //链表方便任务的添加和删除
    Cpu0Intrupt=&Cpu0sysIntrrupt_ms;
    while(Cpu0Intrupt!=NULL)
    {
        if(cpu0_ms>=Cpu0Intrupt->lastRun_ms+Cpu0Intrupt->cycle_ms)
        {
            Cpu0Intrupt->lastRun_ms=cpu0_ms;
            Cpu0Intrupt->task();
        }
        Cpu0Intrupt=Cpu0Intrupt->next;
    }
}

//CPU1 毫米级中断服务调度函数
void CPU1InterruptScheduler_ms()
{
    cpu1_ms++;
    //链表方便任务的添加和删除
    Cpu1Intrupt=&Cpu1sysIntrrupt_ms;
    while(Cpu1Intrupt!=NULL)
    {
        if(cpu1_ms>=Cpu1Intrupt->lastRun_ms+Cpu1Intrupt->cycle_ms)
        {
            Cpu1Intrupt->lastRun_ms=cpu1_ms;
            Cpu1Intrupt->task();
        }
        Cpu1Intrupt=Cpu1Intrupt->next;
    }
}

