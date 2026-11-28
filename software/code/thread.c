#include <thread.h>

#ifndef NULL
#define NULL ((void*) 0)
#endif

void Create_Thread(Thread_s* thread,Thread_s* aimthread)
{//从当前系统进程后加新进程

    thread->next=aimthread->next;//新线程的尾指针指向目标线程的下一个线程
    thread->head=aimthread;//把新线程的头指针指向目标线程
    if(aimthread->next!=NULL)
        ((Thread_s*)(aimthread->next))->head=thread;//把下一个线程的头结点指向新线程
    aimthread->next=thread;//最后把目标线程的尾指针指向新线程
    thread->lastRun_ms=0;//把上次执行时间设置为0，也就是会立即执行
}

void Sleep(Thread_s* thread,int sleep_ms)
{//让当前进程休眠一定时间
    thread->lastRun_ms+=sleep_ms;
}


void Delete_Thread(Thread_s* thread)
{
    //把目标线程的前一个线程的尾指针指向目标后一个线程
//    ((Thread_s*)thread->head)->next=thread->next;
    ((Thread_s*)(thread->head))->next=thread->next;

    if(thread->next!=NULL)//把目标线程的后一个线程的头指针指向目标前一个线程
        ((Thread_s*)thread->next)->head=thread->head;
}



