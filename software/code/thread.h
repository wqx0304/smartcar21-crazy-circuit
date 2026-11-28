#ifndef CODE_THREAD_H_
#define CODE_THREAD_H_


typedef struct{
    void *head;
    void *next;
    void(*task)(void);//指向的函数
//    int cpunum;//伺服CPU号，-1表示任意cpu都能执行该线程，非负值标志只允许对应编号的cpu执行该线程（好像没必要，如果要特定CPU执行该线程就把该线程挂到对应的CPU上，如果希望都能执行就都加上然后用互斥锁判断）
    int cycle_ms;//毫秒级执行周期（每隔多久执行一次）
    unsigned long int lastRun_ms;//上次执行起始时间
    //下面是计时用的，不用的话可以注释掉减少开销，留着方便debug调试
    unsigned long long int start_us;//微秒级执行起始时间
    unsigned long long int end_us;//微秒级执行结束时间
    unsigned long int cost_us;//微秒级线程耗时统计
}Thread_s;


//在目标线程后添加线程，对于没有同步要求的线程，建议直接往对应cpu的系统线程后添加，以防误操作加到别的CPU里了
void Create_Thread(Thread_s* thread,Thread_s* aimthread);

//线程休眠时间，最小单位是毫秒，但是注意的是，休眠时间满了之后不会被主动唤起，而是等待被动轮询
void Sleep(Thread_s* thread,int sleep_ms);

//删除线程
void Delete_Thread(Thread_s* thread);




#endif /* CODE_THREAD_H_ */
