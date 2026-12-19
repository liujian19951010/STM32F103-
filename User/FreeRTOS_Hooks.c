#include "FreeRTOS.h"
#include "task.h"

/*FreeRTOS的应用回调函数（静态内存分配模式和栈检查开启时，内核要求应用提供这些函数）*/

/**
  * 函    数：提供空闲任务的静态内存
  * 说    明：FreeRTOSConfig.h中configSUPPORT_STATIC_ALLOCATION=1，
  *           空闲任务的TCB和栈必须由应用提供，否则链接时报
  *           “Undefined symbol vApplicationGetIdleTaskMemory”
  */
static StaticTask_t IdleTaskTCB;
static StackType_t IdleTaskStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer,
									StackType_t **ppxIdleTaskStackBuffer,
									uint32_t *pulIdleTaskStackSize)
{
	*ppxIdleTaskTCBBuffer = &IdleTaskTCB;
	*ppxIdleTaskStackBuffer = IdleTaskStack;
	*pulIdleTaskStackSize = (uint32_t)configMINIMAL_STACK_SIZE;
}

/**
  * 函    数：提供定时器任务（Timer Service Task）的静态内存
  * 说    明：FreeRTOSConfig.h中configUSE_TIMERS=1时必须提供
  */
#if (configUSE_TIMERS == 1)
static StaticTask_t TimerTaskTCB;
static StackType_t TimerTaskStack[configTIMER_TASK_STACK_DEPTH];

void vApplicationGetTimerTaskMemory(StaticTask_t **ppxTimerTaskTCBBuffer,
									StackType_t **ppxTimerTaskStackBuffer,
									uint32_t *pulTimerTaskStackSize)
{
	*ppxTimerTaskTCBBuffer = &TimerTaskTCB;
	*ppxTimerTaskStackBuffer = TimerTaskStack;
	*pulTimerTaskStackSize = (uint32_t)configTIMER_TASK_STACK_DEPTH;
}
#endif

/**
  * 函    数：任务栈溢出钩子
  * 说    明：FreeRTOSConfig.h中configCHECK_FOR_STACK_OVERFLOW=2时必须提供；
  *           一旦某个任务的栈溢出就会停在这里，在线调试时看调用栈即可定位是哪个任务
  */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
	(void)xTask;
	(void)pcTaskName;
	
	taskDISABLE_INTERRUPTS();
	while (1)
	{
	}
}

/**
  * 函    数：动态内存分配失败钩子
  * 说    明：当前FreeRTOSConfig.h中configUSE_MALLOC_FAILED_HOOK=0，暂时用不到；
  *           以后如果把它改成1，解开下面这段即可
  */
/*
void vApplicationMallocFailedHook(void)
{
	taskDISABLE_INTERRUPTS();
	while (1)
	{
	}
}
*/
