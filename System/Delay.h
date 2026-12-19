#ifndef __DELAY_H
#define __DELAY_H

/*本模块用TIM4做微秒级延时（1个计数=1us），不使用SysTick，
  所以可以和FreeRTOS共存（SysTick留给FreeRTOS做系统节拍）；
  第一次调用Delay_xxx时会自动初始化TIM4，无需手动调用初始化函数*/

void Delay_us(uint32_t us);
void Delay_ms(uint32_t ms);
void Delay_s(uint32_t s);

#endif
