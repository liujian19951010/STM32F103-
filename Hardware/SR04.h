#ifndef __SR04_H
#define __SR04_H

#include <stdint.h>

/*HC-SR04超声波测距模块驱动
  引脚：TRIG -> PA3，ECHO -> PA2
  内部使用TIM2做1us计数，测量回波高电平的持续时间*/

void SR04_Init(void);

/*测距一次（阻塞式：正常情况下约2ms，最坏情况约5ms）
  返 回 值：距离，单位：mm
            返回0表示没有回波：超出量程、模块没接好、或者测距间隔太短
  注    意：两次调用之间应间隔60ms以上，否则上一次的回波会被当成本次的回波，
            导致读数明显偏小，建议改用SR04_Update()，由驱动内部自动控制间隔*/
uint32_t SR04_GetDistance(void);

/*按固定间隔（65ms，约15Hz）自动测距，在主循环中调用即可，不受主循环快慢影响
  参    数：Distance 距离的输出参数，单位：mm
  返 回 值：1=本次完成了新的测距，相邻两次返回1的间隔不小于65ms；
            0=还没到测距间隔（本次跳过，Distance保持原值）*/
uint8_t SR04_Update(uint32_t *Distance);

#endif
