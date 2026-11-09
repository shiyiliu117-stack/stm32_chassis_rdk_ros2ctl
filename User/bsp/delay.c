/**
 * @file delay.c
 * @brief 基于 Cortex-M SysTick 当前计数值的微秒/毫秒忙等待延时实现。
 * @warning 这些函数会阻塞 CPU，只用于上电时序或很短的硬件等待。
 */
#include "bsp/delay.h"

static uint32_t fac_us = 0;

/**
 * @brief delay_init：配置 SysTick 时钟源并记录每微秒的 CPU 计数数。
 * @details 本函数是模块对外入口；参数单位、有效范围、超时处理和硬件副作用在函数体关键分支处标明。
 */
void delay_init(uint16_t SYSCLK)
{
	HAL_SYSTICK_CLKSourceConfig(SYSTICK_CLKSOURCE_HCLK);
	fac_us = SYSCLK;	
}
/**
 * @brief delay_us：轮询 SysTick 递减计数器，阻塞等待指定微秒。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void delay_us(uint32_t nus)
{		
	uint32_t ticks;
	uint32_t told, tnow,tcnt = 0;
	uint32_t reload = SysTick->LOAD;					    	 
	ticks = nus * fac_us; 						
	told = SysTick->VAL;        				
	while(1)
	{
		tnow = SysTick->VAL;	
		if(tnow != told)
		{	    
			if(tnow < told)
			{
				tcnt += told-tnow;
			}			
			else 
			{
				tcnt += reload - tnow + told;
			}	    
			told = tnow;
			if(tcnt >= ticks)
			{
				break;	
			}			
		}  
	};
}

/**
 * @brief delay_ms：通过重复 1 ms 微秒延时实现毫秒级阻塞等待。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void delay_ms(uint32_t ms)
{
	for(int i = ms; i > 0; i--)
	{
		delay_us(1000);
	}
}
