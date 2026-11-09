/**
 * @file delay.h
 * @brief SysTick 忙等待延时模块的初始化与阻塞延时 API。
 */
#ifndef __DELAY_H__
#define __DELAY_H__

#include "main.h"


/**
 * @brief delay_init：阻塞延时接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void delay_init(uint16_t SYSCLK);
/**
 * @brief delay_us：阻塞延时接口。
 * @details 调用前应满足本文件中定义的量程和状态约束；返回值用于判断请求是否被接受或数据是否有效。
 */
void delay_us(uint32_t us);
/**
 * @brief delay_ms：阻塞延时接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void delay_ms(uint32_t ms);

#endif
