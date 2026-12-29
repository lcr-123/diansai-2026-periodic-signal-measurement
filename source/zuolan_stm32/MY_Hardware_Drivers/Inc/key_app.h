/**
 * @file key_app.h
 * @brief 按键应用处理程序的头文件
 * @details
 * 该文件为按键应用模块（key_app.c）提供了公共接口。
 * 它声明了外部模块需要调用的按键处理主函数。
 *
 * @author 左岚
 * @date 2025-07-18
 */
#ifndef __KEY_APP_H__
#define __KEY_APP_H__

#include "bsp_system.h"

// *********************************************************************************
// 1. 外部函数声明
// *********************************************************************************

/**
 * @brief 按键处理主函数。
 * @details 应在主循环中周期性调用此函数来消费已锁存的按键事件。
 */
void key_proc(void);

/** @brief GPIO初始化完成后启动按键扫描并同步初始电平。 */
void key_scan_init(void);

/** @brief 1ms中断扫描入口；只消抖并锁存事件，不执行按键回调。 */
void key_scan_tick_1ms(void);

/**
 * @brief 分析指定AD通道的现有采样缓冲区，不重新测频或采集。
 * @details 可在手动完成vpp_adc_parallel采集后使用。
 */
void fft_analyze_ad_buffer(int channel);

#endif // __KEY_APP_H__
