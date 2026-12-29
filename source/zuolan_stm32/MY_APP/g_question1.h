/*******************************************************************************
 * @file      g_question1.h
 * @brief     G题ua/ub普通口测量与显示流程
 *******************************************************************************/

#ifndef G_QUESTION1_H
#define G_QUESTION1_H

#include <stdint.h>

/* 外部BNC电压 = AD1换算电压 * 此系数；上板后必须按两端50 ohm实测标定。 */
#ifndef GQ1_AD1_INPUT_SCALE
#define GQ1_AD1_INPUT_SCALE 1.0f
#endif

/** @brief 初始化G题运行时模式；上电默认第一问并自动测量。 */
void GQ1_Init(void);

/** @brief G题三问共用的非抢占式状态机任务，调度周期5 ms。 */
void GQ1_Proc(void);

/** @brief 选择第1/2/3问并立即请求一次测量。 */
void GQ1_SelectQuestion(uint8_t question);

/** @brief 保留接口：时域页面显示一个完整周期。 */
void GQ1_SelectOneCycle(void);

/** @brief 保留接口：时域页面显示三个完整周期。 */
void GQ1_SelectThreeCycles(void);

/** @brief 保留接口：在时域波形和正频率谱之间切换。 */
void GQ1_ToggleView(void);

/** @brief KEY4：立即重测当前题；第三问同时导出滤波前后帧。 */
void GQ1_RequestMeasurement(void);

#endif /* G_QUESTION1_H */
