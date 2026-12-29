/*******************************************************************************
 * @file      my_filter.h
 * @author    左岚
 * @version   V1.0
 * @date      2025-07-18
 * @brief     FIR数字滤波器模块的头文件
 * @note      此文件声明了FIR低通滤波器的外部接口函数。
 *******************************************************************************/

#ifndef __MY_FILTER_H__
#define __MY_FILTER_H__

/**
 * @brief  FIR低通滤波器函数声明
 * @param  input_array  指向输入数据数组的指针
 * @param  length       输入数据的总长度
 * @param  output_array 指向用于存储滤波后数据的数组指针
 * @see    my_filter.c 文件中的具体实现
 */
void arm_fir_f32_lp(const float *input_array, int length, float *output_array);

/**
 * @brief  G题第三问四级SOS低通，固定用于2.048 MSPS采样。
 * @param  input_array  4096点AD2输入记录
 * @param  length       输入/输出点数
 * @param  output_array 滤波后的记录，不能与输入缓冲重叠
 */
void gq3_iir_lowpass_580k(const float *input_array, int length,
                          float *output_array);

/**
 * @brief  Least-squares cancellation of one known-frequency sine tone.
 * @param  input_array  Input record
 * @param  length       Input/output point count
 * @param  sampling_hz  Sampling frequency in Hz
 * @param  frequency_hz Tone frequency in Hz
 * @param  mean_v       Mean of the input record
 * @param  output_array Record after cancellation; must not overlap input
 * @return Fitted tone peak amplitude in input units
 */
float gq3_cancel_sine_tone(const float *input_array, int length,
                           float sampling_hz, float frequency_hz,
                           float mean_v, float *output_array);

#endif // __MY_FILTER_H__
