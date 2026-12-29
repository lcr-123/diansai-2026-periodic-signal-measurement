/*******************************************************************************
 * @file      my_filter.c
 * @author    左岚
 * @version   V1.0
 * @date      2025-07-18
 * @brief     51抽头FIR低通滤波器
 *******************************************************************************/

#include "my_filter.h"
#include <math.h>

// FIR抽头数。
static const int BL = 51;

// 对称的51抽头低通系数。
static const float B[51] = {
    0.002915534889, 0.003051500069, 0.00345056993, 0.004107376561, 0.005012389738,
    0.006152060814, 0.007509032264, 0.009062412195, 0.0107881017, 0.01265918091,
    0.01464633644, 0.01671833172, 0.01884250715, 0.02098530531, 0.02311281115,
    0.02519129775, 0.02718777396, 0.02907051146, 0.03080956079, 0.03237723932,
    0.0337485671, 0.03490169346, 0.03581822291, 0.03648354113, 0.0368870236,
    0.03702224046, // 中心系数
    0.0368870236, 0.03648354113, 0.03581822291, 0.03490169346,
    0.0337485671, 0.03237723932, 0.03080956079, 0.02907051146, 0.02718777396,
    0.02519129775, 0.02311281115, 0.02098530531, 0.01884250715, 0.01671833172,
    0.01464633644, 0.01265918091, 0.0107881017, 0.009062412195, 0.007509032264,
    0.006152060814, 0.005012389738, 0.004107376561, 0.00345056993, 0.003051500069,
    0.002915534889};

#define GQ3_SOS_COUNT 4
#define GQ3_WARMUP_PASSES 2

typedef struct {
    float b0;
    float b1;
    float b2;
    float a1;
    float a2;
} GQ3_Sos_t;

/*
 * Eighth-order Butterworth low-pass, Fs=2.048 MHz, Fc=580 kHz.
 * The four sections correspond to Q=0.50979558, 0.60134489,
 * 0.89997622 and 2.56291545. Low-Q sections run first.
 */
static const GQ3_Sos_t GQ3_SOS[GQ3_SOS_COUNT] = {
    {0.30801213f, 0.61602426f, 0.30801213f,
     0.21138999f, 0.02065850f},
    {0.33282343f, 0.66564685f, 0.33282343f,
     0.22841808f, 0.10287559f},
    {0.39102450f, 0.78204900f, 0.39102450f,
     0.26836172f, 0.29573625f},
    {0.50682324f, 1.01364648f, 0.50682324f,
     0.34783489f, 0.67945820f}
};

static float gq3_sos_step(float sample, const GQ3_Sos_t *section,
                          float *state1, float *state2)
{
    float output = section->b0 * sample + *state1;
    float next_state1 = section->b1 * sample - section->a1 * output +
                        *state2;
    *state2 = section->b2 * sample - section->a2 * output;
    *state1 = next_state1;
    return output;
}

/**
 * @brief  对输入数组进行FIR低通滤波
 * @param  input_array  输入数据数组的指针
 * @param  length       输入数据的总长度
 * @param  output_array 输出数据数组的指针
 * @details 使用零初始状态，输出长度与输入长度相同。
 */
void arm_fir_f32_lp(const float *input_array, int length, float *output_array)
{
    if (input_array == 0 || output_array == 0 || length <= 0)
        return;

    for (int sample = 0; sample < length; ++sample)
    {
        float value = 0.0f;
        int taps = sample + 1 < BL ? sample + 1 : BL;
        for (int tap = 0; tap < taps; ++tap)
            value += B[tap] * input_array[sample - tap];
        output_array[sample] = value;
    }
}

void gq3_iir_lowpass_580k(const float *input_array, int length,
                          float *output_array)
{
    float state1[GQ3_SOS_COUNT] = {0.0f};
    float state2[GQ3_SOS_COUNT] = {0.0f};

    if (input_array == 0 || output_array == 0 || input_array == output_array ||
        length <= 0)
        return;

    /* Replaying the captured period settles the IIR before retained output. */
    for (int pass = 0; pass < GQ3_WARMUP_PASSES + 1; ++pass)
    {
        for (int sample = 0; sample < length; ++sample)
        {
            float value = input_array[sample];
            for (int stage = 0; stage < GQ3_SOS_COUNT; ++stage)
                value = gq3_sos_step(value, &GQ3_SOS[stage],
                                     &state1[stage], &state2[stage]);
            if (pass == GQ3_WARMUP_PASSES)
                output_array[sample] = value;
        }
    }
}

float gq3_cancel_sine_tone(const float *input_array, int length,
                           float sampling_hz, float frequency_hz,
                           float mean_v, float *output_array)
{
    const float two_pi = 6.28318530717958647692f;
    float angle_step;
    float step_cos;
    float step_sin;
    float oscillator_cos = 1.0f;
    float oscillator_sin = 0.0f;
    float sum_cos_cos = 0.0f;
    float sum_sin_sin = 0.0f;
    float sum_cos_sin = 0.0f;
    float sum_value_cos = 0.0f;
    float sum_value_sin = 0.0f;
    float cosine_v;
    float sine_v;
    float determinant;

    if (input_array == 0 || output_array == 0 || input_array == output_array ||
        length <= 0)
        return 0.0f;
    if (sampling_hz <= 0.0f || frequency_hz <= 0.0f ||
        frequency_hz >= sampling_hz * 0.5f) {
        for (int sample = 0; sample < length; ++sample)
            output_array[sample] = input_array[sample];
        return 0.0f;
    }

    angle_step = two_pi * frequency_hz / sampling_hz;
    step_cos = cosf(angle_step);
    step_sin = sinf(angle_step);
    for (int sample = 0; sample < length; ++sample) {
        float centered = input_array[sample] - mean_v;
        float next_cos;
        sum_cos_cos += oscillator_cos * oscillator_cos;
        sum_sin_sin += oscillator_sin * oscillator_sin;
        sum_cos_sin += oscillator_cos * oscillator_sin;
        sum_value_cos += centered * oscillator_cos;
        sum_value_sin += centered * oscillator_sin;
        next_cos = oscillator_cos * step_cos - oscillator_sin * step_sin;
        oscillator_sin = oscillator_sin * step_cos + oscillator_cos * step_sin;
        oscillator_cos = next_cos;
    }

    determinant = sum_cos_cos * sum_sin_sin -
                  sum_cos_sin * sum_cos_sin;
    if (fabsf(determinant) <= 1e-12f) {
        for (int sample = 0; sample < length; ++sample)
            output_array[sample] = input_array[sample];
        return 0.0f;
    }
    cosine_v = (sum_value_cos * sum_sin_sin -
                sum_value_sin * sum_cos_sin) / determinant;
    sine_v = (sum_value_sin * sum_cos_cos -
              sum_value_cos * sum_cos_sin) / determinant;

    oscillator_cos = 1.0f;
    oscillator_sin = 0.0f;
    for (int sample = 0; sample < length; ++sample) {
        float next_cos;
        output_array[sample] = input_array[sample] -
            cosine_v * oscillator_cos - sine_v * oscillator_sin;
        next_cos = oscillator_cos * step_cos - oscillator_sin * step_sin;
        oscillator_sin = oscillator_sin * step_cos + oscillator_cos * step_sin;
        oscillator_cos = next_cos;
    }
    return sqrtf(cosine_v * cosine_v + sine_v * sine_v);
}
