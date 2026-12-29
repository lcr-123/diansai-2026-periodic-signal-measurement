#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "my_filter.h"

#define GQ3_TEST_LENGTH 4096
#define GQ3_TEST_FS_HZ 2048000.0f
#define GQ3_TEST_PI 3.14159265358979323846f

static float gq3_input[GQ3_TEST_LENGTH];
static float gq3_output[GQ3_TEST_LENGTH];

static float gq3_measure_gain(float frequency_hz)
{
    float sum_cos = 0.0f;
    float sum_sin = 0.0f;

    for (int i = 0; i < GQ3_TEST_LENGTH; ++i) {
        float angle = 2.0f * GQ3_TEST_PI * frequency_hz * (float)i /
                      GQ3_TEST_FS_HZ;
        gq3_input[i] = sinf(angle);
    }
    gq3_iir_lowpass_580k(gq3_input, GQ3_TEST_LENGTH, gq3_output);
    for (int i = 0; i < GQ3_TEST_LENGTH; ++i) {
        float angle = 2.0f * GQ3_TEST_PI * frequency_hz * (float)i /
                      GQ3_TEST_FS_HZ;
        sum_cos += gq3_output[i] * cosf(angle);
        sum_sin += gq3_output[i] * sinf(angle);
    }
    return 2.0f * sqrtf(sum_cos * sum_cos + sum_sin * sum_sin) /
           (float)GQ3_TEST_LENGTH;
}

static float gq3_measure_tone_amplitude(const float *samples,
                                        float frequency_hz)
{
    float sum_cos = 0.0f;
    float sum_sin = 0.0f;
    for (int i = 0; i < GQ3_TEST_LENGTH; ++i) {
        float angle = 2.0f * GQ3_TEST_PI * frequency_hz * (float)i /
                      GQ3_TEST_FS_HZ;
        sum_cos += samples[i] * cosf(angle);
        sum_sin += samples[i] * sinf(angle);
    }
    return 2.0f * sqrtf(sum_cos * sum_cos + sum_sin * sum_sin) /
           (float)GQ3_TEST_LENGTH;
}


int main(void)
{
    float impulse[64] = {1.0f};
    float output[64];

    for (int i = 0; i < 64; ++i)
        output[i] = -1.0f;

    arm_fir_f32_lp(impulse, 64, output);

    assert(fabsf(output[0] - 0.002915534889f) < 1e-7f);
    assert(fabsf(output[25] - 0.03702224046f) < 1e-7f);
    assert(fabsf(output[50] - 0.002915534889f) < 1e-7f);
    assert(fabsf(output[51]) < 1e-7f);

    assert(gq3_measure_gain(500000.0f) > 0.989f);
    assert(gq3_measure_gain(500000.0f) < 0.992f);
    assert(gq3_measure_gain(648000.0f) > 0.168f);
    assert(gq3_measure_gain(648000.0f) < 0.172f);
    assert(gq3_measure_gain(748000.0f) < 0.010f);
    assert(gq3_measure_gain(1000000.0f) < 0.000001f);

    {
        const float interference_hz = 547996.3f;
        float fitted_vpk;
        for (int i = 0; i < GQ3_TEST_LENGTH; ++i) {
            float time_s = (float)i / GQ3_TEST_FS_HZ;
            gq3_input[i] = 0.2f +
                0.170f * cosf(2.0f * GQ3_TEST_PI * 25000.0f * time_s) +
                0.054f * sinf(2.0f * GQ3_TEST_PI * 150000.0f * time_s) +
                0.054f * cosf(2.0f * GQ3_TEST_PI * 200000.0f * time_s) +
                0.172f * sinf(2.0f * GQ3_TEST_PI * interference_hz * time_s);
        }
        fitted_vpk = gq3_cancel_sine_tone(
            gq3_input, GQ3_TEST_LENGTH, GQ3_TEST_FS_HZ,
            interference_hz, 0.2f, gq3_output);
        assert(fitted_vpk > 0.171f && fitted_vpk < 0.173f);
        assert(gq3_measure_tone_amplitude(gq3_output,
                                          interference_hz) < 0.0001f);
        assert(fabsf(gq3_measure_tone_amplitude(gq3_output, 25000.0f) -
                     0.170f) < 0.0002f);
        assert(fabsf(gq3_measure_tone_amplitude(gq3_output, 150000.0f) -
                     0.054f) < 0.0002f);
    }

    puts("FIR, GQ3 IIR low-pass, and sine cancellation tests passed");
    return 0;
}
