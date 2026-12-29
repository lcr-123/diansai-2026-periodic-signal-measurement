"""Regression contracts for G-question coarse grouping and interference edge."""

import math
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
APP = ROOT / "MY_APP/g_question1.c"


def select_group(peaks, tolerance_hz=1_000.0, maximum_components=3):
    """Mirror the component-count-first ordering used by the firmware."""
    best = ()
    best_energy = 0.0
    for base_hz, base_vpk in peaks:
        group = [(base_hz, base_vpk, 1)]
        for frequency_hz, amplitude_vpk in peaks:
            if frequency_hz == base_hz or len(group) >= maximum_components:
                continue
            harmonic = round(frequency_hz / base_hz)
            if not 2 <= harmonic <= 20:
                continue
            if abs(frequency_hz - base_hz * harmonic) > tolerance_hz:
                continue
            if any(item[2] == harmonic for item in group):
                continue
            group.append((frequency_hz, amplitude_vpk, harmonic))
        energy = sum(item[1] for item in group)
        if len(group) >= 2 and (
            len(group) > len(best)
            or (len(group) == len(best) and energy > best_energy)
        ):
            best = tuple(group)
            best_energy = energy
    return best


def probe_missing_harmonic(selected, tones, maximum_harmonic=14,
                           maximum_hz=520_000.0, relative_threshold=0.03):
    if not 2 <= len(selected) < 3:
        return selected
    fundamental_hz = round(
        sum(frequency / harmonic * amplitude
            for frequency, amplitude, harmonic in selected)
        / sum(amplitude for _, amplitude, _ in selected)
        / 500.0
    ) * 500.0
    existing = {harmonic for _, _, harmonic in selected}
    threshold = max(
        0.0005,
        max(amplitude for _, amplitude, _ in selected) * relative_threshold,
    )
    candidates = []
    for harmonic in range(2, maximum_harmonic + 1):
        frequency_hz = fundamental_hz * harmonic
        if frequency_hz > maximum_hz:
            break
        if harmonic in existing:
            continue
        amplitude_vpk = tones.get(frequency_hz, 0.0)
        if amplitude_vpk >= threshold:
            candidates.append((frequency_hz, amplitude_vpk, harmonic))
    if candidates:
        selected = (*selected, max(candidates, key=lambda item: item[1]))
    return tuple(sorted(selected))


def measure_tone_amplitude(samples, frequency_hz, sampling_hz):
    cosine_sum = 0.0
    sine_sum = 0.0
    for index, sample in enumerate(samples):
        angle = 2.0 * math.pi * frequency_hz * index / sampling_hz
        cosine_sum += sample * math.cos(angle)
        sine_sum += sample * math.sin(angle)
    scale = 2.0 / len(samples)
    return math.hypot(cosine_sum * scale, sine_sum * scale)


def measure_tone_least_squares(samples, frequency_hz, sampling_hz):
    sample_count = float(len(samples))
    sum_sample = 0.0
    sum_cos = 0.0
    sum_sin = 0.0
    sum_cos2 = 0.0
    sum_sin2 = 0.0
    sum_cos_sin = 0.0
    sum_sample_cos = 0.0
    sum_sample_sin = 0.0
    for index, sample in enumerate(samples):
        angle = 2.0 * math.pi * frequency_hz * index / sampling_hz
        cosine = math.cos(angle)
        sine = math.sin(angle)
        sum_sample += sample
        sum_cos += cosine
        sum_sin += sine
        sum_cos2 += cosine * cosine
        sum_sin2 += sine * sine
        sum_cos_sin += cosine * sine
        sum_sample_cos += sample * cosine
        sum_sample_sin += sample * sine
    centered_cos2 = sum_cos2 - sum_cos * sum_cos / sample_count
    centered_sin2 = sum_sin2 - sum_sin * sum_sin / sample_count
    centered_cos_sin = sum_cos_sin - sum_cos * sum_sin / sample_count
    centered_sample_cos = (
        sum_sample_cos - sum_sample * sum_cos / sample_count)
    centered_sample_sin = (
        sum_sample_sin - sum_sample * sum_sin / sample_count)
    determinant = centered_cos2 * centered_sin2 - centered_cos_sin ** 2
    cosine_v = (
        centered_sample_cos * centered_sin2
        - centered_sample_sin * centered_cos_sin) / determinant
    sine_v = (
        centered_sample_sin * centered_cos2
        - centered_sample_cos * centered_cos_sin) / determinant
    return math.hypot(cosine_v, sine_v)


def refine_tone_frequency(samples, sampling_hz, initial_hz):
    frequency_hz = initial_hz
    step_hz = sampling_hz / len(samples) * 0.5
    for _ in range(4):
        left = measure_tone_amplitude(samples, frequency_hz - step_hz,
                                      sampling_hz)
        center = measure_tone_amplitude(samples, frequency_hz, sampling_hz)
        right = measure_tone_amplitude(samples, frequency_hz + step_hz,
                                       sampling_hz)
        denominator = left - 2.0 * center + right
        if abs(denominator) <= 1e-10:
            break
        offset = 0.5 * (left - right) / denominator
        frequency_hz += max(-1.0, min(1.0, offset)) * step_hz
        step_hz *= 0.25
    return frequency_hz


def alias_frequency(frequency_hz, sampling_hz):
    folded = frequency_hz % sampling_hz
    return sampling_hz - folded if folded > sampling_hz * 0.5 else folded

def reference_harmonics(interference_hz, base_hz=25_000.0,
                        harmonics=(1, 6, 8), reference_k=128):
    alias_hz = alias_frequency(interference_hz, base_hz * reference_k)
    guard_hz = base_hz * 0.5
    return tuple(harmonic for harmonic in harmonics
                 if abs(alias_hz - base_hz * harmonic) >= guard_hz)

def needs_reference_hybrid(interference_hz, harmonics=(1, 6, 8)):
    safe_harmonics = reference_harmonics(interference_hz,
                                         harmonics=harmonics)
    return 0 < len(safe_harmonics) < len(harmonics)




def select_final_k(interference_hz, base_hz=25_000.0,
                   harmonics=(1, 6, 8)):
    selected_k = 128
    best_distance = -1.0
    for candidate_k in (64, 115, 96, 128):
        sampling_hz = base_hz * candidate_k
        alias_hz = alias_frequency(interference_hz, sampling_hz)
        distance = min(abs(alias_hz - base_hz * harmonic)
                       for harmonic in harmonics)
        distance = min(distance, alias_hz,
                       sampling_hz * 0.5 - alias_hz)
        if distance >= best_distance:
            selected_k = candidate_k
            best_distance = distance
    return selected_k, best_distance


def main():
    peaks = (
        (447_997.0, 0.1144),
        (25_000.0, 0.0661),
        (150_000.0, 0.0212),
        (200_000.0, 0.0212),
    )
    selected = select_group(peaks)
    assert [item[2] for item in selected] == [1, 6, 8], selected

    image_groups = (
        (
            {10_500.0: 0.045, 31_500.0: 0.0225, 52_500.0: 0.0125},
            ((10_500.0, 0.045, 1), (31_500.0, 0.0225, 3)),
            [1, 3, 5],
        ),
        (
            {62_500.0: 0.090, 187_500.0: 0.035, 312_500.0: 0.015},
            ((62_500.0, 0.090, 1), (187_500.0, 0.035, 3)),
            [1, 3, 5],
        ),
        (
            {87_500.0: 0.055, 262_500.0: 0.0275, 437_500.0: 0.0175},
            ((87_500.0, 0.055, 1), (262_500.0, 0.0275, 3)),
            [1, 3, 5],
        ),
        (
            {112_500.0: 0.075, 225_000.0: 0.025, 450_000.0: 0.0125},
            ((112_500.0, 0.075, 1), (225_000.0, 0.025, 2)),
            [1, 2, 4],
        ),
        (
            {137_500.0: 0.048, 275_000.0: 0.024, 412_500.0: 0.012},
            ((137_500.0, 0.048, 1), (275_000.0, 0.024, 2)),
            [1, 2, 3],
        ),
        (
            {162_500.0: 0.060, 325_000.0: 0.035, 487_500.0: 0.020},
            ((162_500.0, 0.060, 1), (325_000.0, 0.035, 2)),
            [1, 2, 3],
        ),
        (
            {247_500.0: 0.080, 495_000.0: 0.025},
            ((247_500.0, 0.080, 1), (495_000.0, 0.025, 2)),
            [1, 2],
        ),
    )
    for tones, initial, expected_harmonics in image_groups:
        completed = probe_missing_harmonic(initial, tones)
        assert [item[2] for item in completed] == expected_harmonics
        assert max(tones) <= 520_000.0

    sample_hz = 65_000_000.0
    bin_hz = sample_hz / 4096.0
    first_bin = math.floor(1_000_000.0 / bin_hz)
    assert first_bin * bin_hz < 1_000_000.0
    assert (first_bin + 0.5) * bin_hz >= 1_000_000.0

    # K=96 puts 25 kHz between FFT bins. Independent interpolation biased
    # the base by about 30 Hz while H6/H8 still located their true grid.
    k96_peaks_hz = (25_030.4, 150_000.0, 200_000.0)
    harmonics = (1, 6, 8)
    fundamental_estimates = sorted(
        frequency / harmonic
        for frequency, harmonic in zip(k96_peaks_hz, harmonics)
    )
    coherent_fundamental_hz = fundamental_estimates[1]
    assert math.isclose(coherent_fundamental_hz, 25_000.0, abs_tol=0.1)
    assert abs(k96_peaks_hz[0] - coherent_fundamental_hz) > 30.0

    # Final-frame peak interpolation can move the common estimate a few hertz.
    # The accepted waveform is defined on a 500 Hz grid, so refitting must use
    # that grid instead of allowing frame-to-frame phase and amplitude drift.
    drifting_fundamentals_hz = (25_004.0, 25_006.0, 25_008.0)
    drifting_median_hz = sorted(drifting_fundamentals_hz)[1]
    locked_fundamental_hz = math.floor(
        drifting_median_hz / 500.0 + 0.5) * 500.0
    assert drifting_median_hz == 25_006.0
    assert locked_fundamental_hz == 25_000.0

    k115_sampling_hz = 25_000.0 * 115.0
    projection_amplitudes = []
    fitted_amplitudes = []
    for phase in (0.0, 0.8, 1.6, 2.4):
        samples = [
            0.25 + 0.100 * math.cos(
                2.0 * math.pi * 25_000.0 * index / k115_sampling_hz
                + phase)
            for index in range(4096)
        ]
        sample_mean = sum(samples) / len(samples)
        projection_amplitudes.append(measure_tone_amplitude(
            [sample - sample_mean for sample in samples],
            25_000.0, k115_sampling_hz))
        fitted_amplitudes.append(measure_tone_least_squares(
            samples, 25_000.0, k115_sampling_hz))
    assert max(projection_amplitudes) - min(projection_amplitudes) > 0.0003
    assert max(abs(amplitude - 0.100) for amplitude in fitted_amplitudes) < 1e-9

    interference_hz = 5_000_000.0
    mixed_samples = [
        0.100 * math.cos(2.0 * math.pi * 25_000.0 * index / sample_hz)
        + 0.032 * math.sin(2.0 * math.pi * 150_000.0 * index / sample_hz)
        + 0.032 * math.cos(2.0 * math.pi * 200_000.0 * index / sample_hz)
        + 0.100 * math.sin(2.0 * math.pi * interference_hz * index /
                           sample_hz)
        for index in range(4096)
    ]
    initial_interference_hz = round(interference_hz / bin_hz) * bin_hz
    refined_interference_hz = refine_tone_frequency(
        mixed_samples, sample_hz, initial_interference_hz)
    assert abs(initial_interference_hz - interference_hz) > 1_000.0
    assert abs(refined_interference_hz - interference_hz) < 20.0

    blind_frequency_hz = 9_400_000.0
    for old_k in (64, 96, 128):
        assert math.isclose(
            alias_frequency(blind_frequency_hz, 25_000.0 * old_k),
            200_000.0,
        )
    assert alias_frequency(blind_frequency_hz, 25_000.0 * 115) == 775_000.0
    assert select_final_k(blind_frequency_hz)[0] == 115
    assert reference_harmonics(blind_frequency_hz) == (1, 6)
    assert needs_reference_hybrid(blind_frequency_hz)
    assert not needs_reference_hybrid(5_000_000.0)
    full_band_worst_distance = min(
        select_final_k(float(frequency_hz))[1]
        for frequency_hz in range(1_000_000, 10_000_001, 500)
    )
    assert full_band_worst_distance >= 125_000.0

    # Tone magnitudes must not use power averaging: leakage outliers make
    # sqrt(mean(A^2)) positively biased under strong interference.
    frame_amplitudes = [0.1000, 0.1001, 0.1002, 0.1020]
    ordered = sorted(frame_amplitudes)
    median_amplitude = 0.5 * (ordered[1] + ordered[2])
    power_amplitude = math.sqrt(sum(a * a for a in frame_amplitudes) / 4.0)
    assert median_amplitude < power_amplitude

    source = APP.read_text(encoding="utf-8")
    assert "group_count > best_count" in source
    assert "group_count == best_count" in source
    assert "floorf(GQ_INTERFERENCE_MIN_HZ / bin_hz)" in source
    assert "gq_choose_fit_fundamental(" in source
    assert "#define GQ_GRID_LOCK_TOLERANCE_HZ           10.0f" in source
    assert "gq_refine_fit_fundamental(" in source
    assert "gq_median(amplitude_values[component]" in source
    assert "amplitude_power" not in source
    assert "centered_cos2 = sum_cos2 -" in source
    assert "centered_sample_cos = sum_sample_cos -" in source
    assert "gq_alias_frequency(\n                g_diagnostics.interference_hz" in source
    assert "gq_refine_tone_frequency(" in source
    assert "peak_bin * bin_hz, &g_diagnostics.interference_vpk" in source
    assert "gq_fit_tones_joint(fifo_data_long_f" in source
    assert "nuisance_hz, measured, &residual" in source
    assert "#define GQ_FINAL_RATE_COUNT                  4U" in source
    assert "#define GQ_ESCAPE_RATE_K                   115U" in source
    assert "g_diagnostics.selected_k == GQ_ESCAPE_RATE_K" in source
    assert "gq_final_fit(&accepted, GQ_RATE_K2, &reference)" in source
    assert "reference_components > 0U &&" in source
    assert "reference_components < accepted.component_count" in source
    assert "GHYBRID referenceK=%u merged=%u" in source
    assert "GQ_RATE_K0, GQ_ESCAPE_RATE_K, GQ_RATE_K1, GQ_RATE_K2" in source
    assert "rate < GQ_FINAL_RATE_COUNT" in source
    assert "sampling_hz * 0.5f - alias_hz < minimum_distance" in source
    print("GQ3 candidate, coherent-phase, and robust-amplitude contracts passed")


if __name__ == "__main__":
    main()
