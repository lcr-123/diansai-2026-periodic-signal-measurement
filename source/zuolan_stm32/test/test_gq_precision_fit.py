"""Precision contracts for off-grid and joint multi-tone final fitting."""

import math
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
APP = ROOT / "MY_APP/g_question1.c"


def solve(matrix):
    size = len(matrix)
    for pivot in range(size):
        best = max(range(pivot, size),
                   key=lambda row: abs(matrix[row][pivot]))
        assert abs(matrix[best][pivot]) > 1e-12
        matrix[pivot], matrix[best] = matrix[best], matrix[pivot]
        inverse = 1.0 / matrix[pivot][pivot]
        matrix[pivot] = [value * inverse for value in matrix[pivot]]
        for row in range(size):
            if row == pivot:
                continue
            factor = matrix[row][pivot]
            matrix[row] = [
                value - factor * pivot_value
                for value, pivot_value in zip(matrix[row], matrix[pivot])
            ]
    return [matrix[row][-1] for row in range(size)]


def joint_fit(samples, frequencies_hz, sampling_hz):
    coefficient_count = 1 + 2 * len(frequencies_hz)
    matrix = [[0.0] * (coefficient_count + 1)
              for _ in range(coefficient_count)]
    for index, sample in enumerate(samples):
        basis = [1.0]
        for frequency_hz in frequencies_hz:
            angle = 2.0 * math.pi * frequency_hz * index / sampling_hz
            basis.extend((math.cos(angle), math.sin(angle)))
        for row in range(coefficient_count):
            matrix[row][-1] += basis[row] * sample
            for column in range(coefficient_count):
                matrix[row][column] += basis[row] * basis[column]
    solution = solve(matrix)
    return [math.hypot(solution[1 + 2 * tone],
                       solution[2 + 2 * tone])
            for tone in range(len(frequencies_hz))]


def choose_fit_frequency(estimates_hz):
    estimate = sorted(estimates_hz)[len(estimates_hz) // 2]
    grid_hz = math.floor(estimate / 500.0 + 0.5) * 500.0
    return grid_hz if abs(estimate - grid_hz) <= 10.0 else estimate


def main():
    assert choose_fit_frequency((25_004.0, 25_006.0, 25_008.0)) == 25_000.0
    assert choose_fit_frequency((10_248.0, 10_250.0, 10_253.0)) == 10_250.0

    fundamental_hz = 10_250.0
    sampling_hz = 10_500.0 * 128.0
    target_frequencies = [fundamental_hz * harmonic
                          for harmonic in (1, 3, 5)]
    target_amplitudes = [0.100, 0.032, 0.020]
    nuisance_hz = 210_000.0
    samples = []
    for index in range(4096):
        value = 0.37
        for frequency_hz, amplitude, phase in zip(
                target_frequencies, target_amplitudes, (0.2, -0.7, 1.1)):
            value += amplitude * math.cos(
                2.0 * math.pi * frequency_hz * index / sampling_hz + phase)
        value += 0.100 * math.sin(
            2.0 * math.pi * nuisance_hz * index / sampling_hz + 0.4)
        samples.append(value)

    fitted = joint_fit(samples, [*target_frequencies, nuisance_hz],
                       sampling_hz)
    assert max(abs(actual - expected)
               for actual, expected in zip(fitted[:3], target_amplitudes)) < 1e-10

    locked_frequencies = [10_500.0 * harmonic for harmonic in (1, 3, 5)]
    locked = joint_fit(samples, [*locked_frequencies, nuisance_hz], sampling_hz)
    assert max(abs(actual - expected)
               for actual, expected in zip(locked[:3], target_amplitudes)) > 0.001

    source = APP.read_text(encoding="utf-8")
    assert "#define GQ_GRID_LOCK_TOLERANCE_HZ           10.0f" in source
    assert "gq_choose_fit_fundamental(" in source
    assert "gq_refine_fit_fundamental(" in source
    assert "gq_fit_tones_joint(fifo_data_long_f" in source
    assert "nuisance_hz, measured, &residual" in source
    assert "gq1_apply_calibration(component_frequency" in source
    print("GQ precision joint-fit contracts passed")


if __name__ == "__main__":
    main()
