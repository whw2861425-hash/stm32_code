"""Fit an approximate D-wheel plant from old RPM/permille VOFA data.

Read-only on the capture. Estimates do not validate the current RTOS firmware,
the other motors, loaded operation, or the disconnected voltage measurement.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np


def segments(source):
    with source.open(encoding="utf-8-sig", newline="") as stream:
        rows = np.array(list(csv.reader(stream))[1:], dtype=float)
    if rows.shape[1] != 32 or not np.isfinite(rows).all():
        raise ValueError("Expected finite 32-channel RPM/permille data")
    active = rows[:, 19] != 0
    starts = np.flatnonzero(active & ~np.r_[False, active[:-1]])
    ends = np.flatnonzero(active & ~np.r_[active[1:], False]) + 1
    runs = [rows[start:end] for start, end in zip(starts, ends)]
    if len(runs) != 6 or any(len(r) != 250 for r in runs):
        raise ValueError("Expected the six original D-wheel five-second runs")
    return runs


def basis(run, tau, delay):
    # Interpolate 50Hz committed PWM; the effective delay also absorbs timing
    # alignment and the old 10ms speed averaging. This cannot identify each
    # physical source of delay separately.
    t = run[:, 0] - run[0, 0]
    fine = np.arange(0, t[-1] + .001, .001)
    pwm = np.interp(fine - delay, t, run[:, 23], left=0)
    decay = np.exp(-.001 / tau)
    output = np.zeros((len(fine), 2))
    for k in range(1, len(fine)):
        output[k, 0] = decay * output[k - 1, 0] + (1 - decay) * pwm[k - 1]
        output[k, 1] = decay * output[k - 1, 1] - (1 - decay) * np.sign(pwm[k - 1])
    return np.column_stack([np.interp(t, fine, output[:, i]) for i in range(2)])


def settling(t, values, target, fraction):
    outside = np.flatnonzero(np.abs(values - target) > abs(target) * fraction)
    after = int(outside[-1]) + 1 if outside.size else 0
    # Require a useful remaining observation window, not one final sample.
    return float(t[after]) if after < len(t) and t[-1] - t[after] >= .5 else None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    digest = hashlib.sha256(args.source.read_bytes()).hexdigest()
    if digest != "bc77f831c0e952c33409bc4ca035d6d58b70e71faa89da489f0c4b24da3661d7":
        raise ValueError("Capture differs from the archived high-speed analysis")
    runs = segments(args.source)
    # Fit +300 and two -300 traces; reserve -350/-380/-390 for validation.
    train_y = np.concatenate([r[:, 21] for r in runs[:3]])
    best = None
    for tau in np.linspace(.002, .15, 50):
        for delay in np.linspace(0, .03, 7):
            matrix = np.concatenate([basis(r, tau, delay) for r in runs[:3]])
            coefficients = np.linalg.lstsq(matrix, train_y, rcond=None)[0]
            if coefficients[1] < 0:
                coefficients = np.array([np.dot(matrix[:, 0], train_y) /
                                         np.dot(matrix[:, 0], matrix[:, 0]), 0])
            if coefficients[0] <= 0:
                continue
            rmse = float(np.sqrt(np.mean((matrix @ coefficients - train_y) ** 2)))
            if best is None or rmse < best[0]:
                best = rmse, float(tau), float(delay), coefficients
    rmse, tau, delay, coefficients = best
    metrics = []
    for index, r in enumerate(runs):
        predicted = basis(r, tau, delay) @ coefficients
        t = r[:, 0] - r[0, 0]
        metrics.append({"target_rpm": float(r[0, 19]),
                        "role": "fit" if index < 3 else "validation",
                        "raw_prediction_rmse_rpm": float(np.sqrt(np.mean(
                            (predicted - r[:, 21]) ** 2))),
                        "measured_filtered_settle_5pct_s": settling(t, r[:, 22], r[0, 19], .05),
                        "measured_filtered_settle_2pct_s": settling(t, r[:, 22], r[0, 19], .02)})
    result = {"source": str(args.source.resolve()), "sha256": digest,
              "model": "dv/dt=(gain*pwm_permille-friction*sign(pwm)-v)/tau, delayed PWM",
              "gain_rpm_per_permille": float(coefficients[0]),
              "friction_rpm": float(coefficients[1]),
              "effective_tau_s": tau, "effective_delay_s": delay,
              "training_raw_rmse_rpm": rmse, "runs": metrics,
              "limitations": "Old D-wheel no-load data only; 50Hz timing, 10ms averaging and interpolation confound delay. Not current firmware or hardware validation."}
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n",
                           encoding="utf-8")
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
