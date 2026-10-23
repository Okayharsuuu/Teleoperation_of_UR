#!/usr/bin/env python3
"""imu_drift_demo.py

Why we did not use the IMU for position.

To get position from an accelerometer you integrate twice:
acceleration -> velocity -> position. Any small constant error (bias)
in the acceleration grows with t^2 in position, and random noise grows
too. Even a good sensor sitting perfectly still "moves" away quickly.

This script simulates a device held perfectly still and integrates its
accelerometer readings. Bias and noise values are typical orders of
magnitude for a consumer MEMS accelerometer after gravity removal, not
measured BNO085 numbers.

    python3 imu_drift_demo.py            # table in the terminal
    python3 imu_drift_demo.py --plot     # plus a chart (needs matplotlib)
"""

import argparse

import numpy as np

RATE_HZ = 400
DURATION_S = 30
BIAS_MS2 = 0.02          # residual bias after gravity removal (m/s^2)
NOISE_MS2 = 0.05         # white noise, 1-sigma per sample (m/s^2)
SEED = 1


def simulate(bias, noise, rate=RATE_HZ, duration=DURATION_S, seed=SEED):
    rng = np.random.default_rng(seed)
    dt = 1.0 / rate
    n = int(rate * duration)
    t = np.arange(n) * dt
    true_accel = np.zeros(n)                      # device is not moving
    measured = true_accel + bias + rng.normal(0, noise, n)
    velocity = np.cumsum(measured) * dt
    position = np.cumsum(velocity) * dt
    return t, position


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--plot", action="store_true")
    args = ap.parse_args()

    cases = {
        "noise only": (0.0, NOISE_MS2),
        "bias only": (BIAS_MS2, 0.0),
        "bias + noise": (BIAS_MS2, NOISE_MS2),
    }
    results = {name: simulate(*p) for name, p in cases.items()}

    checkpoints = [1, 2, 5, 10, 20, 30]
    header = "time (s)  " + "".join(f"{name:>16}" for name in cases)
    print("Position error of a device that never moved (cm)\n")
    print(header)
    print("-" * len(header))
    for c in checkpoints:
        idx = int(c * RATE_HZ) - 1
        row = "".join(f"{abs(results[n][1][idx]) * 100:16.1f}" for n in cases)
        print(f"{c:8d}  {row}")

    print(
        "\nAfter just 10 s the estimate is off by about 1 m, and it keeps"
        "\ngrowing with time squared. For teleoperating a probe that has to be"
        "\nplaced precisely, the IMU alone is not usable for position."
        "\nOrientation is different: the BNO085 fuses gyro and accelerometer"
        "\nso its tilt estimate stays anchored to gravity and does not run away."
    )

    if args.plot:
        import matplotlib.pyplot as plt

        for name, (t, pos) in results.items():
            plt.plot(t, pos * 100, label=name)
        plt.xlabel("time (s)")
        plt.ylabel("position error (cm)")
        plt.title("Double-integrating a stationary accelerometer")
        plt.legend()
        plt.grid(alpha=0.3)
        plt.show()


if __name__ == "__main__":
    main()
