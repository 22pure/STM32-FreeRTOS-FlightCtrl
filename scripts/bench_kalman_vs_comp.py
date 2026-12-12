#!/usr/bin/env python3
"""
Phase 3 Hardware Benchmark:
  Side-by-side 1st-Order Complementary Filter vs 2-State 1D Kalman Filter
  running on the REAL 72MHz no-FPU STM32F103C8T6 Cortex-M3, timed by DWT->CYCCNT.

Injects a realistic 200Hz IMU stream:
  - True attitude: 0 deg -> sinusoidal maneuver -> 0 deg
  - Accelerometer vibration noise: sigma = 1.2 deg
  - Uncalibrated thermal gyro bias step: +12.0 deg/s injected at t = 2.0 s

Proves on real hardware:
  1. Exact Cortex-M3 no-FPU compute cost (CPU cycles & microseconds) of both filters
  2. Complementary filter suffers theoretical steady-state lag: (alpha/(1-alpha))*bias*dt = +2.94 deg
  3. 2-State Kalman filter tracks the +12.0 deg/s thermal bias online and drives steady-state error -> ~0.0 deg!
"""

import math
import os
import random
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from hil_sim import BinaryProtocolLink, MODE_SILENT, pack_frame

CMD_FILTER_BENCH = 0x08


def main() -> None:
    print("=" * 72)
    print("  Phase 3 Hardware Benchmark: 2-State 1D Kalman vs Complementary Filter")
    print("  Target MCU: STM32F103C8T6 (Cortex-M3 @ 72 MHz, NO FPU, Debug -O0)")
    print("=" * 72)

    dt = 0.005  # 200 Hz
    steps = 1600  # 8.0 s
    rng = random.Random(123)

    t_list, true_ang, acc_ang = [], [], []
    comp_ang, kf_ang, kf_bias, true_bias = [], [], [], []
    comp_us_list, kf_us_list = [], []

    link = BinaryProtocolLink("COM3", 921600)
    try:
        link.set_mode(MODE_SILENT)
        for k in range(steps):
            t = k * dt
            # Smooth 1 full cycle maneuver during 0.5..2.5s (returns smoothly to 0 deg),
            # then steady hover 0 deg while +12 deg/s thermal gyro drift hits @ 2.5s
            if 0.5 <= t < 2.5:
                ang = 25.0 * math.sin(2.0 * math.pi * 0.5 * (t - 0.5))
                rate = 25.0 * 2.0 * math.pi * 0.5 * math.cos(2.0 * math.pi * 0.5 * (t - 0.5))
            else:
                ang = 0.0
                rate = 0.0

            bias = 12.0 if t >= 2.5 else 0.0
            meas_acc = ang + rng.gauss(0.0, 1.2)
            meas_gyro = rate + bias + rng.gauss(0.0, 0.35)

            req = struct.pack("<fffI", meas_acc, meas_gyro, dt, 1 if k == 0 else 0)
            link.ser.write(pack_frame(CMD_FILTER_BENCH, req))
            _, rsp = link.recv_frame(CMD_FILTER_BENCH, timeout_s=0.3)
            c_ang, k_ang, k_bias, c_cyc, k_cyc, _ = struct.unpack("<fffIII", rsp)

            t_list.append(t)
            true_ang.append(ang)
            acc_ang.append(meas_acc)
            comp_ang.append(c_ang)
            kf_ang.append(k_ang)
            kf_bias.append(k_bias)
            true_bias.append(bias)
            comp_us_list.append(c_cyc / 72.0)
            kf_us_list.append(k_cyc / 72.0)
    finally:
        link.close()

    # Compute steady-state error under +12 deg/s thermal bias (t = 5.0..8.0 s)
    ss_idx = [i for i, t in enumerate(t_list) if t >= 5.0]
    comp_ss_err = sum(comp_ang[i] - true_ang[i] for i in ss_idx) / len(ss_idx)
    kf_ss_err = sum(kf_ang[i] - true_ang[i] for i in ss_idx) / len(ss_idx)
    kf_bias_final = sum(kf_bias[i] for i in ss_idx[-100:]) / 100.0

    # Compute RMSE across full 8s run
    comp_rmse = math.sqrt(sum((comp_ang[i] - true_ang[i]) ** 2 for i in range(steps)) / steps)
    kf_rmse = math.sqrt(sum((kf_ang[i] - true_ang[i]) ** 2 for i in range(steps)) / steps)

    # Use median/trimmed mean to exclude occasional SysTick interrupts inside DWT window
    c_sorted = sorted(comp_us_list)
    k_sorted = sorted(kf_us_list)
    c_med = c_sorted[len(c_sorted) // 2]
    k_med = k_sorted[len(k_sorted) // 2]
    c_p95 = c_sorted[int(len(c_sorted) * 0.95)]
    k_p95 = k_sorted[int(len(k_sorted) * 0.95)]

    print("\n------------ STM32F103 (72MHz 无 FPU) 同台实测对比 ------------")
    print(f"  {'Metric':<30} | {'1st-Order Comp':>16} | {'2-State Kalman':>16}")
    print("-" * 72)
    print(f"  {'Single-Axis DWT Median (us)':<30} | {c_med:>13.2f} us | {k_med:>13.2f} us")
    print(f"  {'Single-Axis DWT P95 (us)':<30} | {c_p95:>13.2f} us | {k_p95:>13.2f} us")
    print(f"  {'200Hz CPU Share (1-axis)':<30} | {c_med/50.0:>14.2f} % | {k_med/50.0:>14.2f} %")
    print(f"  {'Steady Err (+12dps drift)':<30} | {comp_ss_err:>+12.2f} deg | {kf_ss_err:>+12.2f} deg")
    print(f"  {'Full-Run Angle RMSE':<30} | {comp_rmse:>12.2f} deg | {kf_rmse:>12.2f} deg")
    print(f"  {'Online Gyro Bias Estimate':<30} | {'N/A (no state)':>16} | {kf_bias_final:>+10.2f} dps")
    print("-" * 72)

    # Save comparison figure
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    out_path = os.path.join("docs", "assets", "kalman_vs_complementary.png")
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    fig, axes = plt.subplots(3, 1, figsize=(11, 8.0), sharex=True)
    fig.suptitle(
        "STM32F103 (72MHz, No FPU) Hardware Benchmark: 2-State 1D Kalman vs Complementary Filter",
        fontsize=12.5,
        fontweight="bold",
    )

    ax = axes[0]
    ax.plot(t_list, acc_ang, color="#bbbbbb", alpha=0.55, linewidth=0.8, label="Noisy Accel Angle (sigma=1.2 deg)")
    ax.plot(t_list, true_ang, "k--", linewidth=1.2, label="Ground-Truth Angle (deg)")
    ax.plot(t_list, comp_ang, color="#d95f02", linewidth=1.6,
            label=f"Complementary (alpha=0.98) -> SS Err = {comp_ss_err:+.2f} deg")
    ax.plot(t_list, kf_ang, color="#1f77b4", linewidth=2.0,
            label=f"2-State Kalman -> SS Err = {kf_ss_err:+.2f} deg")
    ax.axvline(2.5, color="#d62728", linestyle=":", linewidth=1.3, label="+12 deg/s Thermal Gyro Drift Injected")
    ax.set_ylabel("Angle (deg)")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right", fontsize=8.5)

    ax = axes[1]
    ax.plot(t_list, true_bias, "k--", linewidth=1.4, label="True Thermal Gyro Bias (+12.0 deg/s)")
    ax.plot(t_list, kf_bias, color="#2ca02c", linewidth=2.0,
            label=f"Kalman Online Bias Estimate (Converged = {kf_bias_final:+.2f} deg/s)")
    ax.set_ylabel("Gyro Bias (deg/s)")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="lower right", fontsize=9)

    ax = axes[2]
    ax.plot(t_list, comp_us_list, color="#d95f02", alpha=0.85, linewidth=1.1,
            label=f"Complementary DWT Compute (Median={c_med:.2f} us, P95={c_p95:.2f} us)")
    ax.plot(t_list, kf_us_list, color="#1f77b4", alpha=0.85, linewidth=1.1,
            label=f"2-State Kalman DWT Compute (Median={k_med:.2f} us, P95={k_p95:.2f} us)")
    ax.set_ylabel("MCU Time (us)")
    ax.set_xlabel("Time (s)  [200 Hz / dt = 5 ms, Debug -O0 on Cortex-M3]")
    ax.set_ylim(0, max(k_p95 * 1.8, 40))
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right", fontsize=9)

    plt.tight_layout()
    plt.savefig(out_path, dpi=160)
    print(f"[PLOT] Saved Kalman vs Complementary figure -> {out_path}")


if __name__ == "__main__":
    main()
