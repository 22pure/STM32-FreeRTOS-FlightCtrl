#!/usr/bin/env python3
"""
Real-time 6-channel IMU complementary filter waveform viewer (VOFA+ FireWater compatible).

Usage:
    python scripts/imu_live_plot.py --port COM3 --baud 921600
"""

import argparse
from collections import deque
import sys
import serial


def main() -> None:
    parser = argparse.ArgumentParser(description="STM32 MPU6050 200Hz Complementary Filter Live Plotter")
    parser.add_argument("--port", default="COM3", help="Serial port (default: COM3)")
    parser.add_argument("--baud", type=int, default=921600, help="Baud rate (default: 921600)")
    parser.add_argument("--window", type=int, default=300, help="Visible samples @ 50Hz (default: 300 = 6s)")
    args = parser.parse_args()

    try:
        import matplotlib.pyplot as plt
        from matplotlib.animation import FuncAnimation
    except ImportError:
        print("未检测到 matplotlib，请先运行: pip install matplotlib")
        print("或者直接用 VOFA+ 打开 COM3 @ 921600 bps，引擎选择 FireWater 即可看波形！")
        sys.exit(1)

    ser = serial.Serial(args.port, args.baud, timeout=0.02)
    ser.reset_input_buffer()

    n = args.window
    x = list(range(n))
    roll_acc = deque([0.0] * n, maxlen=n)
    roll_gyro = deque([0.0] * n, maxlen=n)
    roll_filt = deque([0.0] * n, maxlen=n)
    pitch_acc = deque([0.0] * n, maxlen=n)
    pitch_gyro = deque([0.0] * n, maxlen=n)
    pitch_filt = deque([0.0] * n, maxlen=n)

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    fig.suptitle(f"STM32F103 + FreeRTOS 200Hz Attitude Estimation: 2-State Kalman vs Complementary ({args.port} @ {args.baud})", fontsize=11.5)

    l_ra, = ax1.plot(x, roll_acc, label="Roll Accel (noisy)", alpha=0.45, linewidth=1.0)
    l_rg, = ax1.plot(x, roll_gyro, label="Roll Complementary (alpha=0.98)", linestyle="--", linewidth=1.3)
    l_rf, = ax1.plot(x, roll_filt, label="Roll 2-State Kalman (primary)", linewidth=2.0)
    ax1.set_ylabel("Roll (deg)")
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="upper left")

    l_pa, = ax2.plot(x, pitch_acc, label="Pitch Accel (noisy)", alpha=0.45, linewidth=1.0)
    l_pg, = ax2.plot(x, pitch_gyro, label="Pitch Complementary (alpha=0.98)", linestyle="--", linewidth=1.3)
    l_pf, = ax2.plot(x, pitch_filt, label="Pitch 2-State Kalman (primary)", linewidth=2.0)
    ax2.set_ylabel("Pitch (deg)")
    ax2.set_xlabel("Samples (50 Hz)")
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="upper left")

    def update(_frame):
        updated = False
        while ser.in_waiting:
            raw = ser.readline().decode("utf-8", errors="ignore").strip()
            parts = raw.split(",")
            if len(parts) != 6:
                continue
            try:
                vals = [float(p) for p in parts]
            except ValueError:
                continue
            roll_acc.append(vals[0])
            roll_gyro.append(vals[1])
            roll_filt.append(vals[2])
            pitch_acc.append(vals[3])
            pitch_gyro.append(vals[4])
            pitch_filt.append(vals[5])
            updated = True

        if updated:
            l_ra.set_ydata(roll_acc)
            l_rg.set_ydata(roll_gyro)
            l_rf.set_ydata(roll_filt)
            l_pa.set_ydata(pitch_acc)
            l_pg.set_ydata(pitch_gyro)
            l_pf.set_ydata(pitch_filt)
            ax1.relim()
            ax1.autoscale_view(scalex=False, scaley=True)
            ax2.relim()
            ax2.autoscale_view(scalex=False, scaley=True)
        return l_ra, l_rg, l_rf, l_pa, l_pg, l_pf

    ani = FuncAnimation(fig, update, interval=30, blit=False, cache_frame_data=False)
    try:
        plt.tight_layout()
        plt.show()
    finally:
        ser.close()


if __name__ == "__main__":
    main()
