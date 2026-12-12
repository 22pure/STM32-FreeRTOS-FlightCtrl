#!/usr/bin/env python3
"""
Phase 2 End-to-End Hardware Verification:
  1. Clear W25Q64 Flash cleanly
  2. Run Armed 200Hz HIL flight -> inject catastrophic wind gust -> exceed 55 deg tilt limit
  3. STM32 trips FAILSAFE latch, zeros u_cmd, and executes Crash Tail Flush (partial <256B page)
  4. Perform REAL HARDWARE MCU RESET via ST-Link SWD
  5. Verify boot-time filesystem-less write-pointer recovery (write_addr preserved, NOT reset to 0!)
  6. Dump & CRC16-verify accident records directly from physical W25Q64 and plot replay figure!
"""

import math
import os
import random
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from hil_sim import (
    BinaryProtocolLink,
    FC_FAULT_TILT_LIMIT,
    FC_STATE_FAILSAFE,
    MODE_HIL_SIM,
    MODE_SILENT,
    FAULT_NAMES,
    STATE_NAMES,
)
from blackbox_tool import clear_log, dump_records, query_status

PROG_CLI = r"C:\Users\lyx\AppData\Local\stm32cube\bundles\programmer\2.24.0+st.1\bin\STM32_Programmer_CLI.exe"


def save_crash_replay_plot(recs: list, out_path: str) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    seq = [r["seq"] for r in recs]
    t_s = [i * 0.005 for i in range(len(recs))]
    target = [r["target_deg"] for r in recs]
    angle = [r["angle_deg"] for r in recs]
    u_cmd = [r["u_cmd"] for r in recs]
    fs_idx = next((i for i, r in enumerate(recs) if "FAILSAFE" in r["flags"]), None)

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10.5, 6.2), sharex=True)
    fig.suptitle(
        "Post-Reset W25Q64 Blackbox Accident Replay (Crash Tail Flush + Boot Pointer Recovery)",
        fontsize=12.5,
        fontweight="bold",
    )

    ax1.plot(t_s, target, "k--", linewidth=1.2, label="Target Angle (deg)")
    ax1.plot(t_s, angle, color="#1f77b4", linewidth=2.0, label="Recovered Pitch Angle from W25Q64 (deg)")
    ax1.axhline(55.0, color="#d62728", linestyle=":", linewidth=1.4, label="Hard Safety Tilt Limit (+55 deg)")
    if fs_idx is not None:
        ax1.axvline(t_s[fs_idx], color="#d62728", linestyle="--", linewidth=1.5,
                    label=f"FAILSAFE Trip & Crash Flush (seq={seq[fs_idx]}, angle={angle[fs_idx]:.1f} deg)")
        ax1.scatter([t_s[fs_idx]], [angle[fs_idx]], color="#d62728", s=65, zorder=5)
    ax1.set_ylabel("Pitch Angle (deg)")
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="upper left", fontsize=8.8)

    ax2.plot(t_s, u_cmd, color="#2ca02c", linewidth=1.8, label="Recovered Control Output u_cmd [-1, 1]")
    if fs_idx is not None:
        ax2.axvline(t_s[fs_idx], color="#d62728", linestyle="--", linewidth=1.5)
        ax2.annotate(
            "Instant u_cmd = 0.0\n(FAILSAFE Latched + Flushed to W25Q64)",
            xy=(t_s[fs_idx], 0.0),
            xytext=(max(0.05, t_s[fs_idx] - 0.38), -0.55),
            arrowprops=dict(arrowstyle="->", color="#d62728", lw=1.3),
            fontsize=9,
            color="#b71c1c",
            fontweight="bold",
        )
    ax2.set_ylabel("Control u_cmd")
    ax2.set_xlabel("Flight Time Recovered from Physical W25Q64 After MCU Hard Reset (s)")
    ax2.set_ylim(-1.15, 1.15)
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="upper left", fontsize=8.8)

    plt.tight_layout()
    plt.savefig(out_path, dpi=160)
    print(f"[PLOT] Saved post-reset crash replay figure -> {out_path}")


def main() -> None:
    print("=" * 70)
    print("  Phase 2 Hardware Test: Crash Tail Flush + Real MCU Reset Recovery")
    print("=" * 70)

    link = BinaryProtocolLink("COM3", 921600)
    try:
        link.set_mode(MODE_SILENT)
        print("[1/6] Clearing W25Q64 circular ring sectors...")
        assert clear_log(link), "W25Q64 clear failed!"
        st0 = query_status(link)
        print(f"      Cleared OK: JEDEC=0x{st0['jedec_id']:06X}, write_addr=0x{st0['write_addr']:06X}")

        link.set_mode(MODE_HIL_SIM)
        link.clear_fault()
        assert link.arm(), "ARM failed!"
        link.set_pid(6.5, 0.014, 0.040, 0.00045, 250.0)

        # Simulate flight: hold +20 deg, then inject catastrophic +0.55 N*m rollover gust at t=0.45s
        J, tau_max, b_damp, tau_m = 0.005, 0.20, 0.004, 0.015
        dt = 0.005
        rng = random.Random(7)
        angle_rad = 0.0
        rate_rad = 0.0
        u_act = 0.0

        print("[2/6] Running Armed HIL flight with catastrophic wind-gust rollover injection...")
        trip_step = None
        for k in range(300):
            t = k * dt
            target_deg = 20.0 if t >= 0.15 else 0.0
            dist_nm = 0.55 if t >= 0.45 else 0.0  # Exceeds actuator max torque -> inevitable rollover >55 deg

            angle_deg = math.degrees(angle_rad)
            rate_dps = math.degrees(rate_rad)
            meas_angle = angle_deg + rng.gauss(0.0, 0.06)
            meas_rate = rate_dps + rng.gauss(0.0, 0.40)

            _, u_cmd, _, _, _, _, _ = link.hil_step(k, target_deg, meas_angle, meas_rate, dt, reset=(k == 0))

            if meas_angle > 55.0:
                trip_step = k
                print(f"      Rollover triggered at step k={k} (non-page-aligned mod8={k % 8}), "
                      f"angle={meas_angle:.2f} deg -> STM32 returned u_cmd={u_cmd:.3f}")
                assert abs(u_cmd) < 1e-6, "u_cmd must be 0.0 immediately on rollover!"
                break

            sub = 4
            h = dt / sub
            for _ in range(sub):
                u_act += (u_cmd - u_act) * (h / tau_m)
                alpha = (tau_max * u_act - b_damp * rate_rad + dist_nm) / J
                rate_rad += alpha * h
                angle_rad += rate_rad * h

        assert trip_step is not None, "Did not reach rollover threshold!"
        time.sleep(0.15)  # Allow low-priority Task_Blackbox to commit Crash Tail Flush page

        st_fc, flt_fc, _ = link.get_fc_state()
        st_pre = query_status(link)
        print(f"[3/6] Pre-reset STM32 state: {STATE_NAMES[st_fc]}[{FAULT_NAMES[flt_fc]}], "
              f"write_addr=0x{st_pre['write_addr']:06X}, pages={st_pre['pages_written']}, "
              f"crash_flushes={st_pre['crash_flushes']}")
        assert st_fc == FC_STATE_FAILSAFE and flt_fc == FC_FAULT_TILT_LIMIT
        assert st_pre["crash_flushes"] >= 1, "Crash Tail Flush did not commit!"
        pre_addr = st_pre["write_addr"]
        pre_pages = st_pre["pages_written"]
    finally:
        link.close()

    # Step 4: Execute REAL HARDWARE MCU RESET via ST-Link SWD!
    print("[4/6] Performing REAL HARDWARE MCU RESET via ST-Link SWD...")
    res = subprocess.run([PROG_CLI, "-c", "port=SWD", "-rst"], capture_output=True, text=True)
    if res.returncode != 0:
        print(res.stdout, res.stderr)
        raise RuntimeError("ST-Link hardware reset failed!")

    # Wait 0.65s: W25Q64 boot recovery finishes at ~0.2s, while MPU6050 calibration takes 1.1s (no new records yet!)
    time.sleep(0.65)

    link2 = BinaryProtocolLink("COM3", 921600)
    try:
        link2.set_mode(MODE_SILENT)
        st_post = query_status(link2)
        print(f"[5/6] Post-reset W25Q64 boot recovery: "
              f"write_addr=0x{st_post['write_addr']:06X} (pre=0x{pre_addr:06X}), "
              f"pages_recovered={st_post['pages_written']}")
        assert st_post["write_addr"] >= pre_addr and st_post["write_addr"] > 0, (
            f"Boot pointer recovery failed! pre=0x{pre_addr:06X}, post=0x{st_post['write_addr']:06X}"
        )

        # Dump all pages written before reset directly from physical W25Q64
        recs, bad_crc = dump_records(link2, 0, pre_pages * 8)
        fs_recs = [r for r in recs if "FAILSAFE" in r["flags"]]
        print(f"[6/6] Post-reset W25Q64 dump: {len(recs)} valid records recovered (bad_crc={bad_crc}), "
              f"FAILSAFE crash frames={len(fs_recs)}")
        if fs_recs:
            print(f"      Last crash frame: {fs_recs[-1]}")
        assert bad_crc == 0 and len(fs_recs) >= 1, "Failed to recover FAILSAFE crash frame after reset!"
        assert fs_recs[-1]["angle_deg"] > 55.0 and abs(fs_recs[-1]["u_cmd"]) < 1e-6

        save_crash_replay_plot(recs, os.path.join("docs", "assets", "fault_blackbox_replay.png"))
        print("\nPASS: Crash Tail Flush + Boot Write-Pointer Recovery + Post-Reset Replay 100% VERIFIED!")
    finally:
        link2.close()


if __name__ == "__main__":
    main()
