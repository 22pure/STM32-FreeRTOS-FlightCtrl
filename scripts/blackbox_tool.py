#!/usr/bin/env python3
"""
W25Q64 Asynchronous Flight Blackbox CLI Tool (status / clear / dump / concurrent HIL+Flash jitter test).

Usage:
    python scripts/blackbox_tool.py status
    python scripts/blackbox_tool.py clear
    python scripts/blackbox_tool.py dump --count 1200 --out docs/assets/blackbox_dump.csv
"""

import argparse
import csv
import os
import struct
import sys
import time
from typing import List, Tuple

# Reuse binary protocol link from hil_sim.py
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from hil_sim import (
    BinaryProtocolLink,
    CMD_DUMP_LOG,
    MODE_SILENT,
    crc16_ccitt,
    pack_frame,
)

BB_OP_GET_STATUS = 0x00
BB_OP_DUMP_RANGE = 0x01
BB_OP_CLEAR_LOG = 0x02
BB_OP_SET_RECORDING = 0x03

BB_RECORD_MAGIC = 0x4242
BB_RECORD_FMT = "<HHIIffffHH"
BB_RECORD_SIZE = struct.calcsize(BB_RECORD_FMT)  # 32 bytes
BB_STATS_FMT = "<IBBHIIIIIIIII"
BB_STATS_SIZE = struct.calcsize(BB_STATS_FMT)    # 44 bytes

FLAG_NAMES = [
    (1 << 0, "HIL"),
    (1 << 1, "HIGH_TILT"),
    (1 << 2, "HIGH_RATE"),
    (1 << 3, "SATURATED"),
    (1 << 4, "FAILSAFE"),
]


def decode_flags(flags: int) -> str:
    tags = [name for bit, name in FLAG_NAMES if flags & bit]
    return "|".join(tags) if tags else "NORMAL"


def query_status(link: BinaryProtocolLink) -> dict:
    link.flush()
    link.ser.write(pack_frame(CMD_DUMP_LOG, bytes([BB_OP_GET_STATUS])))
    _, payload = link.recv_frame(CMD_DUMP_LOG, timeout_s=0.5)
    if len(payload) != BB_STATS_SIZE:
        raise RuntimeError(f"Unexpected status payload size: {len(payload)} != {BB_STATS_SIZE}")
    fields = struct.unpack(BB_STATS_FMT, payload)
    return {
        "jedec_id": fields[0],
        "flash_present": fields[1],
        "recording": fields[2],
        "crash_flushes": fields[3],
        "records_pushed": fields[4],
        "records_dropped": fields[5],
        "pages_written": fields[6],
        "sectors_erased": fields[7],
        "event_records": fields[8],
        "write_addr": fields[9],
        "max_push_us": fields[10],
        "max_erase_ms": fields[11],
        "max_prog_ms": fields[12],
    }


def print_status(st: dict) -> None:
    print("=" * 60)
    print("  STM32 W25Q64 Asynchronous Flight Blackbox Status")
    print("=" * 60)
    print(f"  JEDEC ID        : 0x{st['jedec_id']:06X}  "
          f"({'W25Q64 DETECTED' if st['flash_present'] else 'NOT WIRED / STANDBY'})")
    print(f"  Recording       : {'ACTIVE' if st['recording'] else 'PAUSED'}")
    print(f"  Records Pushed  : {st['records_pushed']:,}")
    print(f"  Records Dropped : {st['records_dropped']:,}")
    print(f"  Pages Written   : {st['pages_written']:,} ({st['pages_written'] * 8:,} records in Flash)")
    print(f"  Sectors Erased  : {st['sectors_erased']:,} (4KB circular sectors)")
    print(f"  Tagged Events   : {st['event_records']:,} (HIGH_TILT/RATE/SATURATED/FAILSAFE)")
    print(f"  Crash Flushes   : {st['crash_flushes']:,} (urgent partial-page FAILSAFE commits)")
    print(f"  Write Pointer   : 0x{st['write_addr']:06X}")
    print(f"  Max RAM Push    : {st['max_push_us']} us  (inside 200Hz control loop)")
    print(f"  Max 4KB Erase   : {st['max_erase_ms']} ms  (background low-priority task)")
    print(f"  Max 256B Prog   : {st['max_prog_ms']} ms  (background low-priority task)")
    print("=" * 60)


def clear_log(link: BinaryProtocolLink) -> bool:
    link.flush()
    link.ser.write(pack_frame(CMD_DUMP_LOG, bytes([BB_OP_CLEAR_LOG])))
    _, ack = link.recv_frame(CMD_DUMP_LOG, timeout_s=10.0)
    return len(ack) == 1 and ack[0] == 0x00


def dump_records(link: BinaryProtocolLink, start_idx: int, count: int) -> Tuple[List[dict], int]:
    req = struct.pack("<BIH", BB_OP_DUMP_RANGE, start_idx, count)
    link.flush()
    link.ser.write(pack_frame(CMD_DUMP_LOG, req))

    records: List[dict] = []
    bad_crc = 0

    while True:
        _, payload = link.recv_frame(CMD_DUMP_LOG, timeout_s=1.0)
        if len(payload) == 4 and struct.unpack("<I", payload)[0] == 0xFFFFFFFF:
            break
        if len(payload) % BB_RECORD_SIZE != 0:
            continue
        for off in range(0, len(payload), BB_RECORD_SIZE):
            raw = payload[off : off + BB_RECORD_SIZE]
            magic, flags, seq, tick_ms, target, angle, rate, u_cmd, calc_us, rec_crc = struct.unpack(
                BB_RECORD_FMT, raw
            )
            if magic != BB_RECORD_MAGIC:
                continue
            calc_crc = crc16_ccitt(raw[:-2])
            if rec_crc != calc_crc:
                bad_crc += 1
                continue
            records.append(
                {
                    "seq": seq,
                    "tick_ms": tick_ms,
                    "flags": decode_flags(flags),
                    "target_deg": round(target, 3),
                    "angle_deg": round(angle, 3),
                    "rate_dps": round(rate, 3),
                    "u_cmd": round(u_cmd, 4),
                    "calc_us": calc_us,
                }
            )
    return records, bad_crc


def main() -> None:
    parser = argparse.ArgumentParser(description="STM32 W25Q64 Blackbox CLI")
    parser.add_argument("action", choices=["status", "clear", "dump"], help="Command to execute")
    parser.add_argument("--port", default="COM3")
    parser.add_argument("--baud", type=int, default=921600)
    parser.add_argument("--start", type=int, default=0, help="Start record index for dump")
    parser.add_argument("--count", type=int, default=0, help="Number of records to dump (0=auto all written)")
    parser.add_argument("--out", default=os.path.join("docs", "assets", "blackbox_dump.csv"))
    args = parser.parse_args()

    link = BinaryProtocolLink(args.port, args.baud)
    try:
        link.set_mode(MODE_SILENT)
        if args.action == "status":
            st = query_status(link)
            print_status(st)

        elif args.action == "clear":
            ok = clear_log(link)
            print(f"[CLEAR] W25Q64 blackbox reset -> {'OK' if ok else 'FAIL (Flash not wired?)'}")

        elif args.action == "dump":
            st = query_status(link)
            print_status(st)
            if not st["flash_present"]:
                print("[WARN] W25Q64 未接线，暂无法导出。请插好 6 根线并重新上电后再试！")
                return

            count = args.count if args.count > 0 else min(st["pages_written"] * 8, 4096)
            if count == 0:
                print("[INFO] Flash 中暂无已落盘记录。")
                return

            t0 = time.perf_counter()
            recs, bad_crc = dump_records(link, args.start, count)
            dt = time.perf_counter() - t0
            print(f"[DUMP] Recovered {len(recs):,} valid CRC16 records in {dt:.2f} s (bad_crc={bad_crc})")

            os.makedirs(os.path.dirname(args.out), exist_ok=True)
            with open(args.out, "w", newline="", encoding="utf-8") as f:
                writer = csv.DictWriter(
                    f, fieldnames=["seq", "tick_ms", "flags", "target_deg", "angle_deg", "rate_dps", "u_cmd", "calc_us"]
                )
                writer.writeheader()
                writer.writerows(recs)
            print(f"[DUMP] Saved flight blackbox CSV -> {args.out}")
    finally:
        link.close()


if __name__ == "__main__":
    main()
