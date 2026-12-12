#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
STM32 + FreeRTOS 高速串口百万字节 0 丢包自动化压测脚本 (Week 2 验收工具)

协议帧格式 (Little-Endian):
  +--------+--------+---------+---------+---------------+---------+---------+
  | SOF1   | SOF2   | LEN     | CMD     | PAYLOAD       | CRC16_L | CRC16_H |
  | 0xAA   | 0x55   | 1 Byte  | 1 Byte  | 1..128 Bytes  | 1 Byte  | 1 Byte  |
  +--------+--------+---------+---------+---------------+---------+---------+
  - LEN 为 PAYLOAD 的字节长度 (1..128)
  - CRC16-CCITT (poly=0x1021, init=0xFFFF) 覆盖范围: [LEN, CMD, PAYLOAD...]
  - 模式说明:
    * `--mode frame` (默认): 发送定界协议帧并等待下位机原样/应答回传同帧校验
    * `--mode raw`         : 纯字节流回环压测 (用于早期验证纯 DMA+RingBuffer 收发回环)

依赖安装:
  pip install -r scripts/requirements.txt

运行示例 (921600 bps 连续压测 1,000,000 字节):
  python scripts/uart_stress_test.py --port COM5 --baud 921600 --bytes 1000000
"""

import argparse
import os
import random
import struct
import sys
import threading
import time

try:
    import serial
except ImportError:
    serial = None


SOF1 = 0xAA
SOF2 = 0x55
CMD_ECHO = 0x01


def crc16_ccitt(data: bytes, init: int = 0xFFFF) -> int:
    """计算 CRC16-CCITT (0x1021)"""
    crc = init
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def pack_frame(cmd: int, payload: bytes) -> bytes:
    """封装一帧定界协议数据包"""
    if not (1 <= len(payload) <= 128):
        raise ValueError("Payload length must be in 1..128")
    body = struct.pack("<BB", len(payload), cmd) + payload
    crc = crc16_ccitt(body)
    return struct.pack("<BB", SOF1, SOF2) + body + struct.pack("<H", crc)


def run_stress_test(port: str, baud: int, total_bytes: int, mode: str, timeout_s: float) -> int:
    if serial is None:
        print("[ERROR] 未检测到 pyserial，请先运行: pip install -r scripts/requirements.txt")
        return 2

    rng = random.Random(20261128)
    expected_stream = bytearray()
    tx_packets = []

    generated_payload = 0
    while generated_payload < total_bytes:
        chunk_len = min(rng.randint(8, 96), total_bytes - generated_payload)
        payload = bytes(rng.getrandbits(8) for _ in range(chunk_len))
        if mode == "frame":
            pkt = pack_frame(CMD_ECHO, payload)
        else:
            pkt = payload
        tx_packets.append(pkt)
        expected_stream.extend(pkt)
        generated_payload += chunk_len

    total_wire_bytes = len(expected_stream)
    rx_stream = bytearray()
    rx_done = threading.Event()
    rx_error = []

    print("============================================================")
    print("  STM32 High-Speed UART Stress Test")
    print(f"  Port       : {port} @ {baud} bps (8N1)")
    print(f"  Mode       : {mode}")
    print(f"  Payload    : {total_bytes:,} bytes ({len(tx_packets):,} bursts)")
    print(f"  Wire Total : {total_wire_bytes:,} bytes")
    print("============================================================")

    with serial.Serial(port=port, baudrate=baud, timeout=0.05, write_timeout=2.0) as ser:
        ser.reset_input_buffer()
        ser.reset_output_buffer()

        def rx_worker() -> None:
            last_rx_ts = time.perf_counter()
            while len(rx_stream) < total_wire_bytes:
                try:
                    chunk = ser.read(4096)
                except Exception as exc:  # pragma: no cover
                    rx_error.append(str(exc))
                    break
                if chunk:
                    rx_stream.extend(chunk)
                    last_rx_ts = time.perf_counter()
                elif (time.perf_counter() - last_rx_ts) > timeout_s:
                    break
            rx_done.set()

        reader = threading.Thread(target=rx_worker, daemon=True)
        reader.start()

        t0 = time.perf_counter()
        sent_wire = 0
        last_print = t0

        for pkt in tx_packets:
            ser.write(pkt)
            sent_wire += len(pkt)
            now = time.perf_counter()
            if now - last_print >= 0.5:
                pct = sent_wire * 100.0 / total_wire_bytes
                print(f"  [PROGRESS] TX: {sent_wire:>10,}/{total_wire_bytes:,} ({pct:5.1f}%) | RX: {len(rx_stream):>10,}")
                last_print = now

        ser.flush()
        rx_done.wait(timeout=timeout_s + 2.0)
        elapsed = time.perf_counter() - t0

    lost_bytes = total_wire_bytes - len(rx_stream)
    compare_len = min(total_wire_bytes, len(rx_stream))
    mismatch_count = sum(1 for i in range(compare_len) if expected_stream[i] != rx_stream[i])
    throughput_kbs = (len(rx_stream) / 1024.0) / max(elapsed, 1e-6)

    print("\n-------------------- 压测验收结果 --------------------")
    print(f"  总耗时       : {elapsed:.2f} s")
    print(f"  发送总字节数 : {total_wire_bytes:,} Bytes")
    print(f"  接收总字节数 : {len(rx_stream):,} Bytes")
    print(f"  丢失字节数   : {lost_bytes:,} Bytes ({lost_bytes * 100.0 / total_wire_bytes:.4f}%)")
    print(f"  错码字节数   : {mismatch_count:,} Bytes")
    print(f"  实测吞吐率   : {throughput_kbs:.2f} KB/s")
    if rx_error:
        print(f"  串口异常信息 : {rx_error}")
    print("------------------------------------------------------")

    if lost_bytes == 0 and mismatch_count == 0 and not rx_error:
        print("PASS: 0 dropped, 0 mismatch.")
        return 0

    print("FAIL: packet loss or payload mismatch detected.")
    return 1


def main() -> int:
    parser = argparse.ArgumentParser(description="STM32 UART 921600bps 百万字节自动化压测工具")
    parser.add_argument("--port", required=True, help="串口号，例如 COM5")
    parser.add_argument("--baud", type=int, default=921600, help="波特率，默认 921600")
    parser.add_argument("--bytes", type=int, default=1_000_000, help="有效载荷总字节数，默认 1,000,000")
    parser.add_argument("--mode", choices=["frame", "raw"], default="frame", help="压测模式: frame(协议帧) 或 raw(纯字节流)")
    parser.add_argument("--timeout", type=float, default=3.0, help="接收静默超时秒数，默认 3.0")
    args = parser.parse_args()
    return run_stress_test(args.port, args.baud, args.bytes, args.mode, args.timeout)


if __name__ == "__main__":
    sys.exit(main())
