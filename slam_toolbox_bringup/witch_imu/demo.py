#!/usr/bin/env python3
"""
WitMotion IMU 读取演示脚本。

用法::

    # 持续读取打印
    python demo.py

    # 原始十六进制数据调试
    python demo.py --raw

    # 一次性读取
    python demo.py --once

    # 指定串口
    python demo.py --port /dev/ttyS3 --baud 115200

    # 读取并记录到CSV
    python demo.py --csv imu_data.csv --duration 30
"""

import argparse
import csv
import os
import sys
import time
import signal
import threading
from typing import Optional

import serial

# 确保能找到包（兼容直接运行和作为包导入两种方式）
_pkg_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _pkg_dir not in sys.path:
    sys.path.insert(0, _pkg_dir)

from witch_imu import IMUReader, IMUFullData, quick_read, continuous_read


def format_data(data: IMUFullData) -> str:
    """格式化 IMU 数据为可读字符串"""
    parts = []
    if data.acc:
        a = data.acc
        parts.append(f"Acc: X={a.ax:7.3f} Y={a.ay:7.3f} Z={a.az:7.3f} m/s²")
    if data.gyro:
        g = data.gyro
        parts.append(f"Gyro: X={g.gx:8.3f} Y={g.gy:8.3f} Z={g.gz:8.3f} °/s")
    if data.angle:
        a = data.angle
        parts.append(f"Angle: Roll={a.roll:7.2f} Pitch={a.pitch:7.2f} Yaw={a.yaw:7.2f} °")
    if data.mag:
        m = data.mag
        parts.append(f"Mag: X={m.hx:5d} Y={m.hy:5d} Z={m.hz:5d}")
    if data.quat:
        q = data.quat
        parts.append(f"Quat: q0={q.q0:.4f} q1={q.q1:.4f} q2={q.q2:.4f} q3={q.q3:.4f}")
    return " | ".join(parts) if parts else "(无数据)"


def csv_header(data: IMUFullData) -> list:
    """生成 CSV 表头"""
    header = ["timestamp"]
    if data.acc:
        header += ["acc_x", "acc_y", "acc_z", "acc_temp"]
    if data.gyro:
        header += ["gyro_x", "gyro_y", "gyro_z"]
    if data.angle:
        header += ["roll", "pitch", "yaw"]
    if data.mag:
        header += ["mag_x", "mag_y", "mag_z", "mag_temp"]
    if data.quat:
        header += ["q0", "q1", "q2", "q3"]
    return header


def csv_row(data: IMUFullData) -> list:
    """生成 CSV 数据行"""
    row = [f"{data.timestamp:.6f}"]
    if data.acc:
        a = data.acc
        row += [f"{a.ax:.6f}", f"{a.ay:.6f}", f"{a.az:.6f}", f"{a.temperature:.2f}"]
    if data.gyro:
        g = data.gyro
        row += [f"{g.gx:.6f}", f"{g.gy:.6f}", f"{g.gz:.6f}"]
    if data.angle:
        a = data.angle
        row += [f"{a.roll:.4f}", f"{a.pitch:.4f}", f"{a.yaw:.4f}"]
    if data.mag:
        m = data.mag
        row += [f"{m.hx}", f"{m.hy}", f"{m.hz}", f"{m.temperature:.2f}"]
    if data.quat:
        q = data.quat
        row += [f"{q.q0:.6f}", f"{q.q1:.6f}", f"{q.q2:.6f}", f"{q.q3:.6f}"]
    return row


def run_once(args):
    """一次性读取模式"""
    print(f"正在从 {args.port} (baud={args.baud}) 读取 {args.duration} 秒...")
    data = quick_read(args.port, args.baud, args.duration)
    print(f"\n=== IMU 数据 ===")
    print(f"时间戳: {data.timestamp:.3f}")
    if data.time:
        t = data.time
        print(f"时间: {t.year:04d}-{t.month:02d}-{t.day:02d} {t.hour:02d}:{t.minute:02d}:{t.second:02d}.{t.millisecond:03d}")
    print(format_data(data))


def run_continuous(args):
    """持续读取模式"""
    stop_event = threading.Event()

    class RecordContext:
        def __init__(self):
            self.writer: Optional[csv.writer] = None
            self.fp = None
            self.row_count = 0
            self.start_time = 0.0

    ctx = RecordContext()

    if args.csv:
        ctx.fp = open(args.csv, "w", newline="")
        ctx.writer = csv.writer(ctx.fp)
        ctx.start_time = time.time()

    first_data = [True]

    def callback(data: IMUFullData):
        # 首次写入CSV表头
        if first_data[0] and ctx.writer:
            ctx.writer.writerow(csv_header(data))
            first_data[0] = False

        # 打印
        print(f"\r[{data.timestamp:.3f}] {format_data(data)}", end="", flush=True)

        # 写CSV
        if ctx.writer:
            ctx.writer.writerow(csv_row(data))
            ctx.row_count += 1
            ctx.fp.flush()

        # 检查时长
        if args.duration > 0 and (time.time() - ctx.start_time) > args.duration:
            stop_event.set()

    print(f"IMU 持续读取中... 按 Ctrl+C 停止")
    print(f"串口: {args.port}  波特率: {args.baud}")

    reader = IMUReader(port=args.port, baud=args.baud)
    reader.set_callback(callback)
    reader.open()

    def signal_handler(sig, frame):
        print("\n正在停止...")
        stop_event.set()

    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    try:
        while not stop_event.is_set():
            time.sleep(0.1)
    finally:
        reader.close()
        if ctx.fp:
            ctx.fp.close()
        print(f"\n已停止。总帧数: {reader.frame_count}, 错误: {reader.error_count}")
        if args.csv:
            print(f"数据已保存至: {args.csv} ({ctx.row_count} 行)")


def raw_dump(args):
    """原始十六进制数据打印，用于调试"""
    ser = serial.Serial(
        port=args.port,
        baudrate=args.baud,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
        timeout=0.05,
    )

    print(f"原始数据监听: {args.port} @ {args.baud} bps")
    print("格式: [时间戳] HEX ... | 帧解析结果")
    print("按 Ctrl+C 停止\n")

    stop_event = threading.Event()

    def sig_handler(sig, frame):
        print("\n正在停止...")
        stop_event.set()

    signal.signal(signal.SIGINT, sig_handler)
    signal.signal(signal.SIGTERM, sig_handler)

    # 用内部协议解析器做辅助显示
    from witch_imu.protocol import FrameParser, TYPE_ACC, TYPE_GYRO, TYPE_ANGLE, TYPE_MAG, TYPE_QUAT, TYPE_TIME

    TYPE_NAMES = {
        TYPE_TIME: "TIME",
        TYPE_ACC: "ACC",
        TYPE_GYRO: "GYRO",
        TYPE_ANGLE: "ANGLE",
        TYPE_MAG: "MAG",
        TYPE_QUAT: "QUAT",
        0x50: "TIME", 0x51: "ACC", 0x52: "GYRO", 0x53: "ANGLE",
        0x54: "MAG", 0x55: "PORT", 0x56: "PRESS", 0x57: "GPS",
        0x58: "VEL", 0x59: "QUAT", 0x5A: "GPS_PREC", 0x5F: "READ_RSP",
    }

    parser = FrameParser()

    while not stop_event.is_set():
        try:
            raw = ser.read(256)
            if not raw:
                continue

            ts = time.time()
            # 原始 hex
            hex_str = " ".join(f"{b:02X}" for b in raw)
            print(f"\n[{ts:.3f}] RX {len(raw)}B: {hex_str}")

            # 尝试解析帧
            frames = parser.feed(raw)
            for ft, payload, chk in frames:
                name = TYPE_NAMES.get(ft, f"0x{ft:02X}")
                # 把payload也打印出来
                payload_hex = " ".join(f"{b:02X}" for b in payload)
                print(f"  -> 帧: {name} | payload=[{payload_hex}] | checksum=0x{chk:02X} OK")

        except serial.SerialException as e:
            print(f"串口异常: {e}")
            time.sleep(0.5)
        except Exception as e:
            print(f"异常: {e}")
            time.sleep(0.01)

    ser.close()
    print("已停止.")


def main():
    parser = argparse.ArgumentParser(description="WitMotion IMU 读取")
    parser.add_argument("--port", default="/dev/ttyS3", help="串口路径 (默认 /dev/ttyS3)")
    parser.add_argument("--baud", type=int, default=9600, help="波特率 (默认 9600)")
    parser.add_argument("--raw", action="store_true", help="原始十六进制数据调试模式")
    parser.add_argument("--init", action="store_true", help="初始化传感器输出(解锁→写RWS速率→保存)")
    parser.add_argument("--init-rate", type=float, default=10, help="初始化时的输出频率Hz (配合--init, 默认10)")
    parser.add_argument("--once", action="store_true", help="一次性读取模式")
    parser.add_argument("--duration", type=float, default=30.0, help="持续读取时长(秒), 0=无限")
    parser.add_argument("--csv", default=None, help="保存到CSV文件")
    parser.add_argument("--set-baud", type=int, default=None, help="修改传感器波特率后退出")
    parser.add_argument("--set-rate", type=float, default=None, help="设置输出速率(Hz)")
    parser.add_argument("--calibrate", action="store_true", help="加速度校准")
    parser.add_argument("--yaw-zero", action="store_true", help="航向角置零")
    parser.add_argument("--restart", action="store_true", help="重启传感器")
    parser.add_argument("--factory-reset", action="store_true", help="恢复出厂设置")

    args = parser.parse_args()

    # 原始数据调试模式
    if args.raw:
        raw_dump(args)
        return

    # 仅执行配置操作
    if any([args.init, args.set_baud, args.set_rate, args.calibrate, args.yaw_zero, args.restart, args.factory_reset]):
        reader = IMUReader(port=args.port, baud=args.baud)
        reader.open()
        try:
            if args.init:
                print(f"正在初始化传感器输出 (速率={args.init_rate}Hz)...")
                reader.init_output(output_rate=args.init_rate)
                print(f"初始化完成")
            if args.set_baud:
                reader.set_baud_rate(args.set_baud)
                print(f"波特率已改为 {args.set_baud}")
            if args.set_rate:
                reader.set_output_rate(args.set_rate)
                print(f"输出速率已改为 {args.set_rate} Hz")
            if args.calibrate:
                print("正在进行加速度校准...")
                reader.accel_calibration()
                print("校准完成")
            if args.yaw_zero:
                print("正在航向角置零...")
                reader.yaw_zero()
                print("置零完成")
            if args.restart:
                reader.restart()
                print("传感器已重启")
            if args.factory_reset:
                reader.factory_reset()
                print("已恢复出厂设置")
        finally:
            reader.close()
        return

    if args.once:
        run_once(args)
    else:
        run_continuous(args)


if __name__ == "__main__":
    main()
