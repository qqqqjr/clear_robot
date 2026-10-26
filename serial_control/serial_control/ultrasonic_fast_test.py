#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
DYP-A23 超声波快速测试脚本 (MODBUS-RTU over RS485)

用途:
  直接读取模块实时值寄存器(0x0101), 测量响应时间/实际帧率, 并打印各通道距离,
  验证提高帧率后数据是否稳定(是否跳动、是否准确)。

用法:
  python3 ultrasonic_fast_test.py --port /dev/ttyS0 --baud 115200 --slave 1 --channels 2
  或
  ros2 run serial_control ultrasonic_fast_test  # 需先 colcon build

输出示例:
  [t=0.12s] ch1=1234mm ch2=987mm   (响应120ms, 帧率8.3Hz)
"""
import argparse
import time

import serial


def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc


def build_read_request(slave_id: int, reg: int, qty: int) -> bytes:
    frame = bytes([
        slave_id & 0xFF, 0x03,
        (reg >> 8) & 0xFF, reg & 0xFF,
        (qty >> 8) & 0xFF, qty & 0xFF,
    ])
    crc = crc16_modbus(frame)
    frame += bytes([crc & 0xFF, (crc >> 8) & 0xFF])
    return frame


def main():
    ap = argparse.ArgumentParser(description='DYP-A23 超声波快速测试')
    ap.add_argument('--port', default='/dev/ttyS0', help='串口设备')
    ap.add_argument('--baud', type=int, default=115200, help='波特率')
    ap.add_argument('--slave', type=int, default=1, help='从机地址(模块地址)')
    ap.add_argument('--channels', type=int, default=2, help='读取通道数')
    ap.add_argument('--reg', type=lambda x: int(x, 0), default=0x0100,
                    help='寄存器地址, 0x0100=处理值(正确稳定), 0x0101=实时值(实测乱码不可用)')
    ap.add_argument('--iters', type=int, default=50, help='测试次数')
    ap.add_argument('--period', type=float, default=0.15, help='轮询间隔(秒)')
    args = ap.parse_args()

    try:
        ser = serial.Serial(
            args.port, args.baud,
            bytesize=8, parity='N', stopbits=1, timeout=0.3)
    except Exception as e:
        print(f"[ERROR] 无法打开串口 {args.port}: {e}")
        return

    print(f"串口: {args.port} @ {args.baud}")
    print(f"从机地址: {args.slave}, 通道数: {args.channels}, 寄存器: 0x{args.reg:04X}")
    print("开始测试... (Ctrl+C 停止)\n")

    expected = 1 + 1 + 1 + args.channels * 2 + 2  # addr+func+bcount+data+CRC
    min_dt = 999.0
    max_dt = 0.0
    ok_count = 0
    last_mm = None

    try:
        for i in range(args.iters):
            t0 = time.time()

            try:
                ser.reset_input_buffer()
                ser.write(build_read_request(args.slave, args.reg, args.channels))
                resp = ser.read(expected)
            except Exception as e:
                print(f"[ERROR] 读写异常: {e}")
                break

            if len(resp) != expected:
                print(f"[WARN] 字节数异常: 收到{len(resp)} 期望{expected}")
            elif resp[0] != args.slave or resp[1] != 0x03:
                print("[WARN] 响应帧头异常")
            else:
                body = resp[:-2]
                crc_recv = resp[-2] | (resp[-1] << 8)
                if crc16_modbus(body) != crc_recv:
                    print("[WARN] CRC校验失败")
                else:
                    bcount = resp[2]
                    data = resp[3:3 + bcount]
                    mm = [(data[j * 2] << 8) | data[j * 2 + 1]
                          for j in range(args.channels)]

                    # 响应耗时
                    dt = (time.time() - t0) * 1000.0
                    min_dt = min(min_dt, dt)
                    max_dt = max(max_dt, dt)
                    ok_count += 1

                    # 是否跳动
                    jump = ""
                    if last_mm is not None:
                        diffs = [abs(mm[k] - last_mm[k]) for k in range(args.channels)]
                        if any(d > 50 for d in diffs):
                            jump = "  <-- 跳动!"
                    last_mm = mm

                    ms = " ".join(f"ch{k+1}={mm[k]}mm" for k in range(args.channels))
                    print(f"[{dt:6.1f}ms] {ms}{jump}")

            time.sleep(args.period)

    except KeyboardInterrupt:
        print("\n用户中断")

    ser.close()
    print(f"\n完成: 成功{ok_count}/{args.iters}")
    if ok_count > 0:
        print(f"响应时间: 最小{min_dt:.1f}ms, 最大{max_dt:.1f}ms, "
              f"平均{(min_dt+max_dt)/2:.1f}ms")
        if max_dt > 0:
            print(f"实测帧率(含轮询间隔{args.period}s): "
                  f"约 {1.0/(max_dt/1000.0 + args.period):.1f} Hz")


if __name__ == '__main__':
    main()
