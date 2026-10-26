#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
超声波数据观察测试脚本 (与 ultrasonic_node.py 读取逻辑完全一致)
============================================================
寄存器 0x0010, 读 3 个通道, 映射为 front/left/right。
直接打印各方向距离值到终端, 用于观察数据规律。

运行:
  python3 ultrasonic_dump_test.py
  (参数写死, 与 ultrasonic_node 默认配置一致)
"""
import time

import serial


# 与 ultrasonic_node.py 完全一致的 MODBUS CRC16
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


# 与 ultrasonic_node.py 完全一致的参数
PORT = '/dev/ttyS0'
BAUD = 115200
SLAVE_ID = 1
NUM_CHANNELS = 3          # 与 ultrasonic_node 默认一致
REG = 0x0010              # 与 ultrasonic_node 一致
POLL_PERIOD = 0.5         # 与 ultrasonic_node 默认一致
MIN_RANGE = 0.25          # m
MAX_RANGE = 5.0           # m
OUT_OF_RANGE_MM = 5000    # 超过视为无目标
FRAME_IDS = ['front_ultrasonic', 'left_ultrasonic', 'right_ultrasonic']
NAMES = ['front', 'left', 'right']


def build_request() -> bytes:
    frame = bytes([
        SLAVE_ID & 0xFF, 0x03,
        (REG >> 8) & 0xFF, REG & 0xFF,
        (NUM_CHANNELS >> 8) & 0xFF, NUM_CHANNELS & 0xFF,
    ])
    crc = crc16_modbus(frame)
    frame += bytes([crc & 0xFF, (crc >> 8) & 0xFF])
    return frame


def to_range(mm: int) -> float:
    """与 ultrasonic_node 的 _to_range 一致"""
    if mm >= OUT_OF_RANGE_MM:
        return MAX_RANGE
    r = mm / 1000.0
    if r < MIN_RANGE:
        r = MIN_RANGE
    if r > MAX_RANGE:
        r = MAX_RANGE
    return r


def main():
    try:
        ser = serial.Serial(PORT, BAUD, bytesize=8, parity='N', stopbits=1, timeout=0.5)
        print(f'超声波串口已打开: {PORT} @ {BAUD}')
    except Exception as e:
        print(f'[ERROR] 无法打开串口 {PORT}: {e}')
        return

    print(f'读寄存器 0x{REG:04X}, {NUM_CHANNELS} 通道, 映射: {NAMES}')
    print('开始观察 (Ctrl+C 停止). 请用手遮挡各方向测试...\n')

    expected = 1 + 1 + 1 + NUM_CHANNELS * 2 + 2
    prev = None

    try:
        while True:
            try:
                ser.reset_input_buffer()
                ser.write(build_request())
                resp = ser.read(expected)
            except Exception as e:
                print(f'[ERROR] 读写异常: {e}')
                break

            if len(resp) != expected:
                print(f'[WARN] 字节数异常: 收到{len(resp)} 期望{expected}')
            elif resp[0] != SLAVE_ID or resp[1] != 0x03:
                print('[WARN] 帧头异常')
            else:
                body = resp[:-2]
                crc_recv = resp[-2] | (resp[-1] << 8)
                if crc16_modbus(body) != crc_recv:
                    print('[WARN] CRC失败')
                else:
                    bcount = resp[2]
                    data = resp[3:3 + bcount]
                    mm = [(data[j * 2] << 8) | data[j * 2 + 1]
                          for j in range(NUM_CHANNELS)]

                    parts = []
                    for j in range(NUM_CHANNELS):
                        v = mm[j]
                        s = f'{NAMES[j]}={v}mm'
                        # 标注: 0/超量程/跳变
                        if v == 0:
                            s += '(0)'
                        elif v >= OUT_OF_RANGE_MM:
                            s += '(无目标)'
                        elif prev is not None and abs(v - prev[j]) > 50:
                            s += '(跳变)'
                        parts.append(s)
                    print('  '.join(parts))
                    prev = mm

            time.sleep(POLL_PERIOD)

    except KeyboardInterrupt:
        print('\n用户中断')

    ser.close()
    print('结束')


if __name__ == '__main__':
    main()
