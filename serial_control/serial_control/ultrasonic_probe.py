#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
超声波串口定位探针
==================
用途: 超声波模块换插口后, 不知道挂到哪个 /dev/ttyXXX 上时, 逐个口发 MODBUS-RTU
      读距离请求, 谁有合法响应谁就是超声波。

原理: DJLK-003A / DYP-A23 是 MODBUS-RTU 从机(默认地址 1)。
      请求 [addr][0x03][reg_hi][reg_lo][qty_hi][qty_lo][crc_lo][crc_hi]
      响应 [addr][0x03][byte_count][ch1_hi][ch1_lo]...[crc_lo][crc_hi]

安全: 默认跳过 /dev/ttyS4 (底盘电机) 和 /dev/ttyS3 (IMU), 避免误发帧.
      确实需要探测这两个口时加 --include-sensitive。

用法:
  # 1. 先停掉所有 ROS 节点, 别抢串口
  # 2. 直接跑 (无需 colcon build)
  python3 ultrasonic_probe.py

  # 只看指定的口
  python3 ultrasonic_probe.py --ports /dev/ttyACM0 /dev/ttyS0

  # 连底盘口也一起探测 (有风险, 谨慎)
  python3 ultrasonic_probe.py --include-sensitive

  # colcon build 之后也可以
  ros2 run serial_control ultrasonic_probe
"""
import argparse
import glob
import subprocess
import sys
import time

try:
    import serial
except ImportError:
    sys.exit('缺少 pyserial: sudo apt install -y python3-serial')

# 这两个口上挂着别的东西, 默认不碰
SENSITIVE_PORTS = {
    '/dev/ttyS4': '底盘电机 (chassis_node / motor_controller_node)',
    '/dev/ttyS3': 'IMU (wt61_imu/imu_node)',
}

# 不同固件版本用不同寄存器, 都试一遍
CANDIDATE_REGS = (0x0010, 0x0100, 0x0101)
CANDIDATE_BAUDS = (115200, 9600)


def crc16_modbus(data: bytes) -> int:
    """标准 MODBUS CRC16 (poly 0xA001, init 0xFFFF), 低字节在前"""
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 0x0001 else crc >> 1
    return crc


def build_read(slave: int, reg: int, qty: int) -> bytes:
    frame = bytes([
        slave & 0xFF, 0x03,
        (reg >> 8) & 0xFF, reg & 0xFF,
        (qty >> 8) & 0xFF, qty & 0xFF,
    ])
    crc = crc16_modbus(frame)
    return frame + bytes([crc & 0xFF, (crc >> 8) & 0xFF])


def port_in_use(port: str) -> bool:
    """用 fuser 判断口是否已被其他进程占用 (需要 psmisc, 没有就认为空闲)"""
    try:
        r = subprocess.run(['fuser', port],
                           capture_output=True, text=True, timeout=2)
        return r.returncode == 0 and r.stdout.strip() != ''
    except Exception:
        return False


def probe(port: str, baud: int, slave: int, reg: int, qty: int,
          timeout: float = 0.5):
    """返回 (mm_list, err)。mm_list 非 None 表示这个口上有人应答。"""
    expected = 1 + 1 + 1 + qty * 2 + 2
    try:
        ser = serial.Serial(port, baud, bytesize=8, parity='N',
                            stopbits=1, timeout=timeout)
    except Exception as e:
        return None, f'打不开: {e}'
    try:
        ser.reset_input_buffer()
        ser.write(build_read(slave, reg, qty))
        ser.flush()
        time.sleep(0.03)          # RS485 半双工方向切换余量
        resp = ser.read(expected)
    except Exception as e:
        try:
            ser.close()
        except Exception:
            pass
        return None, f'读写异常: {e}'
    try:
        ser.close()
    except Exception:
        pass

    if len(resp) == 0:
        return None, '无响应 (超时)'
    if len(resp) != expected:
        return None, f'字节数不足 {len(resp)}/{expected}' + \
                     (f'  原始: {resp.hex(" ")}' if resp else '')
    if resp[0] != slave or resp[1] != 0x03:
        return None, f'帧头不符  原始: {resp.hex(" ")}'
    body, crc_recv = resp[:-2], resp[-2] | (resp[-1] << 8)
    if crc16_modbus(body) != crc_recv:
        return None, f'CRC 校验失败  原始: {resp.hex(" ")}'
    bcount = resp[2]
    data = resp[3:3 + bcount]
    if len(data) < qty * 2:
        return None, f'数据段不足 {len(data)}/{qty * 2}'
    mm = [(data[i * 2] << 8) | data[i * 2 + 1] for i in range(qty)]
    return mm, ''


def main():
    ap = argparse.ArgumentParser(
        description='超声波串口定位探针 (MODBUS-RTU 读距离)')
    ap.add_argument('--ports', nargs='*', default=None,
                    help='指定串口, 不传则自动扫描 ttyS*/ttyACM*/ttyUSB*')
    ap.add_argument('--bauds', nargs='*', type=int, default=list(CANDIDATE_BAUDS),
                    help='候选波特率, 默认 115200 9600')
    ap.add_argument('--regs', nargs='*', type=lambda x: int(x, 0),
                    default=list(CANDIDATE_REGS),
                    help='候选寄存器, 默认 0x0010 0x0100 0x0101')
    ap.add_argument('--slave', type=int, default=1, help='MODBUS 从机地址')
    ap.add_argument('--qty', type=int, default=3, help='读取通道数')
    ap.add_argument('--include-sensitive', action='store_true',
                    help='连底盘/IMU 所在的串口也探测 (有风险)')
    args = ap.parse_args()

    if args.ports:
        ports = args.ports
    else:
        ports = sorted(set(
            glob.glob('/dev/ttyS*') +
            glob.glob('/dev/ttyACM*') +
            glob.glob('/dev/ttyUSB*')))
    if not ports:
        sys.exit('没找到任何 ttyS*/ttyACM*/ttyUSB* 设备')

    print(f'将探测 {len(ports)} 个串口, 波特率={args.bauds}, '
          f'寄存器={[hex(r) for r in args.regs]}, 从机={args.slave}\n')

    hits = []
    for port in ports:
        if port in SENSITIVE_PORTS and not args.include_sensitive:
            print(f'[跳过] {port}  ->  {SENSITIVE_PORTS[port]}')
            continue
        if port_in_use(port):
            print(f'[跳过] {port}  ->  已被进程占用, 先停掉 ROS 节点')
            continue

        found_here = False
        for baud in args.bauds:
            for reg in args.regs:
                mm, err = probe(port, baud, args.slave, reg, args.qty)
                if mm is not None:
                    print(f'[命中] {port} @{baud} reg=0x{reg:04X}  '
                          f'距离(mm)={mm}')
                    hits.append((port, baud, reg, mm))
                    found_here = True
                    break
                else:
                    print(f'[     ] {port} @{baud} reg=0x{reg:04X}  {err}')
            if found_here:
                break

    print('\n' + '=' * 64)
    if not hits:
        print('结论: 所有候选口都没有应答。检查:')
        print('  1) 模块是否上电 (RS485 模块需要独立供电 5~24V)')
        print('  2) A/B 线是否接反')
        print('  3) 从机地址是否被改过 (试试 --slave 2 / --slave 3)')
        print('  4) 是否有节点还在占用串口')
        return

    print('结论: 超声波接在下面这些口上')
    for port, baud, reg, mm in hits:
        print(f'  * {port}   波特率 {baud}   寄存器 0x{reg:04X}')
        print(f'    当前三通道读数(mm) = {mm}')
    print('\n下一步: 手依次贴住左/右/前三个探头(距离 < 0.6m),')
    print('        看上面哪一列数值掉到几百 mm, 得到 "通道索引 -> 物理位置" 的映射。')
    print('        然后改 ultrasonic_node.py 的 channel_names。')


if __name__ == '__main__':
    main()
