"""
维特智能 IMU (WT901/JY901 系列) 通信协议定义与数据解析。

参考：通讯协议.pdf
"""

import struct
import logging
from dataclasses import dataclass, fields
from typing import Optional, Tuple

logger = logging.getLogger(__name__)

# ============================================================
# 帧常量
# ============================================================
FRAME_HEAD = 0x55          # 数据帧包头
READ_HEAD1 = 0xFF          # 写/读命令包头1
READ_HEAD2 = 0xAA          # 写/读命令包头2
FRAME_LEN = 11             # 每帧固定11字节

# ============================================================
# 数据帧类型 (TYPE 字段)
# ============================================================
TYPE_TIME          = 0x50  # 时间
TYPE_ACC           = 0x51  # 加速度
TYPE_GYRO          = 0x52  # 角速度
TYPE_ANGLE         = 0x53  # 角度
TYPE_MAG           = 0x54  # 磁场
TYPE_PORT          = 0x55  # 端口状态
TYPE_PRESS         = 0x56  # 气压高度
TYPE_GPS           = 0x57  # 经纬度
TYPE_GPS_VEL       = 0x58  # 地速
TYPE_QUAT          = 0x59  # 四元数
TYPE_GPS_PREC      = 0x5A  # GPS定位精度
TYPE_READ_RSP      = 0x5F  # 读寄存器返回

# ============================================================
# 命令常量
# ============================================================
CMD_READ_REG   = 0x27  # 读寄存器命令地址
CMD_KEY        = 0x69  # 解锁寄存器地址
CMD_SAVE       = 0x00  # 保存寄存器地址
KEY_UNLOCK_VAL = 0xB588  # 解锁密码 (写入0x69的低字节0x88高字节0xB5)

# ============================================================
# 寄存器地址
# ============================================================
REG_SAVE      = 0x00  # 保存/重启/恢复出厂
REG_CALSW     = 0x01  # 校准模式
REG_RSW       = 0x02  # 输出内容
REG_RRATE     = 0x03  # 输出速率
REG_BAUD      = 0x04  # 串口波特率
REG_AXOFFSET  = 0x05  # 加速度X零偏
REG_AYOFFSET  = 0x06  # 加速度Y零偏
REG_AZOFFSET  = 0x07  # 加速度Z零偏
REG_GXOFFSET  = 0x08  # 角速度X零偏
REG_GYOFFSET  = 0x09  # 角速度Y零偏
REG_GZOFFSET  = 0x0A  # 角速度Z零偏
REG_HXOFFSET  = 0x0B  # 磁场X零偏
REG_HYOFFSET  = 0x0C  # 磁场Y零偏
REG_HZOFFSET  = 0x0D  # 磁场Z零偏
REG_D0MODE    = 0x0E  # D0引脚模式
REG_D1MODE    = 0x0F  # D1引脚模式
REG_D2MODE    = 0x10  # D2引脚模式
REG_D3MODE    = 0x11  # D3引脚模式
REG_IICADDR   = 0x1A  # 设备地址
REG_LEDOFF    = 0x1B  # 关闭LED
REG_MAGRANGX  = 0x1C  # 磁场X校准范围
REG_MAGRANGY  = 0x1D  # 磁场Y校准范围
REG_MAGRANGZ  = 0x1E  # 磁场Z校准范围
REG_BANDWIDTH = 0x1F  # 带宽
REG_GYRORANGE = 0x20  # 陀螺仪量程
REG_ACCRANGE  = 0x21  # 加速度量程
REG_SLEEP     = 0x22  # 休眠
REG_ORIENT    = 0x23  # 安装方向
REG_AXIS6     = 0x24  # 算法(6/9轴)
REG_FILTK     = 0x25  # 动态滤波
REG_GPSBAUD   = 0x26  # GPS波特率
REG_READADDR  = 0x27  # 读取寄存器
REG_ACCFILT   = 0x2A  # 加速度滤波
REG_POWONSEND = 0x2D  # 上电输出
REG_VERSION   = 0x2E  # 版本号
REG_YYMM      = 0x30  # 年月
REG_DDHH      = 0x31  # 日时
REG_MMSS      = 0x32  # 分秒
REG_MS        = 0x33  # 毫秒
REG_AX        = 0x34  # 加速度X
REG_AY        = 0x35  # 加速度Y
REG_AZ        = 0x36  # 加速度Z
REG_GX        = 0x37  # 角速度X
REG_GY        = 0x38  # 角速度Y
REG_GZ        = 0x39  # 角速度Z
REG_HX        = 0x3A  # 磁场X
REG_HY        = 0x3B  # 磁场Y
REG_HZ        = 0x3C  # 磁场Z
REG_ROLL      = 0x3D  # 横滚角
REG_PITCH     = 0x3E  # 俯仰角
REG_YAW       = 0x3F  # 航向角
REG_TEMP      = 0x40  # 温度

# ============================================================
# 波特率对照表
# ============================================================
BAUD_RATE_MAP = {
    0x01: 4800,
    0x02: 9600,
    0x03: 19200,
    0x04: 38400,
    0x05: 57600,
    0x06: 115200,
    0x07: 230400,
    0x08: 460800,
    0x09: 921600,
}

BAUD_RATE_REVERSE = {v: k for k, v in BAUD_RATE_MAP.items()}

# ============================================================
# 数据输出速率对照表
# ============================================================
RRATE_MAP = {
    0x01: 0.2,
    0x02: 0.5,
    0x03: 1,
    0x04: 2,
    0x05: 5,
    0x06: 10,
    0x07: 20,
    0x08: 50,
    0x09: 100,
    0x0B: 200,
}


# ============================================================
# 数据解析工具函数
# ============================================================

def bytes_to_short(lo: int, hi: int) -> int:
    """两个字节合成有符号 short"""
    val = ((hi << 8) | lo) & 0xFFFF
    if val & 0x8000:
        val -= 0x10000
    return val


def calc_checksum(data: bytes) -> int:
    """计算校验和 (取所有字节累加和的低8位)"""
    return sum(data) & 0xFF


# ============================================================
# 数据帧结构体
# ============================================================

@dataclass
class IMUTime:
    """时间数据"""
    year: int = 0
    month: int = 0
    day: int = 0
    hour: int = 0
    minute: int = 0
    second: int = 0
    millisecond: int = 0

    @classmethod
    def parse(cls, payload: bytes) -> "IMUTime":
        return cls(
            year=payload[0],
            month=payload[1],
            day=payload[2],
            hour=payload[3],
            minute=payload[4],
            second=payload[5],
            millisecond=bytes_to_short(payload[6], payload[7]),
        )


@dataclass
class IMUAcceleration:
    """加速度数据 (单位: m/s²)"""
    ax: float = 0.0
    ay: float = 0.0
    az: float = 0.0
    temperature: float = 0.0

    @classmethod
    def parse(cls, payload: bytes) -> "IMUAcceleration":
        ax = bytes_to_short(payload[0], payload[1]) / 32768.0 * 16.0 * 9.8
        ay = bytes_to_short(payload[2], payload[3]) / 32768.0 * 16.0 * 9.8
        az = bytes_to_short(payload[4], payload[5]) / 32768.0 * 16.0 * 9.8
        t = bytes_to_short(payload[6], payload[7]) / 100.0
        return cls(ax=ax, ay=ay, az=az, temperature=t)


@dataclass
class IMUGyroscope:
    """角速度数据 (单位: °/s)"""
    gx: float = 0.0
    gy: float = 0.0
    gz: float = 0.0

    @classmethod
    def parse(cls, payload: bytes) -> "IMUGyroscope":
        gx = bytes_to_short(payload[0], payload[1]) / 32768.0 * 2000.0
        gy = bytes_to_short(payload[2], payload[3]) / 32768.0 * 2000.0
        gz = bytes_to_short(payload[4], payload[5]) / 32768.0 * 2000.0
        return cls(gx=gx, gy=gy, gz=gz)


@dataclass
class IMUAngle:
    """角度数据 (单位: °)"""
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    version: int = 0

    @classmethod
    def parse(cls, payload: bytes) -> "IMUAngle":
        roll = bytes_to_short(payload[0], payload[1]) / 32768.0 * 180.0
        pitch = bytes_to_short(payload[2], payload[3]) / 32768.0 * 180.0
        yaw = bytes_to_short(payload[4], payload[5]) / 32768.0 * 180.0
        version = (payload[7] << 8) | payload[6]
        return cls(roll=roll, pitch=pitch, yaw=yaw, version=version)


@dataclass
class IMUMagnetometer:
    """磁场数据 (单位: LSB)"""
    hx: int = 0
    hy: int = 0
    hz: int = 0
    temperature: float = 0.0

    @classmethod
    def parse(cls, payload: bytes) -> "IMUMagnetometer":
        hx = bytes_to_short(payload[0], payload[1])
        hy = bytes_to_short(payload[2], payload[3])
        hz = bytes_to_short(payload[4], payload[5])
        t = bytes_to_short(payload[6], payload[7]) / 100.0
        return cls(hx=hx, hy=hy, hz=hz, temperature=t)


@dataclass
class IMUQuaternion:
    """四元数数据"""
    q0: float = 0.0
    q1: float = 0.0
    q2: float = 0.0
    q3: float = 0.0

    @classmethod
    def parse(cls, payload: bytes) -> "IMUQuaternion":
        return cls(
            q0=bytes_to_short(payload[0], payload[1]) / 32768.0,
            q1=bytes_to_short(payload[2], payload[3]) / 32768.0,
            q2=bytes_to_short(payload[4], payload[5]) / 32768.0,
            q3=bytes_to_short(payload[6], payload[7]) / 32768.0,
        )


@dataclass
class IMUPortStatus:
    """端口状态"""
    d0: int = 0
    d1: int = 0
    d2: int = 0
    d3: int = 0

    @classmethod
    def parse(cls, payload: bytes) -> "IMUPortStatus":
        return cls(
            d0=bytes_to_short(payload[0], payload[1]),
            d1=bytes_to_short(payload[2], payload[3]),
            d2=bytes_to_short(payload[4], payload[5]),
            d3=bytes_to_short(payload[6], payload[7]),
        )


@dataclass
class IMUFullData:
    """完整IMU数据 (一次采集可能包含多个帧)"""
    timestamp: float = 0.0
    time: Optional[IMUTime] = None
    acc: Optional[IMUAcceleration] = None
    gyro: Optional[IMUGyroscope] = None
    angle: Optional[IMUAngle] = None
    mag: Optional[IMUMagnetometer] = None
    port: Optional[IMUPortStatus] = None
    quat: Optional[IMUQuaternion] = None

    def update_from_type(self, frame_type: int, payload: bytes):
        """根据帧类型解析并更新对应字段"""
        if len(payload) != 8:
            return
        if frame_type == TYPE_TIME:
            self.time = IMUTime.parse(payload)
        elif frame_type == TYPE_ACC:
            self.acc = IMUAcceleration.parse(payload)
        elif frame_type == TYPE_GYRO:
            self.gyro = IMUGyroscope.parse(payload)
        elif frame_type == TYPE_ANGLE:
            self.angle = IMUAngle.parse(payload)
        elif frame_type == TYPE_MAG:
            self.mag = IMUMagnetometer.parse(payload)
        elif frame_type == TYPE_PORT:
            self.port = IMUPortStatus.parse(payload)
        elif frame_type == TYPE_QUAT:
            self.quat = IMUQuaternion.parse(payload)


# ============================================================
# 帧解析器
# ============================================================

class FrameParser:
    """IMU 数据帧解析器 (流式输入)"""

    def __init__(self):
        self._buf = bytearray()

    def feed(self, data: bytes) -> list:
        """
        喂入原始字节流，返回解析出的完整帧列表。
        每帧返回格式: (frame_type, payload_bytes, checksum)

        Raises:
            ValueError: 帧校验和错误
        """
        self._buf.extend(data)
        frames = []
        while len(self._buf) >= FRAME_LEN:
            # 查找帧头 0x55
            head_idx = self._buf.find(FRAME_HEAD)
            if head_idx < 0:
                break
            # 丢弃帧头之前的无效数据
            if head_idx > 0:
                logger.warning(f"丢弃 {head_idx} 字节无效数据")
                self._buf = self._buf[head_idx:]

            if len(self._buf) < FRAME_LEN:
                break

            frame = self._buf[:FRAME_LEN]
            frame_type = frame[1]
            payload = bytes(frame[2:10])
            checksum = frame[10]

            # 校验
            expected = calc_checksum(frame[:10])
            if checksum == expected:
                frames.append((frame_type, payload, checksum))
                self._buf = self._buf[FRAME_LEN:]
            else:
                logger.warning(
                    f"校验和错误: type=0x{frame_type:02X}, "
                    f"期望=0x{expected:02X}, 实际=0x{checksum:02X}"
                )
                # 跳过坏帧的帧头，继续查找
                self._buf = self._buf[1:]

        return frames


# ============================================================
# 命令构建工具
# ============================================================

def build_unlock_cmd() -> bytes:
    """构建解锁指令: FF AA 69 88 B5"""
    return bytes([READ_HEAD1, READ_HEAD2, CMD_KEY, 0x88, 0xB5])


def build_save_cmd() -> bytes:
    """构建保存指令: FF AA 00 00 00"""
    return bytes([READ_HEAD1, READ_HEAD2, CMD_SAVE, 0x00, 0x00])


def build_read_cmd(reg_addr: int) -> bytes:
    """构建读寄存器指令: FF AA 27 <ADDR> 00"""
    return bytes([READ_HEAD1, READ_HEAD2, CMD_READ_REG, reg_addr & 0xFF, 0x00])


def build_write_cmd(reg_addr: int, value: int) -> bytes:
    """
    构建写寄存器指令: FF AA <ADDR> <DATAL> <DATAH>
    value 为有符号或无符号 short
    """
    data_lo = value & 0xFF
    data_hi = (value >> 8) & 0xFF
    return bytes([READ_HEAD1, READ_HEAD2, reg_addr & 0xFF, data_lo, data_hi])


def mock_frame(type_id: int, payload: bytes) -> bytes:
    """模拟生成一帧数据(仅用于调试)"""
    assert len(payload) == 8, "payload必须为8字节"
    frame = bytes([FRAME_HEAD, type_id]) + payload
    chk = calc_checksum(frame)
    return frame + bytes([chk])


# ============================================================
# 简易导出
# ============================================================

__all__ = [
    "FRAME_HEAD", "FRAME_LEN",
    "TYPE_TIME", "TYPE_ACC", "TYPE_GYRO", "TYPE_ANGLE",
    "TYPE_MAG", "TYPE_PORT", "TYPE_PRESS", "TYPE_GPS",
    "TYPE_GPS_VEL", "TYPE_QUAT", "TYPE_GPS_PREC", "TYPE_READ_RSP",
    "bytes_to_short", "calc_checksum",
    "IMUTime", "IMUAcceleration", "IMUGyroscope", "IMUAngle",
    "IMUMagnetometer", "IMUQuaternion", "IMUPortStatus", "IMUFullData",
    "FrameParser",
    "build_unlock_cmd", "build_save_cmd",
    "build_read_cmd", "build_write_cmd", "mock_frame",
    "BAUD_RATE_MAP", "BAUD_RATE_REVERSE", "RRATE_MAP",
]
