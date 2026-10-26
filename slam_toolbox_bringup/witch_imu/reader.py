"""
WitMotion IMU 串口读取器。

支持 RK3588 板载 ttyS3，RS232 通信。
读取加速度、角速度、角度、磁场、四元数等数据。
"""

import time
import threading
import logging
from typing import Optional, Callable

import serial

from .protocol import (
    FRAME_HEAD, FRAME_LEN,
    TYPE_TIME, TYPE_ACC, TYPE_GYRO, TYPE_ANGLE,
    TYPE_MAG, TYPE_PORT, TYPE_QUAT, TYPE_READ_RSP,
    IMUFullData,
    IMUAcceleration, IMUGyroscope, IMUAngle,
    IMUMagnetometer, IMUQuaternion, IMUPortStatus, IMUTime,
    FrameParser,
    build_unlock_cmd, build_save_cmd,
    build_read_cmd, build_write_cmd,
    BAUD_RATE_MAP, BAUD_RATE_REVERSE,
    calc_checksum,
)

logger = logging.getLogger(__name__)


class IMUReader:
    """
    维特智能 IMU 串口读取器。

    支持两种使用模式:
    1. 轮询模式: 调用 get_data() 获取最新数据
    2. 回调模式: 传入 callback 函数，每帧数据实时回调

    使用示例::

        imu = IMUReader(port="/dev/ttyS3", baud=9600)
        imu.open()

        # 方式1: 轮询
        data = imu.get_data()
        print(data.angle.yaw)

        # 方式2: 回调
        def on_data(data):
            print(f"Yaw: {data.angle.yaw:.2f}°")

        imu.set_callback(on_data)
        imu.close()
    """

    # 默认输出内容: 加速度 + 角速度 + 角度 + 磁场 + 端口状态
    DEFAULT_RSW = 0x003E  # bit1=ACC, bit2=GYRO, bit3=ANGLE, bit4=MAG, bit5=PORT

    # 帧结束判断超时 (秒) — 用于 collect_data()
    FRAME_TIMEOUT = 0.5

    def __init__(
        self,
        port: str = "/dev/ttyS3",
        baud: int = 9600,
        timeout: float = 0.1,
        rsw: Optional[int] = None,
    ):
        """
        Args:
            port: 串口设备路径，默认 /dev/ttyS3 (RK3588)
            baud: 波特率，默认 9600
            timeout: 串口读超时(秒)
            rsw: 输出内容设置 (0x02寄存器值)，None 表示不修改
        """
        self.port = port
        self.baud = baud
        self.timeout = timeout
        self.rsw = rsw if rsw is not None else self.DEFAULT_RSW

        self._ser: Optional[serial.Serial] = None
        self._parser = FrameParser()
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()
        self._callback: Optional[Callable[[IMUFullData], None]] = None
        self._latest: IMUFullData = IMUFullData()

        # 统计
        self.frame_count: int = 0
        self.error_count: int = 0

    # ---- 串口操作 ----

    def open(self) -> None:
        """打开串口并启动读取线程"""
        if self._ser and self._ser.is_open:
            logger.warning("串口已打开")
            return

        logger.info(f"打开串口 {self.port}, 波特率 {self.baud}")
        self._ser = serial.Serial(
            port=self.port,
            baudrate=self.baud,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=self.timeout,
        )
        self._running = True
        self._thread = threading.Thread(target=self._read_loop, daemon=True, name="imu-reader")
        self._thread.start()
        logger.info("IMU 读取线程已启动")

    def close(self) -> None:
        """关闭串口和读取线程"""
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        if self._ser and self._ser.is_open:
            self._ser.close()
            logger.info("串口已关闭")

    @property
    def is_open(self) -> bool:
        return self._ser is not None and self._ser.is_open

    # ---- 命令发送 ----

    def _send_cmd(self, cmd: bytes, delay: float = 0.2) -> None:
        """发送原始命令字节"""
        if not self._ser or not self._ser.is_open:
            raise RuntimeError("串口未打开")
        self._ser.write(cmd)
        self._ser.flush()
        time.sleep(delay)

    def unlock(self) -> None:
        """发送解锁指令"""
        logger.debug("发送解锁指令")
        self._send_cmd(build_unlock_cmd())

    def save(self) -> None:
        """发送保存指令"""
        logger.debug("发送保存指令")
        self._send_cmd(build_save_cmd())

    def read_register(self, reg_addr: int) -> bytes:
        """
        读取指定寄存器 (返回4个寄存器的原始响应帧payload)。
        注意: 读取会返回 reg_addr ~ reg_addr+3 共4个寄存器的值。

        Returns:
            4字节原始数据 (REG1L, REG1H, REG2L, REG2H, REG3L, REG3H, REG4L, REG4H)
        """
        cmd = build_read_cmd(reg_addr)
        self._send_cmd(cmd, delay=0.05)
        # 等待返回帧
        start = time.time()
        while time.time() - start < 1.0:
            raw = self._ser.read(FRAME_LEN)
            if len(raw) == FRAME_LEN and raw[0] == FRAME_HEAD and raw[1] == TYPE_READ_RSP:
                expected = calc_checksum(raw[:10])
                if raw[10] == expected:
                    return bytes(raw[2:10])
            if len(raw) > 0:
                # 尝试重新同步
                idx = raw.find(FRAME_HEAD)
                if idx >= 0 and len(raw) - idx >= FRAME_LEN:
                    frame = raw[idx:idx + FRAME_LEN]
                    if frame[1] == TYPE_READ_RSP and frame[10] == calc_checksum(frame[:10]):
                        return bytes(frame[2:10])
        raise TimeoutError(f"读取寄存器 0x{reg_addr:02X} 超时")

    def write_register(self, reg_addr: int, value: int) -> None:
        """
        写入寄存器 (自动执行 解锁→写入→保存 流程，符合协议要求)。
        """
        logger.debug(f"写寄存器 0x{reg_addr:02X} = {value} (0x{value:04X})")
        self.unlock()
        self._send_cmd(build_write_cmd(reg_addr, value))
        self.save()

    def set_baud_rate(self, baud: int) -> None:
        """修改传感器波特率 (注意: 修改后需要重新连接)"""
        val = BAUD_RATE_REVERSE.get(baud)
        if val is None:
            raise ValueError(f"不支持的波特率: {baud}, 支持: {list(BAUD_RATE_MAP.values())}")
        self.unlock()
        self._send_cmd(build_write_cmd(0x04, val))
        # 切换波特率后重新连接
        self.save()
        logger.info(f"波特率已修改为 {baud}, 需要重新打开串口")

    def set_output_rate(self, hz: float) -> None:
        """设置数据输出速率 (0.2, 0.5, 1, 2, 5, 10, 20, 50, 100, 200 Hz)"""
        rate_map_rev = {v: k for k, v in {
            0x01: 0.2, 0x02: 0.5, 0x03: 1, 0x04: 2,
            0x05: 5, 0x06: 10, 0x07: 20, 0x08: 50, 0x09: 100, 0x0B: 200
        }.items()}
        val = rate_map_rev.get(hz)
        if val is None:
            raise ValueError(f"不支持的输出速率: {hz}Hz")
        self.write_register(0x03, val)

    def set_output_content(self, rsw: int) -> None:
        """
        设置输出内容。
        rsw 的每个 bit 对应:
            bit0=TIME, bit1=ACC, bit2=GYRO, bit3=ANGLE,
            bit4=MAG, bit5=PORT, bit6=PRESS, bit7=GPS,
            bit8=VELOCITY, bit9=QUATER, bit10=GSA
        """
        self.write_register(0x02, rsw)
        self.rsw = rsw

    def restart(self) -> None:
        """重启传感器"""
        self.unlock()
        self._send_cmd(bytes([0xFF, 0xAA, 0x00, 0xFF, 0x00]))
        self.save()

    def factory_reset(self) -> None:
        """恢复出厂设置"""
        self.unlock()
        self._send_cmd(bytes([0xFF, 0xAA, 0x00, 0x01, 0x00]))
        self.save()

    def init_output(
        self,
        output_rate: int = 10,
        output_content: int = None,
    ) -> None:
        """
        初始化传感器数据输出（解锁→写寄存器→保存）。

        当传感器上电后不主动输出数据时，调用此方法激活输出。
        依次设置: 输出内容(0x02) → 回传速率(0x03) → 上电自动输出(0x2D)

        Args:
            output_rate: 输出频率 (Hz), 支持 0.2/0.5/1/2/5/10/20/50/100/200, 默认 10
            output_content: RSW寄存器值，None=默认(加速度+角速度+角度+磁场+端口)
        """
        if output_content is None:
            output_content = self.DEFAULT_RSW

        rate_val = {v: k for k, v in {
            0x01: 0.2, 0x02: 0.5, 0x03: 1, 0x04: 2,
            0x05: 5, 0x06: 10, 0x07: 20, 0x08: 50, 0x09: 100, 0x0B: 200
        }.items()}.get(float(output_rate))
        if rate_val is None:
            rate_val = 0x06  # 默认 10Hz

        logger.info(f"初始化传感器输出: 内容=0x{output_content:04X}, 速率={output_rate}Hz")

        # 1. 解锁
        self.unlock()

        # 2. 设置输出内容
        self._send_cmd(build_write_cmd(0x02, output_content))

        # 3. 设置回传速率
        time.sleep(0.1)
        self._send_cmd(build_write_cmd(0x03, rate_val))

        # 4. 开启上电自动输出
        time.sleep(0.1)
        self._send_cmd(build_write_cmd(0x2D, 0x0001))

        # 5. 保存
        self.save()
        logger.info("传感器输出初始化完成")

    def yaw_zero(self) -> None:
        """Z轴航向角置零 (需六轴算法模式)"""
        self.unlock()
        self._send_cmd(bytes([0xFF, 0xAA, 0x01, 0x04, 0x00]), delay=3.0)
        self.save()

    def accel_calibration(self) -> None:
        """加速度校准 (模块正面向上放置)"""
        self.unlock()
        # 进入校准
        self._send_cmd(bytes([0xFF, 0xAA, 0x01, 0x01, 0x00]))
        time.sleep(4.0)
        # 退出校准
        self._send_cmd(bytes([0xFF, 0xAA, 0x01, 0x00, 0x00]))
        self.save()

    # ---- 数据读取 ----

    def get_data(self) -> IMUFullData:
        """获取最新一帧完整 IMU 数据 (线程安全)"""
        with self._lock:
            return self._latest

    def set_callback(self, callback: Optional[Callable[[IMUFullData], None]]) -> None:
        """设置数据回调函数"""
        self._callback = callback

    def collect_data(self, duration: float) -> IMUFullData:
        """
        阻塞式采集指定时长，返回汇总后的 IMUFullData。
        适用于一次性读取场景。
        """
        data = IMUFullData()
        start = time.time()
        while time.time() - start < duration:
            raw = self._ser.read(FRAME_LEN)
            if len(raw) < FRAME_LEN:
                continue
            try:
                frames = self._parser.feed(raw)
                for frame_type, payload, _ in frames:
                    data.update_from_type(frame_type, payload)
            except Exception:
                continue
        data.timestamp = time.time()
        return data

    # ---- 内部 ----

    def _read_loop(self) -> None:
        """串口读线程主循环"""
        while self._running:
            try:
                raw = self._ser.read(FRAME_LEN)
                if len(raw) < FRAME_LEN:
                    continue

                # 喂入解析器
                frames = self._parser.feed(raw)
                if not frames:
                    continue

                new_data = IMUFullData(timestamp=time.time())

                for frame_type, payload, chk in frames:
                    try:
                        new_data.update_from_type(frame_type, payload)
                        self.frame_count += 1
                    except Exception as e:
                        self.error_count += 1
                        logger.debug(f"解析帧 0x{frame_type:02X} 失败: {e}")

                # 合并到最新数据 (保留上次已收到但本次没收到的字段)
                with self._lock:
                    merged = self._latest
                    if new_data.time is not None:
                        merged.time = new_data.time
                    if new_data.acc is not None:
                        merged.acc = new_data.acc
                    if new_data.gyro is not None:
                        merged.gyro = new_data.gyro
                    if new_data.angle is not None:
                        merged.angle = new_data.angle
                    if new_data.mag is not None:
                        merged.mag = new_data.mag
                    if new_data.port is not None:
                        merged.port = new_data.port
                    if new_data.quat is not None:
                        merged.quat = new_data.quat
                    merged.timestamp = new_data.timestamp
                    self._latest = merged

                # 回调
                if self._callback:
                    with self._lock:
                        data_copy = self._latest
                    try:
                        self._callback(data_copy)
                    except Exception as e:
                        logger.error(f"回调函数异常: {e}")

            except serial.SerialException as e:
                logger.error(f"串口异常: {e}")
                time.sleep(0.5)
            except Exception as e:
                logger.debug(f"读取异常: {e}")
                time.sleep(0.01)

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.close()

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass


# ============================================================
# 便捷顶层函数 (无需了解细节即可使用)
# ============================================================

def quick_read(
    port: str = "/dev/ttyS3",
    baud: int = 9600,
    duration: float = 1.0,
) -> IMUFullData:
    """
    快速读取 IMU 数据 (打开→读取→关闭)。

    Args:
        port: 串口路径
        baud: 波特率
        duration: 采集时长(秒)

    Returns:
        IMUFullData: 汇总后的数据

    示例::

        data = quick_read("/dev/ttyS3", baud=9600, duration=2.0)
        print(f"横滚={data.angle.roll:.1f}° 俯仰={data.angle.pitch:.1f}° 航向={data.angle.yaw:.1f}°")
    """
    reader = IMUReader(port=port, baud=baud)
    reader.open()
    try:
        time.sleep(0.5)  # 等待首帧
        return reader.collect_data(duration)
    finally:
        reader.close()


def continuous_read(
    port: str = "/dev/ttyS3",
    baud: int = 9600,
    callback: Optional[Callable[[IMUFullData], None]] = None,
) -> IMUReader:
    """
    持续读取 IMU 数据 (返回 reader 对象，需要手动 close)。

    示例::

        reader = continuous_read("/dev/ttyS3", baud=9600,
            callback=lambda d: print(f"{d.angle.yaw:.1f}°"))
        time.sleep(30)
        reader.close()
    """
    reader = IMUReader(port=port, baud=baud)
    reader.set_callback(callback)
    reader.open()
    return reader
