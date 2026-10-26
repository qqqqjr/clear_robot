"""
WitMotion IMU (WT901/JY901 系列) Python 驱动包。

用于 RK3588 板载 ttyS3 (RS232) 读取 IMU 数据。

快速使用::

    from witch_imu import IMUReader

    reader = IMUReader(port="/dev/ttyS3", baud=9600)
    reader.open()
    data = reader.get_data()
    print(f"Yaw={data.angle.yaw:.1f}°")
    reader.close()
"""

from .reader import IMUReader, quick_read, continuous_read
from .protocol import (
    IMUFullData, IMUTime,
    IMUAcceleration, IMUGyroscope, IMUAngle,
    IMUMagnetometer, IMUQuaternion, IMUPortStatus,
    FrameParser,
    FRAME_HEAD, FRAME_LEN,
    TYPE_TIME, TYPE_ACC, TYPE_GYRO, TYPE_ANGLE,
    TYPE_MAG, TYPE_PORT, TYPE_QUAT, TYPE_READ_RSP,
    BAUD_RATE_MAP, BAUD_RATE_REVERSE, RRATE_MAP,
    build_unlock_cmd, build_save_cmd,
    build_read_cmd, build_write_cmd,
    calc_checksum, bytes_to_short,
)

__version__ = "1.0.0"
__all__ = [
    "IMUReader", "quick_read", "continuous_read",
    "IMUFullData", "IMUTime",
    "IMUAcceleration", "IMUGyroscope", "IMUAngle",
    "IMUMagnetometer", "IMUQuaternion", "IMUPortStatus",
    "FrameParser",
]
