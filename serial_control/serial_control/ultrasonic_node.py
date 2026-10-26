#!/usr/bin/env python3
"""
超声波驱动节点 (DJLK-003A 超声波模块, MODBUS-RTU over RS485/RS232)

硬件: 一个 DJLK-003A 模块, 通过 1 路串口 (默认 /dev/ttyS0, 115200/8/N/1)
      对外提供最多 4 个通道的距离, 单位 mm (大端 16bit)。
      本节点读取通道 1..N 的距离, 发布为 sensor_msgs/Range (供 nav2 costmap
      的 RangeSensorLayer 使用), 同时发布 visualization_msgs/Marker 便于 RViz 直观查看。

MODBUS-RTU 读距离帧:
  请求: [addr][0x03][reg_hi][reg_lo][qty_hi][qty_lo][crc_lo][crc_hi]
        reg = 0x0010 (通道1总距), qty = 通道数
  响应: [addr][0x03][byte_count][ch1_hi][ch1_lo]...[crc_lo][crc_hi]
        每个通道 2 字节大端, 单位 mm
"""
import time
import threading
import json
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
import serial

from std_msgs.msg import String
from sensor_msgs.msg import Range, LaserScan
from visualization_msgs.msg import Marker, MarkerArray


# ==================== MODBUS-RTU CRC16 ====================
def crc16_modbus(data: bytes) -> int:
    """标准 MODBUS CRC16 (poly 0x8005, init 0xFFFF, 结果低字节在前)"""
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc


class UltrasonicNode(Node):
    def __init__(self):
        super().__init__('ultrasonic_node')

        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('slave_id', 1)
        self.declare_parameter('num_channels', 3)
        # 通道顺序: ch1->front, ch2->right, ch3->left (左右已对换)
        # 注意: 读取原始顺序是 ch1=0x0010, ch2=0x0011, ch3=0x0012
        # 由于左右超声波数据反了, 这里把 right 和 left 的 frame/topic 对换
        self.declare_parameter(
            'frame_ids',
            ['front_ultrasonic', 'right_ultrasonic', 'left_ultrasonic'])
        self.declare_parameter(
            'topics',
            ['/ultrasonic/front', '/ultrasonic/right', '/ultrasonic/left'])
        self.declare_parameter(
            'scan_topics',
            ['/ultrasonic/scan/front', '/ultrasonic/scan/right', '/ultrasonic/scan/left'])
        self.declare_parameter('poll_period', 0.3)        # 秒, 规格响应时间约 1000ms
        self.declare_parameter('min_range', 0.10)          # m, 盲区 0-250mm
        self.declare_parameter('max_range', 4.0)           # m, 量程上限 5000mm
        self.declare_parameter('field_of_view', 0.5)       # rad, 波束角 <30°(~0.52)
        self.declare_parameter('out_of_range_mm', 5000)    # 超过此值视为无目标(清除)
        # 每通道独立的近距离过滤阈值(米):
        #   索引0=front(前, 防跌落), 索引1=right(右), 索引2=left(左)
        #   前超声波做防跌落, 阈值可单独设置
        self.declare_parameter(
            'keep_range_m_list',
            [1.5, 0.6, 0.6])                              # 各通道只发布此距离以内的障碍

        self.port = self.get_parameter('port').value
        self.baud = self.get_parameter('baud').value
        self.slave_id = int(self.get_parameter('slave_id').value)
        self.num_channels = int(self.get_parameter('num_channels').value)
        self.frame_ids = self.get_parameter('frame_ids').value
        self.topics = self.get_parameter('topics').value
        self.poll_period = float(self.get_parameter('poll_period').value)
        self.scan_topics = list(self.get_parameter('scan_topics').value)
        self.min_range = float(self.get_parameter('min_range').value)
        self.max_range = float(self.get_parameter('max_range').value)
        self.fov = float(self.get_parameter('field_of_view').value)
        self.out_of_range_mm = int(self.get_parameter('out_of_range_mm').value)
        self.keep_range_m_list = list(self.get_parameter('keep_range_m_list').value)
        if len(self.keep_range_m_list) < self.num_channels:
            # 不足则补齐为最后一个值
            while len(self.keep_range_m_list) < self.num_channels:
                self.keep_range_m_list.append(
                    self.keep_range_m_list[-1] if self.keep_range_m_list else 1.0)

        if self.num_channels > len(self.frame_ids) or self.num_channels > len(self.topics):
            self.get_logger().warn('num_channels 超过 frame_ids/topics 长度, 已截断')
            self.num_channels = min(self.num_channels, len(self.frame_ids), len(self.topics))

        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST)
        self.range_pubs = []
        for i in range(self.num_channels):
            self.range_pubs.append(self.create_publisher(Range, self.topics[i], qos))
        self.marker_pub = self.create_publisher(MarkerArray, '/ultrasonic/markers', 10)
        # 每个超声波单独发布 LaserScan (frame_id=超声波自身 frame, 朝向由 TF 决定)
        # 和雷达一样, voxel_layer 通过 TF 转换到 base_link
        self.scan_pubs = []
        for i in range(self.num_channels):
            self.scan_pubs.append(self.create_publisher(LaserScan, self.scan_topics[i], qos))

        try:
            self.ser = serial.Serial(
                self.port, self.baud,
                bytesize=8, parity='N', stopbits=1, timeout=1.0)
            self.get_logger().info(f'超声波串口已打开: {self.port} @ {self.baud}')
        except Exception as e:
            self.get_logger().error(f'无法打开串口 {self.port}: {e}')
            self.ser = None

        self._stop = False
        self._relay_busy = False   # 继电器事务进行中, 暂停超声波轮询, 保证总线安静(须在线程启动前初始化)
        self._ser_lock = threading.Lock()
        self._thread = threading.Thread(target=self._poll_loop, daemon=True)
        self._thread.start()

        # ============ 继电器控制 (4 路, MODBUS 从机地址=2, 与超声波共用同一串口) ============
        # 指令帧 hex 取自继电器文档: 02 06 <reg_hi><reg_lo> 00 <val> <crc_lo><crc_hi>
        #   寄存器 0x0000/0x0001/0x0002/0x0003 分别对应 Y1/Y2/Y3/Y4
        #   写值 0x0001=开, 0x0000=关
        self.RELAY_FRAMES = {
            (1, True):  bytes.fromhex('0206000000014839'),
            (1, False): bytes.fromhex('02060000000089F9'),
            (2, True):  bytes.fromhex('02060001000119F9'),
            (2, False): bytes.fromhex('020600010000D839'),
            (3, True):  bytes.fromhex('020600020001E9F9'),
            (3, False): bytes.fromhex('0206000200002839'),
            (4, True):  bytes.fromhex('020600030001B839'),
            (4, False): bytes.fromhex('02060003000079F9'),
        }
        self.relay_state = {1: False, 2: False, 3: False, 4: False}
        self.relay_cmd_sub = self.create_subscription(
            String, '/relay_cmd', self._relay_cmd_cb, 10)
        self.relay_status_pub = self.create_publisher(String, '/relay_status', 10)
        # 周期(5s)发布继电器实际状态, 便于网页/桥接端同步
        self.create_timer(5.0, self._publish_relay_status)
        # 启动后先发布一次初始状态
        self._publish_relay_status()

    # -------------------- MODBUS 请求帧 --------------------
    def _build_request(self) -> bytes:
        reg = 0x0010
        qty = self.num_channels
        frame = bytes([
            self.slave_id & 0xFF, 0x03,
            (reg >> 8) & 0xFF, reg & 0xFF,
            (qty >> 8) & 0xFF, qty & 0xFF,
        ])
        crc = crc16_modbus(frame)
        frame += bytes([crc & 0xFF, (crc >> 8) & 0xFF])
        return frame

    # -------------------- 轮询线程 --------------------
    def _poll_loop(self):
        while not self._stop and rclpy.ok():
            # 继电器事务期间让出总线, 避免超声波传感器回传与继电器帧在半双工总线上冲突
            if getattr(self, '_relay_busy', False):
                time.sleep(0.02)
                continue
            if self.ser is None:
                time.sleep(1.0)
                continue
            try:
                with self._ser_lock:
                    self.ser.reset_input_buffer()
                    self.ser.write(self._build_request())
                    expected = 1 + 1 + 1 + self.num_channels * 2 + 2
                    resp = self.ser.read(expected)
                if len(resp) != expected:
                    self.get_logger().warn(
                        f'超声波读取字节数异常: 收到 {len(resp)}, 期望 {expected}')
                    self._publish_clear()
                    time.sleep(self.poll_period)
                    continue
                if resp[0] != self.slave_id or resp[1] != 0x03:
                    self.get_logger().warn('超声波响应帧头异常')
                    self._publish_clear()
                    time.sleep(self.poll_period)
                    continue
                body = resp[:-2]
                crc_recv = resp[-2] | (resp[-1] << 8)
                if crc16_modbus(body) != crc_recv:
                    self.get_logger().warn('超声波 CRC 校验失败')
                    self._publish_clear()
                    time.sleep(self.poll_period)
                    continue
                bcount = resp[2]
                data = resp[3:3 + bcount]
                mm = [(data[i * 2] << 8) | data[i * 2 + 1]
                      for i in range(self.num_channels)]
                self._publish(mm)
            except Exception as e:
                self.get_logger().error(f'超声波轮询出错: {e}')
                self._publish_clear()
            time.sleep(self.poll_period)

    # -------------------- 距离换算 --------------------
    def _to_range(self, mm: int) -> float:
        if mm >= self.out_of_range_mm:
            return self.max_range          # 无目标 -> 满量程(供 costmap 清除)
        r = mm / 1000.0
        if r < self.min_range:
            r = self.min_range             # 盲区: 当作近距障碍
        if r > self.max_range:
            r = self.max_range
        return r

    # -------------------- 近距离过滤 --------------------
    # 只保留各通道 keep_range_m_list[i] 以内的障碍物, 0/无效/超距离全部当作"无目标"(满量程, 清除)
    # 这样只发布身边近距离的真实障碍, 更远的跳变数据不参与 costmap
    def _near_field_range(self, mm: int, idx: int) -> float:
        keep = self.keep_range_m_list[idx] if idx < len(self.keep_range_m_list) else 1.0
        if mm <= 0:                          # 0 值: 无效 -> 无目标
            return self.max_range
        r = mm / 1000.0
        if r > keep:                         # 超过该通道阈值: 丢弃 -> 无目标(清除)
            return self.max_range
        if r < self.min_range:
            r = self.min_range               # 盲区: 当作近距障碍
        return r

    # -------------------- 发布 --------------------
    def _publish(self, mm_list):
        now = self.get_clock().now().to_msg()
        ma = MarkerArray()

        # ===== 调试打印: 每个通道的距离值(近距离过滤后) =====
        debug_parts = []
        for i in range(self.num_channels):
            r = self._near_field_range(mm_list[i], i)
            debug_parts.append(f'{self.frame_ids[i]}={mm_list[i]}mm/{r:.3f}m')
        self.get_logger().info('超声波距离: ' + '  '.join(debug_parts))
        # =====================================

        for i in range(self.num_channels):
            r = self._near_field_range(mm_list[i], i)

            rng = Range()
            rng.header.stamp = now
            rng.header.frame_id = self.frame_ids[i]
            rng.radiation_type = Range.ULTRASOUND
            rng.field_of_view = self.fov
            rng.min_range = self.min_range
            rng.max_range = self.max_range
            rng.range = r
            self.range_pubs[i].publish(rng)

            m = Marker()
            m.header.stamp = now
            m.header.frame_id = self.frame_ids[i]
            m.ns = 'ultrasonic'
            m.id = i
            m.pose.orientation.w = 1.0
            if r >= self.max_range - 0.05:
                m.action = Marker.DELETE          # 无目标: 隐藏标记
            else:
                m.action = Marker.ADD
                m.type = Marker.SPHERE
                m.pose.position.x = r             # 沿传感器 +X 方向(波束中心)
                m.scale.x = m.scale.y = m.scale.z = 0.1
                t = max(0.0, min(1.0,
                       (r - self.min_range) / (self.max_range - self.min_range)))
                m.color.r = 1.0 - t               # 近: 红, 远: 绿
                m.color.g = t
                m.color.b = 0.0
                m.color.a = 0.9
            ma.markers.append(m)
        self.marker_pub.publish(ma)

        # ===== 额外: 每个超声波单独发布 LaserScan =====
        # frame_id = 超声波自身 frame, 朝向由 URDF 的 TF 决定 (和雷达一样)
        # 角度范围 ±fov/2, 整个波束范围填该超声波真实距离 (不经过过滤)
        # 无目标(读到大值)也填真实值, 超出 costmap obstacle_max_range 1.0 自然不标记/用于清除
        num_rays = 9
        angle_inc = self.fov / (num_rays - 1)
        for i in range(self.num_channels):
            # 直接取原始真实距离(mm->m), 不做 keep_range 过滤
            raw_mm = mm_list[i]
            if raw_mm <= 0 or raw_mm >= self.out_of_range_mm:
                # 无效/超量程: 填 max_range (清除)
                r = self.max_range
            else:
                r = raw_mm / 1000.0
                if r > self.max_range:
                    r = self.max_range
            scan = LaserScan()
            scan.header.stamp = now
            scan.header.frame_id = self.frame_ids[i]
            scan.angle_min = -self.fov / 2.0
            scan.angle_max = +self.fov / 2.0
            scan.angle_increment = angle_inc
            scan.time_increment = 0.0
            scan.scan_time = 0.1
            scan.range_min = self.min_range
            scan.range_max = self.max_range
            # 整个波束范围填同一个真实距离 (模拟超声波波束)
            scan.ranges = [r] * num_rays
            self.scan_pubs[i].publish(scan)
        # ================================================

    def _publish_clear(self):
        """读取失败时发布满量程, 让代价地图清除旧障碍"""
        self._publish([self.out_of_range_mm] * self.num_channels)

    # -------------------- 继电器指令 --------------------
    def _publish_relay_status(self):
        """发布 4 路继电器的实际状态 (JSON: {"states":{1:bool,...}})"""
        try:
            msg = String()
            msg.data = json.dumps({'states': self.relay_state})
            self.relay_status_pub.publish(msg)
        except Exception as e:
            self.get_logger().error(f'发布继电器状态失败: {e}')

    def _relay_cmd_cb(self, msg):
        """订阅 /relay_cmd, 接收 {"channel":1..4,"on":bool} 并下发 MODBUS 写指令"""
        try:
            d = json.loads(msg.data)
        except Exception:
            self.get_logger().warn('继电器指令 JSON 解析失败: ' + str(msg.data))
            return
        ch = int(d.get('channel', 0))
        on = bool(d.get('on', False))
        if ch not in (1, 2, 3, 4):
            self.get_logger().warn(f'继电器通道非法(channel={ch}), 仅支持 1..4')
            return
        frame = self.RELAY_FRAMES.get((ch, on))
        if frame is None:
            self.get_logger().warn(f'继电器指令不存在: (channel={ch}, on={on})')
            return
        if self.ser is None:
            self.get_logger().error('串口未打开, 无法发送继电器指令')
            return
        try:
            ser = self.ser
            self._relay_busy = True   # 先暂停超声波轮询, 抢到干净的发送窗口
            try:
                def _send_once():
                    # 先清空缓冲并等待, 让超声波传感器可能仍在进行的回传彻底结束,
                    # 避免半双工总线上两设备同时发送导致继电器收帧被冲掉
                    with self._ser_lock:
                        ser.reset_input_buffer()
                        time.sleep(0.06)
                        ser.reset_input_buffer()
                        n = ser.write(frame)   # 实际写出字节数
                        self.get_logger().info(
                            f'继电器 Y{ch} 已向串口写出 {n} 字节: {frame.hex(" ")}')
                        time.sleep(0.01)  # 半双工方向(DE/RE)切换余量
                        try:
                            return ser.read(len(frame))   # 读取继电器回显(0x06 写会原样回显)
                        except Exception:
                            return b''
                resp = _send_once()
                # 回显不一致(偶发总线争用)时重试一次
                if not (len(resp) == len(frame) and resp == frame):
                    self.get_logger().warn(
                        f'继电器 Y{ch} 首次回显异常(收到 {len(resp)} 字节: {resp.hex(" ")}), 重试一次')
                    resp = _send_once()
            finally:
                self._relay_busy = False
            # 只有回显帧与下发帧完全一致, 才认为继电器真正收到并动作
            ok = (len(resp) == len(frame) and resp == frame)
            if ok:
                self.relay_state[ch] = on
                self.get_logger().info(
                    f'继电器 Y{ch} -> {"开" if on else "关"} (回显一致, 已确认动作)')
            else:
                self.get_logger().warn(
                    f'继电器 Y{ch} 未收到有效回显(收到 {len(resp)} 字节: {resp.hex(" ")}) '
                    f'—— 总线争用或地址/校验不匹配')
            self._publish_relay_status()
        except Exception as e:
            self._relay_busy = False
            self.get_logger().error(f'发送继电器指令失败: {e}')

    # -------------------- 清理 --------------------
    def destroy_node(self):
        self._stop = True
        if getattr(self, 'ser', None) is not None:
            try:
                self.ser.close()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = UltrasonicNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
