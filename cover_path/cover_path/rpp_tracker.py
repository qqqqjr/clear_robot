#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
RPP 路径跟踪器 + 雷达避障版 —— ROS1 版本。

在 rpp_tracker.py 基础上增加:
- 订阅 /scan (sensor_msgs/LaserScan)
- 检测前方 ±OBSTACLE_ANGLE_DEG 范围内是否有障碍物 < OBSTACLE_DIST_M
- 有障碍物时暂停发速度（原地等待），障碍物离开后自动恢复跟踪
- 不终止跟踪流程

用法: python rpp_tracker2.py <名字>
示例: python rpp_tracker2.py 15   ->  加载 /home/dayang/clean_robot/src/path/15.yaml
"""

import os
import sys
import math
import json
import uuid
import yaml
import rospy
import tf
import paho.mqtt.client as mqtt
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan

PATH_DIR = "/home/ztl/cartographer_ws/src/demo2/PATH"
MAP_FRAME = "map"
BASE_FRAME = "base_link"

# ==================== 可调参数（在这里改） ====================
OBSTACLE_ANGLE_DEG = 40     # 前方 ±20 度范围检测障碍物
OBSTACLE_DIST_M = 0.5       # 障碍物距离阈值（米）
OBSTACLE_MIN_RANGE = 0.05   # 忽略小于此距离的读数（噪点/自身结构反射）
OBSTACLE_MIN_POINTS = 3     # 至少这么多个点< 阈值才判定有障碍物（过滤单点噪声）
SCAN_TOPIC = "/scan"         # 雷达话题

# ==================== MQTT 配置 ====================
MQTT_BROKER = "mqtt.kciot.net"
MQTT_PORT = 1883
MQTT_USER = "admin"
MQTT_PASS = "admin"
# =============================================================


# ==================== MQTT 工具 ====================

def get_raspberry_pi_serial():
    try:
        with open('/proc/cpuinfo', 'r') as f:
            for line in f:
                if line.startswith('Serial'):
                    return line.strip().split(':')[1].strip()
    except Exception:
        return "unknown"


def create_mqtt_client():
    serial_no = get_raspberry_pi_serial()
    topic = "recvFromRos/" + serial_no
    client_id = "rpp-tracker-" + serial_no + "-" + str(uuid.uuid4())
    client = mqtt.Client(client_id=client_id)
    client.username_pw_set(username=MQTT_USER, password=MQTT_PASS)
    try:
        client.connect(MQTT_BROKER, MQTT_PORT, 60)
        client.loop_start()
        rospy.loginfo("MQTT 已连接: %s, 发送话题: %s", MQTT_BROKER, topic)
    except Exception as e:
        rospy.logerr("MQTT 连接失败: %s", str(e))
        client = None
    return client, topic


# ==================== 工具函数 ====================

def _dist(a, b):
    return math.hypot(b[0] - a[0], b[1] - a[1])


def _point_on_seg(seg_a, seg_b, p):
    ax, ay = seg_a
    bx, by = seg_b
    px, py = p
    dx = bx - ax
    dy = by - ay
    l2 = dx * dx + dy * dy
    if l2 < 1e-12:
        return (ax, ay, 0.0)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / l2))
    return (ax + t * dx, ay + t * dy, t)


def _norm_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


# ==================== 加载 YAML 路径 ====================

def load_path_from_yaml(yaml_file):
    if not os.path.isfile(yaml_file):
        return None, None
    with open(yaml_file, "r") as f:
        data = yaml.safe_load(f)
    waypoints = data.get("waypoints", [])
    if len(waypoints) < 2:
        return None, None

    xy = [(float(wp[0]), float(wp[1])) for wp in waypoints]
    s = [0.0]
    for i in range(1, len(xy)):
        s.append(s[-1] + _dist(xy[i - 1], xy[i]))
    return xy, s


# ==================== RPP 跟踪节点（带雷达避障） ====================

class RPPTracker2(object):
    def __init__(self, path_xy, path_s):
        rospy.init_node("rpp_tracker2", anonymous=True)

        # ---------- RPP 参数 ----------
        self.lookahead = rospy.get_param("~lookahead_dist", 0.5)
        self.v_des = rospy.get_param("~desired_linear_vel", 0.22)
        self.omega_max = rospy.get_param("~max_angular_vel", 0.6)
        self.goal_tol = rospy.get_param("~goal_tolerance", 0.15)
        self.control_freq = rospy.get_param("~control_frequency", 20.0)
        self.cmd_topic = rospy.get_param("~cmd_vel_topic", "/cmd_vel")
        self.map_frame = rospy.get_param("~map_frame", MAP_FRAME)
        self.base_frame = rospy.get_param("~base_frame", BASE_FRAME)

        # ---------- 避障参数 ----------
        self.obstacle_angle = rospy.get_param("~obstacle_angle_deg", OBSTACLE_ANGLE_DEG)
        self.obstacle_dist = rospy.get_param("~obstacle_dist_m", OBSTACLE_DIST_M)
        self.obstacle_min_range = rospy.get_param("~obstacle_min_range", OBSTACLE_MIN_RANGE)
        self.obstacle_min_points = rospy.get_param("~obstacle_min_points", OBSTACLE_MIN_POINTS)
        self.scan_topic = rospy.get_param("~scan_topic", SCAN_TOPIC)

        # ---------- 路径 ----------
        self.path_xy = path_xy
        self.path_s = path_s

        # ---------- 状态 ----------
        self.tracking = False
        self.obstacle_detected = False
        self.was_blocked = False

        # ---------- TF & 话题 ----------
        self.listener = tf.TransformListener()
        rospy.Subscriber(self.scan_topic, LaserScan, self.scan_cb)
        self.cmd_pub = rospy.Publisher(self.cmd_topic, Twist, queue_size=10)

        # ---------- MQTT ----------
        self.mqtt_client, self.mqtt_topic = create_mqtt_client()

        rospy.loginfo(
            "RPPTracker2 已启动: 路径 %d 点 / %.2f m, TF: %s->%s, cmd_vel=%s, "
            "lookahead=%.2fm, v=%.2f | 避障: ±%d°, %.2fm, scan=%s",
            len(self.path_xy), self.path_s[-1],
            self.map_frame, self.base_frame, self.cmd_topic,
            self.lookahead, self.v_des,
            self.obstacle_angle, self.obstacle_dist, self.scan_topic)

        self._wait_and_start()

    # -------------------- 获取 map 下位姿 --------------------

    def _get_robot_pose(self):
        try:
            (trans, rot) = self.listener.lookupTransform(
                self.map_frame, self.base_frame, rospy.Time(0))
            yaw = tf.transformations.euler_from_quaternion(rot)[2]
            return (trans[0], trans[1], yaw)
        except (tf.LookupException, tf.ConnectivityException,
                tf.ExtrapolationException):
            return None

    # -------------------- 等待 TF 就绪 --------------------

    def _wait_and_start(self):
        rate = rospy.Rate(2)
        rospy.loginfo("等待 TF (%s -> %s) 就绪...", self.map_frame, self.base_frame)
        while not rospy.is_shutdown():
            if self._get_robot_pose() is not None:
                break
            rospy.loginfo_throttle(3, "等待 TF: %s -> %s ...",
                                   self.map_frame, self.base_frame)
            rate.sleep()

        if rospy.is_shutdown():
            return

        self.tracking = True
        rospy.loginfo("TF 已就绪，开始 RPP 跟踪！")

        period = 1.0 / self.control_freq
        rospy.Timer(rospy.Duration(period), self.control_loop)

    # -------------------- 雷达回调 --------------------

    def scan_cb(self, msg):
        half_angle_rad = math.radians(self.obstacle_angle)
        hit_count = 0

        for i, r in enumerate(msg.ranges):
            if math.isnan(r) or math.isinf(r):
                continue
            if r < self.obstacle_min_range or r > msg.range_max:
                continue
            angle = msg.angle_min + i * msg.angle_increment
            if -half_angle_rad <= angle <= half_angle_rad:
                if r < self.obstacle_dist:
                    hit_count += 1
                    if hit_count >= self.obstacle_min_points:
                        break

        detected = hit_count >= self.obstacle_min_points
        self.obstacle_detected = detected

        if detected and not self.was_blocked:
            rospy.logwarn("前方 ±%d° 内检测到障碍物 (%d点 < %.2fm)，暂停跟踪",
                          self.obstacle_angle, hit_count, self.obstacle_dist)
        elif not detected and self.was_blocked:
            rospy.loginfo("障碍物已离开，恢复跟踪")
        self.was_blocked = detected

    # -------------------- MQTT 通知上位机 --------------------

    def _mqtt_notify_finish(self):
        if self.mqtt_client is None:
            rospy.logwarn("MQTT 未连接，无法通知上位机")
            return
        try:
            msg = json.dumps({"cmd": "inNavPoint"}, ensure_ascii=False, indent=2)
            self.mqtt_client.publish(self.mqtt_topic, msg.encode('utf-8'), qos=0)
            rospy.loginfo("MQTT 已发送 inNavPoint -> %s", self.mqtt_topic)
        except Exception as e:
            rospy.logerr("MQTT 发送失败: %s", str(e))

    # -------------------- 控制核心 --------------------

    def control_loop(self, event):
        if not self.tracking:
            return

        if self.obstacle_detected:
            self.cmd_pub.publish(Twist())
            return

        pose = self._get_robot_pose()
        if pose is None:
            return

        rx, ry, theta = pose
        robot = (rx, ry)
        xy = self.path_xy
        s_arr = self.path_s
        n = len(xy)

        # 1. 找最近点
        best_s = 0.0
        best_d = 1e9
        for i in range(n - 1):
            cx, cy, t = _point_on_seg(xy[i], xy[i + 1], robot)
            d = _dist(robot, (cx, cy))
            if d < best_d:
                best_d = d
                seg_len = s_arr[i + 1] - s_arr[i]
                best_s = s_arr[i] + t * seg_len if seg_len > 1e-9 else s_arr[i]

        d_last = _dist(robot, xy[-1])
        if d_last < best_d:
            best_s = s_arr[-1]
            best_d = d_last

        # 2. 前视弧长
        s_look = min(best_s + self.lookahead, s_arr[-1])

        # 3. 到达终点
        if s_look >= s_arr[-1] - 1e-6 and d_last <= self.goal_tol:
            self.tracking = False
            self.cmd_pub.publish(Twist())
            self._mqtt_notify_finish()
            rospy.loginfo("已到达路径终点，已通知上位机，程序退出")
            rospy.signal_shutdown("到达终点")
            return

        # 4. 插值前视点
        k = 0
        for k in range(n - 1):
            if s_arr[k + 1] >= s_look:
                break
        if k >= n - 1:
            k = n - 2
        seg_len = s_arr[k + 1] - s_arr[k]
        t = (s_look - s_arr[k]) / seg_len if seg_len > 1e-9 else 1.0
        t = max(0.0, min(1.0, t))
        tx = xy[k][0] + t * (xy[k + 1][0] - xy[k][0])
        ty = xy[k][1] + t * (xy[k + 1][1] - xy[k][1])

        # 5. 纯追踪控制律
        dx = tx - rx
        dy = ty - ry
        L = math.hypot(dx, dy)
        if L < 1e-6:
            self.cmd_pub.publish(Twist())
            return

        angle_to_target = math.atan2(dy, dx)
        alpha = _norm_angle(angle_to_target - theta)

        curvature = 2.0 * math.sin(alpha) / L
        omega = self.v_des * curvature
        omega = max(-self.omega_max, min(self.omega_max, omega))

        cmd = Twist()
        cmd.linear.x = self.v_des
        cmd.angular.z = omega
        self.cmd_pub.publish(cmd)


def main():
    argv = rospy.myargv(argv=sys.argv)
    if len(argv) < 2:
        print("用法: python rpp_tracker2.py <名字>")
        print("示例: python rpp_tracker2.py 15  ->  加载 %s/15.yaml" % PATH_DIR)
        sys.exit(1)

    name = argv[1]
    if not name.endswith(".yaml"):
        name = name + ".yaml"
    yaml_file = os.path.join(PATH_DIR, name)

    path_xy, path_s = load_path_from_yaml(yaml_file)
    if path_xy is None:
        print("错误: 无法加载路径文件 %s （文件不存在或路点不足）" % yaml_file)
        sys.exit(1)

    print("已加载路径: %s (%d 点, %.2f m)" % (yaml_file, len(path_xy), path_s[-1]))

    tracker = RPPTracker2(path_xy, path_s)
    rospy.spin()


if __name__ == "__main__":
    main()
