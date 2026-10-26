# cover_path 接口文档（机器人清扫路径规划 + 跟踪）

本文档面向**网页/上位机对接开发者**，说明如何调用机器人提供的**弓形覆盖路径规划**与**路径跟踪执行**接口。

整体由 `cover_path` 包实现，分三层：

```
┌────────────────────────────────────────────────────────────┐
│  ① 规划层  cover_path_node     弓形覆盖路径规划（Service）    │
│  ② 执行层  path_tracker        Pure Pursuit 跟踪（Action）   │
│  ③ 桥接层  cover_path_bridge   监听 /cover_path → 触发 Action │
└────────────────────────────────────────────────────────────┘
```

完整清扫流程：
```
网页 → ①规划 Service 拿路径 → ②跟踪 Action 执行（全程反馈进度）
```

---

## 一、弓形覆盖路径规划（核心接口）

**服务名**：`/compute_cover_path`
**接口类型**：`cover_path_interfaces/srv/ComputeCoverPath`
**节点**：`cover_path_node`

### 1.1 请求（Request）

| 字段 | 类型 | 说明 |
|------|------|------|
| `polygon` | `geometry_msgs/Point32[]` | 外多边形顶点，**顺时针排列**，至少 3 点 |
| `holes` | `CoverPathHole[]` | 内孔（障碍物）列表，每个孔为**逆时针**排列的顶点；无孔传空数组 |

**`CoverPathHole`** 结构：
| 字段 | 类型 | 说明 |
|------|------|------|
| `points` | `geometry_msgs/Point32[]` | 内孔顶点，逆时针排列 |

**`geometry_msgs/Point32`** 字段：`float32 x`、`float32 y`、`float32 z`（z 通常为 0）。

> 坐标单位：**米**。坐标系由服务响应中的 `path.header.frame_id` 表明（默认 `map`，可用参数 `output_frame` 改为 `odom`）。

### 1.2 响应（Response）

| 字段 | 类型 | 说明 |
|------|------|------|
| `path` | `CoverPath` | 覆盖路径 |

**`CoverPath`** 结构：
| 字段 | 类型 | 说明 |
|------|------|------|
| `header` | `std_msgs/Header` | `frame_id`（坐标系）、`stamp`（时间戳） |
| `waypoints` | `CoverWaypoint[]` | 轨迹点列表 |

**`CoverWaypoint`** 结构：
| 字段 | 类型 | 说明 |
|------|------|------|
| `x` | `float64` | 横坐标（米） |
| `y` | `float64` | 纵坐标（米） |
| `yaw` | `float64` | 朝向（弧度），机器人该点的期望航向 |

> **响应约定**：
> - 外多边形少于 3 点，或规划失败时，返回 `waypoints` 为空的 `CoverPath`（`frame_id` 正常填充）。
> - 每个 `waypoint` 带 `yaw`，是机器人沿路径的切线方向，供对齐/执行使用。

### 1.3 调用示例

#### 命令行（curl / CLI 调试）
```bash
# 矩形地块 10m x 5m，无孔
ros2 service call /compute_cover_path cover_path_interfaces/srv/ComputeCoverPath \
  "{polygon: [{x: 0.0, y: 0.0}, {x: 10.0, y: 0.0}, {x: 10.0, y: 5.0}, {x: 0.0, y: 5.0}], holes: []}"
```

#### Python（rclpy）
```python
from rclpy.node import Node
from rclpy import init, spin_until_future_complete, shutdown
from cover_path_interfaces.srv import ComputeCoverPath

class PlannerClient(Node):
    def __init__(self):
        super().__init__('planner_client')
        self.cli = self.create_client(ComputeCoverPath, '/compute_cover_path')
        while not self.cli.wait_for_service(timeout_sec=5.0):
            self.get_logger().info('waiting for /compute_cover_path ...')

    def plan(self, polygon, holes=None):
        req = ComputeCoverPath.Request()
        for x, y in polygon:
            p = req.polygon.add()
            p.x, p.y, p.z = float(x), float(y), 0.0
        for hole in holes or []:
            hp = req.holes.add()
            for x, y in hole:
                p = hp.points.add()
                p.x, p.y, p.z = float(x), float(y), 0.0
        fut = self.cli.call_async(req)
        spin_until_future_complete(self, fut)
        path = fut.result().path
        # 提取轨迹点
        return [(w.x, w.y, w.yaw) for w in path.waypoints]
```

### 1.4 同时发布的话题（可选，供可视化/跟踪）

规划成功时，节点还会发布以下话题：

| 话题 | 类型 | 说明 |
|------|------|------|
| `/cover_path` | `nav_msgs/Path` | 标准路径消息（含位姿四元数），供 nav2 / 跟踪使用 |
| `/cover_polygon_marker` | `visualization_msgs/Marker` | 外多边形边界线框（rviz 可视化） |
| `/cover_block_marker` | `visualization_msgs/Marker` | 分块凸包多边形（rviz 可视化，不同颜色） |

---

## 二、路径跟踪执行（Action）

**Action 名**：`/track_path`
**接口类型**：`cover_path_interfaces/action/TrackPath`
**节点**：`path_tracker`

> 建议网页端直接用 Action（比 Service 更适合长任务：有进度、可取消）。

### 2.1 Goal（请求）

| 字段 | 类型 | 说明 |
|------|------|------|
| `path` | `nav_msgs/Path` | 要跟踪的覆盖路径（由规划 Service 返回后转成 `nav_msgs/Path`） |
| `navigate_to_start` | `bool` | `true`=先用 Nav2 导航到路径起点再跟踪；`false`=在当前位置直接开始跟踪 |

### 2.2 Feedback（进度，持续推送）

| 字段 | 类型 | 说明 |
|------|------|------|
| `state` | `int32` | 状态机编号：0=IDLE,1=NAVIGATING,2=ORIENTING,3=TRACKING,4=DONE |
| `phase_name` | `string` | 阶段名：`IDLE/NAVIGATING/ORIENTING/TRACKING/DONE` |
| `progress_percent` | `float32` | 完成百分比 0.0~100.0 |
| `remaining_distance` | `float32` | 剩余弧长（米） |
| `obstacle_blocked` | `bool` | 是否正被障碍物阻塞（暂停等待中） |
| `current_x` | `float32` | 机器人当前 x（米） |
| `current_y` | `float32` | 机器人当前 y（米） |

### 2.3 Result（结果）

| 字段 | 类型 | 说明 |
|------|------|------|
| `success` | `bool` | 是否成功完成 |
| `message` | `string` | 成功/失败原因描述 |
| `elapsed_seconds` | `float32` | 总耗时（秒） |

### 2.4 抢占语义

- 支持**抢占**：新 goal 到达会自动取消正在执行的旧任务，转向新路径。
- 支持**取消**：客户端可随时 `cancel_goal()`，机器人会停车并终止当前跟踪。

---

## 三、桥接层（可选，话题自动触发）

**节点**：`cover_path_bridge`
**订阅**：`/cover_path`（`nav_msgs/Path`）
**行为**：一旦 `/cover_path` 有新路径发布，自动调用 `/track_path` Action 执行。
**转发**：`/track_bridge_status`（`std_msgs/String`）汇总状态，供上位机/网页观察。

> 适用场景：规划节点发布路径到 `/cover_path` 话题，桥接自动触发跟踪，无需网页直接调 Action。

---

## 四、启动方式

```bash
# 完整链路：规划 + 跟踪 + 桥接
ros2 launch cover_path track_path.launch.py

# 可选开关
ros2 launch cover_path track_path.launch.py bridge:=false       # 不启动桥接
ros2 launch cover_path track_path.launch.py planner:=false      # 不启动规划节点
ros2 launch cover_path track_path.launch.py navigate_to_start:=false  # 不 Nav2 导航到起点
```

---

## 五、终端调用示例（快速验证）

> 以下命令可直接在机器人终端复制运行，前提是已 `source install/setup.bash` 并启动对应节点。

### 5.1 先启动

```bash
cd ~/Share/clean_robot
source install/setup.bash
ros2 launch cover_path track_path.launch.py   # 规划 + 跟踪 + 桥接
```

### 5.2 调用规划 Service（弓形覆盖路径）

```bash
# 无孔：10m x 5m 矩形（外多边形顺时针）
ros2 service call /compute_cover_path cover_path_interfaces/srv/ComputeCoverPath \
  "{polygon: [{x: 0.0, y: 0.0}, {x: 10.0, y: 0.0}, {x: 10.0, y: 5.0}, {x: 0.0, y: 5.0}], holes: []}"
```

**带一个矩形内孔**（障碍物 2m×2m，孔顶点逆时针）：
```bash
ros2 service call /compute_cover_path cover_path_interfaces/srv/ComputeCoverPath \
  "{polygon: [{x: 0.0, y: 0.0}, {x: 10.0, y: 0.0}, {x: 10.0, y: 5.0}, {x: 0.0, y: 5.0}], holes: [{points: [{x: 4.0, y: 1.5}, {x: 4.0, y: 3.5}, {x: 6.0, y: 3.5}, {x: 6.0, y: 1.5}]}]}"
```

**带一个不规则内孔**（近圆形障碍物，逆时针）：
```bash
ros2 service call /compute_cover_path cover_path_interfaces/srv/ComputeCoverPath \
  "{polygon: [{x: 0.0, y: 0.0}, {x: 10.0, y: 0.0}, {x: 10.0, y: 5.0}, {x: 0.0, y: 5.0}], holes: [{points: [{x: 3.0, y: 2.0}, {x: 3.0, y: 3.0}, {x: 4.5, y: 3.5}, {x: 6.0, y: 3.0}, {x: 6.0, y: 2.0}, {x: 4.5, y: 1.5}]}]}"
```

**多个内孔**（两个矩形障碍物）：
```bash
ros2 service call /compute_cover_path cover_path_interfaces/srv/ComputeCoverPath \
  "{polygon: [{x: 0.0, y: 0.0}, {x: 10.0, y: 0.0}, {x: 10.0, y: 5.0}, {x: 0.0, y: 5.0}], holes: [
    {points: [{x: 2.0, y: 1.0}, {x: 2.0, y: 2.0}, {x: 3.0, y: 2.0}, {x: 3.0, y: 1.0}]},
    {points: [{x: 7.0, y: 3.0}, {x: 7.0, y: 4.0}, {x: 8.0, y: 4.0}, {x: 8.0, y: 3.0}]}
  ]}"
```

> **方向要求**：外多边形 `polygon` 顺时针、内孔 `holes` 逆时针。方向反了会导致收缩/分块异常。

响应示例（节选）：
```
cover_path_interfaces.srv.ComputeCoverPath_Response(
  path=cover_path_interfaces.msg.CoverPath_(
    header=std_msgs.msg.Header_(stamp=..., frame_id='map'),
    waypoints=[...x, y, yaw...]))
```

### 5.3 查看规划发布的路径话题

```bash
# 监听 /cover_path，规划成功后会发布（也可观察桥接是否自动触发跟踪）
ros2 topic echo /cover_path --once
```

### 5.4 直接发跟踪 Action（不经过桥接，手动验证跟踪）

```bash
# 手动发一个简单的矩形路径给 /track_path 执行（navigate_to_start=false 表示就地开始）
ros2 action send_goal /track_path cover_path_interfaces/action/TrackPath \
  "{path: {header: {frame_id: 'map'}, poses: [
    {pose: {position: {x: 0.0, y: 0.0}}},
    {pose: {position: {x: 2.0, y: 0.0}}},
    {pose: {position: {x: 2.0, y: 2.0}}},
    {pose: {position: {x: 0.0, y: 2.0}}}
  ]}, navigate_to_start: false}"
```

带进度反馈：
```bash
ros2 action send_goal /track_path cover_path_interfaces/action/TrackPath \
  --feedback \
  "{path: {header: {frame_id: 'map'}, poses: [
    {pose: {position: {x: 0.0, y: 0.0}}},
    {pose: {position: {x: 2.0, y: 0.0}}}
  ]}, navigate_to_start: false}"
```

### 5.5 通过桥接自动触发（发布到 /cover_path）

桥接会监听 `/cover_path` 并自动调 Action：
```bash
ros2 topic pub -r 1 /cover_path nav_msgs/msg/Path \
  "{header: {frame_id: 'map'}, poses: [
    {pose: {position: {x: 0.0, y: 0.0}}},
    {pose: {position: {x: 3.0, y: 0.0}}},
    {pose: {position: {x: 3.0, y: 3.0}}}
  ]}"
```

### 5.6 查看跟踪状态

```bash
# 桥接汇总状态
ros2 topic echo /track_bridge_status

# 查看可用 action 服务器
ros2 action list
ros2 action info /track_path
```

### 5.7 交互式取消 Action（测试停止）

`ros2 action send_goal` 运行时按 `Ctrl+C` 即发送取消，观察机器人是否停车。

---

## 六、可调参数

### 6.1 规划参数（`config/cover_params.yaml`，节点 `cover_path_node`）

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `sweep_width` | 0.5 | 刷盘覆盖宽度（米）= 弓形扫描线间距 |
| `wall_margin` | 0.35 | 靠墙收缩余量（米） |
| `scan_end_margin` | 0.5 | 扫描线两端额外收缩（米），给 U 形回转留空间 |
| `turn_radius` | 0.3 | 最小转弯半径（米） |
| `sweep_angle` | -1.0 | 扫描方向（度），-1=自动选最优 |
| `arc_resolution_deg` | 5.0 | 弧线采样间隔（度） |
| `big_hole_threshold` | 2.0 | 大孔阈值（米），超过则分块 |
| `block_shrink_ratio` | 0.1 | 分块后子块内收比例 |
| `smooth_path` | true | 是否启用平滑 |
| `smooth_iterations` | 5 | 平滑迭代次数 |
| `output_frame` | map | 轨迹坐标系：`map` 或 `odom` |
| `edge_mode` | true | 是否先延边再弓形覆盖 |
| `edge_offset` | 0.48 | 延边离墙距离（米） |
| `edge_corner_radius` | 0.6 | 延边拐角圆角大小（米） |

### 6.2 跟踪参数（`config/path_tracker_params.yaml`，节点 `path_tracker`）

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `action_name` | `/track_path` | Action 名 |
| `map_frame` | map | 定位坐标系 |
| `cmd_vel_topic` | `/cmd_vel` | 速度指令话题 |
| `control_rate` | 20.0 | 控制频率（Hz） |
| `lookahead_distance` | 0.5 | 前视距离（米） |
| `lookahead_min` | 0.2 | 最小前视距离（米） |
| `max_linear_speed` | 0.25 | 最大线速度（m/s） |
| `max_angular_speed` | 0.6 | 最大角速度（rad/s） |
| `goal_tolerance` | 0.15 | 终点到达容差（米） |
| `safety_distance` | 0.12 | 激光安全距离（米） |
| `enable_safety_stop` | true | 是否启用雷达避障急停 |
| `v_min` | 0.05 | 保底最低线速度（m/s） |
| `k_cap` | 5.0 | 最大曲率上限 |

---

## 七、网页对接建议

### 7.1 推荐方案：rosbridge

接入 `rosbridge_server`（WebSocket），前端用 `roslibjs`：

```js
// 1. 调规划 Service
const srv = new ROSLIB.Service({ ros, name: '/compute_cover_path',
    serviceType: 'cover_path_interfaces/srv/ComputeCoverPath' });
const req = new ROSLIB.ServiceRequest({
    polygon: [{x:0,y:0,z:0}, {x:10,y:0,z:0}, {x:10,y:5,z:0}, {x:0,y:5,z:0}],
    holes: []
});
srv.callService(req, (resp) => {
    // resp.path.waypoints: [{x, y, yaw}, ...]
    // → 转成 nav_msgs/Path 发给 /track_path action
});

// 2. 发跟踪 Action
const ac = new ROSLIB.ActionClient({ ros, serverName: '/track_path',
    actionName: 'cover_path_interfaces/action/TrackPath' });
const goal = new ROSLIB.Goal({ actionClient: ac,
    goalMessage: { path: navPath, navigate_to_start: true } });
goal.on('feedback', (fb) => { /* 更新进度条 */ });
goal.on('result', (res) => { /* 完成回调 */ });
goal.send();          // 发送
goal.cancel();        // 停止
```

### 7.2 最小闭环（网页侧）
1. 前端画一块地（多边形顶点，**顺时针**）→ 调 `/compute_cover_path` 拿到弓形路径。
2. 把路径转成 `nav_msgs/Path` → 作为 `/track_path` 的 goal 发送。
3. 监听 `feedback.progress_percent` 和 `phase_name` 显示清扫进度。
4. 需要停止时 `goal.cancel()`。

---

## 八、关键注意点

1. **顶点方向**：外多边形**顺时针**、内孔**逆时针**。方向反了可能导致收缩方向错误或规划异常。
2. **最少点数**：外多边形至少 3 点，否则返回空路径。
3. **坐标一致**：规划返回的 `frame_id` 需与机器人当前定位坐标系一致（`map` 或 `odom`），否则跟踪会偏。
4. **action 优于 service**：长任务（清扫）务必用 Action `/track_path`，不要用 Service 阻塞等待。
