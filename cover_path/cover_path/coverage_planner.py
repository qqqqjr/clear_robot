#!/usr/bin/env python3
"""覆盖路径规划核心算法。

输入: 顺时针排列的多边形顶点 + 可选内孔列表
输出: 轨迹点列表 [(x, y, yaw), ...]

流程: 收缩地块 → 分类孔 → 生成平行线(全段保留) → 小孔合并 →
      连通分量分块 → 每块独立规划 → 块间连接
"""
import heapq
import math
from typing import List, Tuple, Optional

from shapely.geometry import Polygon, LineString, Point, MultiPoint
from shapely.affinity import rotate as shapely_rotate

Point2D = Tuple[float, float]
Waypoint = Tuple[float, float, float]  # (x, y, yaw)
Hole = List[Point2D]  # 逆时针排列的孔顶点


class CoveragePlanner:
    """覆盖路径规划器。

    Args:
        sweep_width: 平行线间距(米)，等于刷盘覆盖宽度
        wall_margin: 靠墙收缩量(米)
        turn_radius: 最小转弯半径(米)
        sweep_angle: 扫描角度(度)，-1表示自动选择最优方向
        arc_resolution_deg: 弧线采样间隔(度)
        big_hole_threshold: 大孔阈值(米)，障碍物沿扫描垂直方向宽度超过此值分块
    """

    def __init__(
        self,
        sweep_width: float = 0.5,
        wall_margin: float = 0.3,
        turn_radius: float = 0.3,
        sweep_angle: float = -1.0,
        arc_resolution_deg: float = 5.0,
        big_hole_threshold: float = 1.5,
        block_shrink_ratio: float = 0.5,
        smooth_path: bool = True,
        smooth_iterations: int = 5,
        edge_mode: bool = False,
        edge_offset: float = 0.15,
        edge_corner_radius: float = 0.3,
    ):
        self.sweep_width = sweep_width
        self.wall_margin = wall_margin
        self.scan_end_margin = 0.3  # 扫描线两端额外收缩(给U形回转+前置设备留空间)
        self.turn_radius = turn_radius
        self.sweep_angle = sweep_angle
        self.arc_resolution_deg = arc_resolution_deg
        self.big_hole_threshold = big_hole_threshold
        self.block_shrink_ratio = block_shrink_ratio
        self.smooth_path = smooth_path
        self.smooth_iterations = smooth_iterations
        # 延边模式: 先沿多边形边界内缩走一圈, 再接弓形覆盖中间
        self.edge_mode = edge_mode
        self.edge_offset = edge_offset   # 延边离墙距离(刷盘贴墙距离)
        self.edge_corner_radius = edge_corner_radius  # 延边拐角圆弧半径(固定值, 0=不圆化)

    # ==================== 公共接口 ====================

    def plan(
        self,
        polygon_points: List[Point2D],
        holes: Optional[List[Hole]] = None,
    ) -> List[Waypoint]:
        """规划覆盖路径 — 包装平滑步骤。

        当 edge_mode=True 时: 先沿边界内缩走一圈延边, 再接弓形覆盖中间。
        延边路径绕回起点附近后, 内部弓形也从延边终点附近开始, 衔接顺滑。
        """
        # 在延边模式下, 第一次先用默认起点跑一次, 拿到 inner 起点位置, 据此计算
        # 延边出口点, 再用"延边出口点作为 start_xy 提示"重跑, 让弓形从靠近出口的
        # 那一行、那一端开始, 衔接处方向自然对齐, 消除生硬甩尾。
        boundary_preview = None  # 缓存延边, 避免重复生成
        export_pt: Optional[Point2D] = None
        if self.edge_mode:
            trajectory_first = self._plan_impl(polygon_points, holes)
            inner_start = trajectory_first[0][:2] if trajectory_first else None

            boundary_preview = self._generate_boundary_path(
                polygon_points, holes or [], self.edge_offset)
            if boundary_preview and inner_start is not None:
                best_i = 0
                best_d = float('inf')
                for i, (x, y, _) in enumerate(boundary_preview):
                    d = math.hypot(x - inner_start[0], y - inner_start[1])
                    if d < best_d:
                        best_d = d
                        best_i = i
                export_pt = boundary_preview[best_i][:2]
                print(f"[cover_path] 预计延边出口=({export_pt[0]:.2f},"
                      f"{export_pt[1]:.2f}), 距 inner 起点={best_d:.2f}m")

            if export_pt is not None:
                trajectory = self._plan_impl(polygon_points, holes,
                                             start_xy=export_pt)
            else:
                trajectory = trajectory_first
        else:
            trajectory = self._plan_impl(polygon_points, holes)

        # ---- 延边模式: 内部弓形前, 先沿边界走一圈 ----
        if self.edge_mode:
            # 延边复用上面 preview 的结果, 避免重复生成
            boundary = boundary_preview if boundary_preview else \
                self._generate_boundary_path(
                    polygon_points, holes or [], self.edge_offset)
            print(f"[cover_path] 延边生成点数={len(boundary)}, "
                  f"起始=({boundary[0][0]:.2f},{boundary[0][1]:.2f}) "
                  f"结束=({boundary[-1][0]:.2f},{boundary[-1][1]:.2f}) "
                  f"offset={self.edge_offset}m")
            boundary_len = len(boundary) if boundary else 0
            if boundary:
                trajectory = self._prepend_boundary(boundary, trajectory)
            else:
                print("[cover_path] 延边路径生成失败, 跳过延边")
        else:
            boundary_len = 0

        # 平滑分两段处理:
        #   1) 内部弓形部分(整段) → 移动平均 safe, 不涉及密集采样
        #   2) 延边部分 → 【不】做整体移动平均; 绕边已有 edge_corner_radius 贝塞尔
        #      圆角, 圆角点密集(步长 ~0.05m), 整体移动平均会把圆角"塌陷"
        #      成尖刺(实测: 两接近直角被拉成尖锐 V 形)
        #   3) 衔接处(延边终点→弓形起点) → 用三次贝塞尔替换为平滑过渡曲线,
        #      端点切线分别沿"延边末段方向"和"弓形首行方向", 移动平均无法
        #      把大角度差缩成弧, 只有贝塞尔(切线独立可控)能做这种过渡。
        if self.smooth_path and len(trajectory) >= 3:
            inner_part = list(trajectory[boundary_len:])
            if len(inner_part) >= 3:
                inner_part = self._catmull_rom_smooth(
                    inner_part, self.smooth_iterations)
                trajectory = trajectory[:boundary_len] + inner_part

            # 衔接处用贝塞尔替换
            if boundary_len > 0 and len(inner_part) >= 1:
                trajectory = self._bezier_junction(
                    trajectory, boundary_len,
                    samples=12,
                    head_window=6,
                    tail_window=6)

            # 方案A(全面改造): 逐点高曲率贝塞尔替换, 磨掉扫描线连接处/其它残留尖角。
            # 对整个轨迹做, 覆盖弓形内部 U 形回转连接、以及未被前两步覆盖的尖锐折点。
            # 【已禁用 2026-08-14】: 该函数对 U 形回转(行间连接弧)误判为"尖角"并再次
            #   贝塞尔化, 叠加 _catmull_rom_smooth 后把半圆弧鼓成大圆环, 形成绕圈。
            #   行间回转弧本就是设计好的半圆, 无需再处理; 剩余尖角交给 nav2 局部平滑。
            # trajectory = self._smooth_sharp_corners(
            #     trajectory, sharp_deg=35.0, samples=12)

        return trajectory

    def _prepend_boundary(
        self, boundary: List[Waypoint], inner: List[Waypoint]
    ) -> List[Waypoint]:
        """把延边路径放在内部弓形之前, 并在衔接处做平滑连接。

        延边路径是闭合一圈, 内部弓形从它绕圈的某个位置出发。
        选延边路径上离内部弓形起点最近的点作为"出口", 从那里断开延边,
        使延边终点→内部弓形起点的距离最短, 衔接自然。
        """
        if not boundary or not inner:
            return boundary + inner

        inner_start = inner[0][:2]

        # 找边界上离内部弓形起点最近的点索引 → 作为延边出口(终点)
        # 延边与弓形的衔接由 _plan_single_block 调整弓形起点处理, 出口点只管最近
        best_i = 0
        best_d = float('inf')
        for i, (x, y, _) in enumerate(boundary):
            d = math.hypot(x - inner_start[0], y - inner_start[1])
            if d < best_d:
                best_d = d
                best_i = i

        n = len(boundary)
        # 从 best_i 的下一个点开始, 沿边界走一圈回到 best_i 点
        # 这样延边覆盖整圈, 且终点(best_i)离内部弓形起点最近
        reordered = boundary[best_i + 1:] + boundary[:best_i + 1]

        # 连接段: 延边终点(最后一个点) 与内部弓形起点之间如果较远, 直线连接
        full = list(reordered)
        last = full[-1]
        if math.hypot(last[0] - inner_start[0], last[1] - inner_start[1]) > 0.15:
            yaw = math.atan2(inner_start[1] - last[1], inner_start[0] - last[0])
            full.append((last[0], last[1], yaw))
        full.extend(inner)
        return full

    def _plan_impl(
        self,
        polygon_points: List[Point2D],
        holes: Optional[List[Hole]] = None,
        start_xy: Optional[Point2D] = None,
    ) -> List[Waypoint]:
        """规划覆盖路径。

        Args:
            polygon_points: 外多边形顶点(顺时针排列)
            holes: 内孔列表(每个孔逆时针排列)，无孔时为 None 或 []
            start_xy: 弓形起点目标位置(通常是延边出口点)。
                      非 None 时, 弓形会从最接近该点的行端点开始, 方向沿扫描方向,
                      让延边→弓形衔接处的切线差最小, 消除生硬甩尾。
                      None 时, 仍按默认从最上面一行正向开始。

        Returns:
            轨迹点列表 [(x, y, yaw), ...]
        """
        holes = holes or []

        # A* 导航约束多边形(原始地块, 不收缩, 用于块间寻路)
        nav_polygon = self._build_nav_polygon(polygon_points, holes)

        # --- 第1步: 收缩地块 ---
        use_margin = self.wall_margin
        working_area, hole_polygons = self._shrink_area(polygon_points, holes, use_margin)
        if working_area.is_empty or working_area.area < 1e-6:
            raise ValueError(
                f"收缩后地块为空(area={working_area.area:.4f})"
            )

        # 大孔完全切开地块后会变成 MultiPolygon → 分别规划各子区域
        if working_area.geom_type == 'MultiPolygon':
            return self._plan_multi_polygon(working_area, nav_polygon)

        # --- 第2步: 确定扫描方向 ---
        if self.sweep_angle < 0:
            angle = self._find_optimal_angle(working_area)
        else:
            angle = math.radians(self.sweep_angle)

        # --- 第3步: 生成所有扫描线段(每行可能有多段) ---
        rows = self._generate_all_segments(working_area, angle)
        if not rows:
            raise ValueError("未生成任何扫描线，地块太小或sweep_width太大")

        # --- 如果没有孔，检查凹分解再规划 ---
        if not hole_polygons:
            sub_polys = self._decompose_concave_polygon(working_area, angle)
            if len(sub_polys) > 1:
                print(f"[cover_path] concave decomposed: {len(sub_polys)} parts")
                trajectories = []
                for sub in sub_polys:
                    try:
                        trajectories.append(
                            self._plan_no_hole(sub, angle))
                    except ValueError:
                        continue
                return self._connect_trajectories(
                    trajectories, nav_polygon)
            return self._plan_single_block(rows, start_xy=start_xy)

        # --- 第4步: 分类孔(大/小) ---
        big_hole_ids = self._classify_holes(hole_polygons, angle)
        print(f"[cover_path] big_hole_ids={big_hole_ids}")

        # --- 第5步: 大孔几何切分多边形(梯形分解) ---
        if big_hole_ids:
            sub_polys = self._split_polygon_at_holes(
                working_area, hole_polygons, big_hole_ids, angle
            )
            if len(sub_polys) > 1:
                # 各子块内收，消除相邻块边界重叠扫描线
                shrink = self.block_shrink_ratio * self.sweep_width
                trajectories = []
                for sub in sub_polys:
                    sub_shrunk = sub.buffer(-shrink)
                    if sub_shrunk.is_empty or sub_shrunk.area < 1e-6:
                        continue
                    # 提取子块内的小孔（大孔已被切掉，剩余 interiors 都是小孔）
                    sub_small_holes: List[Polygon] = []
                    if (sub_shrunk.geom_type == 'Polygon'
                            and sub_shrunk.interiors):
                        for interior in sub_shrunk.interiors:
                            sub_small_holes.append(Polygon(interior))
                    try:
                        if sub_small_holes:
                            rows = self._generate_all_segments(sub_shrunk, angle)
                            rows = self._merge_small_hole_gaps(
                                rows, sub_small_holes, set(), sub_shrunk)
                            trajectories.append(self._plan_single_block(
                                rows, start_xy=start_xy))
                        else:
                            trajectories.append(
                                self._plan_no_hole(sub_shrunk, angle))
                    except ValueError:
                        continue
                return self._connect_trajectories(trajectories, nav_polygon)

        # --- 第6-7步: 连通分量分块 → 小孔合并(在分块后, 各块独立绕行) ---
        blocks = self._decompose_blocks(rows, hole_polygons, big_hole_ids, angle)
        print(f"[cover_path] blocks={len(blocks)}")
        trajectories = []
        for block in blocks:
            block = self._merge_small_hole_gaps(
                block, hole_polygons, big_hole_ids, working_area)
            trajectories.append(self._plan_single_block(block, start_xy=start_xy))
        return self._connect_trajectories(trajectories, nav_polygon)

    def _plan_no_hole(self, polygon: Polygon, angle: float) -> List[Waypoint]:
        """对单个(子)多边形生成覆盖路径，无孔逻辑。"""
        rows = self._generate_all_segments(polygon, angle)
        if not rows:
            raise ValueError("子区域无扫描线")
        return self._plan_single_block(rows)

    def debug_blocks(
        self,
        polygon_points: List[Point2D],
        holes: Optional[List[Hole]] = None,
    ) -> List[Polygon]:
        """调试用：返回每个分块的凸包多边形，用于 rviz 可视化。"""
        holes = holes or []

        working_area, hole_polygons = self._shrink_area(polygon_points, holes)
        if working_area.is_empty:
            return []

        if self.sweep_angle < 0:
            angle = self._find_optimal_angle(working_area)
        else:
            angle = math.radians(self.sweep_angle)

        # MultiPolygon 场景：每个子多边形就是一个块
        if working_area.geom_type == 'MultiPolygon':
            result = []
            for sub in working_area.geoms:
                if sub.geom_type == 'Polygon':
                    result.append(Polygon(sub.exterior))
                else:
                    result.append(sub.convex_hull)
            return result

        rows = self._generate_all_segments(working_area, angle)
        if not rows:
            return []

        if not hole_polygons:
            # 无孔：整个区域一个块
            hull = MultiPoint(
                [pt for row in rows for seg in row
                 for pt in seg.coords]
            ).convex_hull
            return [hull] if not hull.is_empty else []

        big_hole_ids = self._classify_holes(hole_polygons, angle)
        if big_hole_ids:
            sub_polys = self._split_polygon_at_holes(
                working_area, hole_polygons, big_hole_ids, angle
            )
            return sub_polys

        blocks = self._decompose_blocks(rows, hole_polygons, big_hole_ids, angle)

        result = []
        for block in blocks:
            pts = []
            for row in block:
                for seg in row:
                    pts.extend(seg.coords)
            if pts:
                hull = MultiPoint(pts).convex_hull
                if not hull.is_empty:
                    result.append(hull)

        return result

    # ==================== 凹多边形凸分解 ====================

    def _is_convex(self, polygon: Polygon) -> bool:
        """判断多边形是否近似凸（面积接近凸包）。"""
        hull = polygon.convex_hull
        return hull.area - polygon.area < max(polygon.area * 0.02, 0.1)

    def _decompose_concave_polygon(
        self, polygon: Polygon, angle: float, depth: int = 0
    ) -> List[Polygon]:
        """凹多边形凸分解: 过凹顶点画扫描法向线切分。

        在旋转坐标系中切竖直线，递归直至全部分块凸化。
        """
        if depth > 20:
            return [polygon]
        if self._is_convex(polygon):
            return [polygon]

        # 旋转到扫描线水平
        rotated = shapely_rotate(polygon, -math.degrees(angle), origin=(0, 0))
        coords = list(rotated.exterior.coords)[:-1]
        n = len(coords)
        if n < 3:
            return [polygon]

        # 收集凹顶点的 x 坐标（CCW 多边形中 cross<0 → 凹，>180°）
        concave_xs = []
        for i in range(n):
            prev = coords[(i - 1) % n]
            curr = coords[i]
            nxt = coords[(i + 1) % n]
            v1 = (curr[0] - prev[0], curr[1] - prev[1])
            v2 = (nxt[0] - curr[0], nxt[1] - curr[1])
            cross = v1[0] * v2[1] - v1[1] * v2[0]
            # cross 接近 0 是平角(直边), 只记明显凹角避免浮点误判
            if cross < -1e-3:
                concave_xs.append(curr[0])

        if not concave_xs:
            return [polygon]

        concave_xs = sorted(set(concave_xs))

        BIG = 50000.0
        sub_polys = [rotated]

        min_sub_ratio = 0.25  # 切出来的子块面积 < 原 25% 就不切这刀 (避免连接条被当独立块)
        for cx in concave_xs:
            cut_line = LineString([(cx, -BIG), (cx, BIG)])
            next_subs: List[Polygon] = []
            skip_cut = False
            for sub in sub_polys:
                if cut_line.intersects(sub):
                    orig_area = sub.area
                    # 用微 buffer 确保切割线穿过内部而不是仅擦边
                    result = sub.difference(cut_line.buffer(1e-6))
                    new_subs = []
                    if result.geom_type == 'Polygon':
                        if not result.is_empty:
                            new_subs.append(result)
                    elif result.geom_type == 'MultiPolygon':
                        for g in result.geoms:
                            if g.geom_type == 'Polygon' and not g.is_empty:
                                new_subs.append(g)
                    elif result.geom_type == 'GeometryCollection':
                        for g in result.geoms:
                            if g.geom_type == 'Polygon' and not g.is_empty:
                                new_subs.append(g)
                    else:
                        next_subs.append(sub)
                        continue
                    # 检查切出来的子块是否过小 (相对原面积)
                    if new_subs:
                        min_new = min(g.area for g in new_subs)
                        if min_new < orig_area * min_sub_ratio:
                            skip_cut = True
                            break
                        # 检查是否过窄 (长宽比 > 4 → 细长条, 也不该切)
                        for g in new_subs:
                            if g.area > 1e-6:
                                _, _, w, h = g.bounds
                                length = max(w, h)
                                width = min(w, h)
                                if width > 1e-6 and length / width > 4:
                                    skip_cut = True
                                    break
                    if skip_cut:
                        break
                    next_subs.extend(new_subs)
                else:
                    next_subs.append(sub)

            # 切完没有增加块数 → 这根线无效，跳过
            if len(next_subs) <= len(sub_polys):
                continue
            # 切出了过小的子块 → 跳过这刀
            if skip_cut:
                continue
            sub_polys = next_subs

        # 旋转回原始坐标系，并递归检查每个子多边形
        result: List[Polygon] = []
        for sub in sub_polys:
            if sub.is_empty or sub.area < 1e-6:
                continue
            unrot = shapely_rotate(sub, math.degrees(angle), origin=(0, 0))
            if unrot.is_empty or unrot.area < 1e-6:
                continue
            result.extend(
                self._decompose_concave_polygon(unrot, angle, depth + 1))

        # 如果没有分出多块（切不动凹形），直接返回原多边形
        if len(result) <= 1:
            return [polygon]

        return result

    # ==================== MultiPolygon 处理 ====================

    def _plan_multi_polygon(
        self, multi_polygon, nav_polygon: Polygon
    ) -> List[Waypoint]:
        """大孔完全切开地块时，shapely 产生 MultiPolygon，逐个子多边形规划。

        各子多边形独立规划，然后贪心+A*连接。
        """
        trajectories: List[List[Waypoint]] = []

        for sub in multi_polygon.geoms:
            sub_holes = []
            if sub.interiors:
                for interior in sub.interiors:
                    sub_holes.append(list(interior.coords))
            pts = list(sub.exterior.coords)[:-1]
            try:
                trajectories.append(self._plan_impl(pts, sub_holes))
            except ValueError:
                continue

        return self._connect_trajectories(trajectories, nav_polygon)

    # ==================== 第1步: 收缩地块 ====================

    def _shrink_area(
        self,
        polygon_points: List[Point2D],
        holes: List[Hole],
        outer_margin: float = None,
    ) -> Tuple[Polygon, List[Polygon]]:
        """收缩外多边形和内孔。

        outer_margin: 外边界收缩量, None 则用 self.wall_margin
        孔始终向外扩张 self.wall_margin

        Returns:
            (working_area, hole_polygons)
        """
        if outer_margin is None:
            outer_margin = self.wall_margin

        outer = Polygon(polygon_points)
        if not outer.is_valid:
            outer = outer.buffer(0)

        hole_polys = []
        for h in holes:
            hp = Polygon(h)
            if not hp.is_valid:
                hp = hp.buffer(0)
            hole_polys.append(hp)

        # 构建多边形: 孔安全距离
        # 正常路径(outer_margin==wall_margin): raw holes, buffer 自动处理缩放
        # 子块路径(outer_margin==0): holes 先行扩张 wall_margin
        if outer_margin != self.wall_margin and hole_polys:
            safe_holes = [h.buffer(self.wall_margin) for h in hole_polys]
            combined = Polygon(outer.exterior,
                               [h.exterior for h in safe_holes])
        elif hole_polys:
            combined = Polygon(outer.exterior,
                               [h.exterior for h in hole_polys])
        else:
            combined = outer

        if not combined.is_valid:
            combined = combined.buffer(0)

        working_area = combined.buffer(-outer_margin)

        hole_polygons = []
        if working_area.geom_type == 'Polygon' and working_area.interiors:
            for interior in working_area.interiors:
                hole_polygons.append(Polygon(interior))
        elif working_area.geom_type == 'MultiPolygon':
            for sub in working_area.geoms:
                if sub.interiors:
                    for interior in sub.interiors:
                        hole_polygons.append(Polygon(interior))

        return working_area, hole_polygons

    # ==================== 第2步: 扫描方向 ====================

    def _find_optimal_angle(self, polygon: Polygon) -> float:
        """尝试多个角度，选择最优扫描方向。

        综合评分(越小越优):
          1. 线数少 → 转弯少、覆盖效率高
          2. 短线少 → 避免出现"短线段"导致的生硬连接和低扫效
          3. 线长度均匀 → 避免某些方向上"线长度差异巨大"(长线+短线)
          4. 最小线长度大 → 整体线长越大越好(扫描效率)

        对标准矩形, 选"平行长边"时:
          - 所有线长度 == 长边长度(一致)
          - 最小线长度 = 平均线长度 = 长边长度
          - 评分最低
        斜着画时:
          - 扫描线被"裁短"成 cos(α)*长 + sin(α)*宽
          - 最小线长度 = 这个值(所有线等长但短)
          - 评分应该比"平行长边"高
        """
        # 短线阈值(相对 sweep_width)
        short_ratio = 2.0
        # 短线惩罚权重
        short_penalty = 0.6
        # 线长度方差惩罚: 越大越差(线长度差异越大)
        variance_penalty = 3.0
        # 最小线长度惩罚: 越小越差(整体线太短效率低)
        min_len_penalty = 0.2

        best_angle = 0.0
        best_score = float('inf')
        best_details = ""

        for deg in range(0, 360, 1):
            angle = math.radians(deg / 2.0)
            rows = self._generate_all_segments(polygon, angle)
            count = len(rows)
            if count == 0:
                continue

            # 收集所有线段长度
            seg_lens: List[float] = []
            short_seg = 0
            short_len_th = self.sweep_width * short_ratio
            for row in rows:
                for seg in row:
                    seg_lens.append(seg.length)
                    if seg.length < short_len_th:
                        short_seg += 1

            if not seg_lens:
                continue

            # 线长度统计
            mean_len = sum(seg_lens) / len(seg_lens)
            min_len = min(seg_lens)
            # 方差系数(cv): 标准差/平均值, 衡量线长度一致性的关键指标
            if mean_len > 1e-6:
                variance = sum((x - mean_len) ** 2 for x in seg_lens) / len(seg_lens)
                std_len = math.sqrt(variance)
                cv = std_len / mean_len
            else:
                cv = 0.0

            score = (count
                     + short_penalty * short_seg
                     + variance_penalty * cv
                     + min_len_penalty * (1.0 - min(min_len / mean_len, 1.0)))

            # 调试: 收集几个特征方向的信息
            if deg in (0, 30, 45, 60, 90, 120, 135, 150, 180):
                print(f"  [deg={deg}] count={count} short={short_seg} "
                      f"min_len={min_len:.2f} mean_len={mean_len:.2f} "
                      f"cv={cv:.3f} score={score:.2f}")

            if score < best_score:
                best_score = score
                best_angle = angle
                best_details = (f"count={count} short={short_seg} "
                                f"min={min_len:.2f} mean={mean_len:.2f} "
                                f"cv={cv:.3f}")

        print(f"[cover_path] 最优扫描角={math.degrees(best_angle):.1f}deg, "
              f"{best_details}, score={best_score:.2f}")
        return best_angle

    # ==================== 第3步: 生成所有扫描线段 ====================

    def _generate_all_segments(
        self,
        polygon: Polygon,
        angle: float,
    ) -> List[List[LineString]]:
        """生成并行扫描线，裁剪后保留所有段。

        对每一行旋转后的水平扫描线，与多边形求交集。
        如果有孔，一行可能产生多个 LineString 段，全部保留。

        Args:
            polygon: shapely Polygon(可能带孔)
            angle: 扫描方向(弧度)

        Returns:
            rows[idx] = [LineString_seg1, LineString_seg2, ...]
            段按 x 升序排列(在旋转坐标系中从左到右)
        """
        # 旋转多边形使扫描方向水平
        rotated = shapely_rotate(
            polygon, -math.degrees(angle), origin=(0, 0)
        )
        min_x, min_y, max_x, max_y = rotated.bounds

        rows: List[List[LineString]] = []
        y = min_y + self.sweep_width / 2.0

        while y <= max_y:
            # 生成略长于多边形的水平线
            line = LineString([(min_x - 10, y), (max_x + 10, y)])
            clipped = rotated.intersection(line)

            if not clipped.is_empty:
                segments = self._extract_segments(clipped)
                if segments:
                    # 扫描线两端额外收缩 (U形回转+前置设备)
                    if self.scan_end_margin > 0:
                        segments = self._clip_segment_ends(
                            segments, self.scan_end_margin)
                    if segments:
                        rows.append(segments)
            y += self.sweep_width

        # 旋转回原始坐标系
        result = []
        for row in rows:
            rotated_row = [
                shapely_rotate(l, math.degrees(angle), origin=(0, 0))
                for l in row
            ]
            result.append(rotated_row)

        return result

    @staticmethod
    def _clip_segment_ends(
        segments: List[LineString], margin: float
    ) -> List[LineString]:
        """每个扫描线段两端各收缩 margin 米。"""
        clipped: List[LineString] = []
        for seg in segments:
            coords = list(seg.coords)
            if len(coords) < 2 or seg.length < margin * 2:
                continue  # 太短, 整段去掉
            # 沿方向裁剪起点
            total_len = seg.length
            start_dist = margin
            end_dist = total_len - margin
            # 用 interpolate 裁剪
            new_start = seg.interpolate(start_dist)
            new_end = seg.interpolate(end_dist)
            clipped.append(LineString([(new_start.x, new_start.y),
                                       (new_end.x, new_end.y)]))
        return clipped

    @staticmethod
    def _extract_segments(geom) -> List[LineString]:
        """从裁剪结果中提取所有 LineString 段，按 x 升序排列。"""
        if geom.geom_type == 'LineString':
            return [geom]
        elif geom.geom_type in ('MultiLineString', 'GeometryCollection'):
            segs = [g for g in geom.geoms if g.geom_type == 'LineString']
            # 按 x 排序(在旋转后的水平坐标系中)
            segs.sort(key=lambda s: s.centroid.x)
            return segs
        elif geom.geom_type == 'Point':
            return []
        return []

    # ==================== 第4步: 分类孔 ====================

    def _classify_holes(
        self,
        hole_polygons: List[Polygon],
        angle: float,
    ) -> set:
        """按孔在旋转坐标系中的最大跨度分类。

        旋转后扫描线水平，取 max(x宽度, y宽度) 为有效尺寸。
        只考虑单方向会漏判：细长孔顺着扫描线方向虽然 x 窄，
        但 y 很长，绕行同样很远。

        Returns:
            大孔的索引集合
        """
        big_ids = set()
        for i, hole in enumerate(hole_polygons):
            rotated = shapely_rotate(
                hole, -math.degrees(angle), origin=(0, 0)
            )
            min_x, min_y, max_x, max_y = rotated.bounds
            x_gap = max_x - min_x  # 扫描方向跨度
            y_gap = max_y - min_y  # 沿扫描线方向跨度
            hole_size = max(x_gap, y_gap)
            if hole_size > self.big_hole_threshold:
                big_ids.add(i)
        return big_ids

    # ==================== 第5步: 小孔合并（绕孔连接） ====================

    def _merge_small_hole_gaps(
        self,
        rows: List[List[LineString]],
        hole_polygons: List[Polygon],
        big_hole_ids: set,
        working_area: Polygon = None,
    ) -> List[List[LineString]]:
        """同一行中，由小孔造成的段间隔 → 合并为一段并绕孔连接。

        逻辑: 遍历每行相邻段之间的间隙。
        - 间隙中点落在小孔内 → 两段沿孔边界绕过去再合并
        - 间隙中点落在大孔内 → 保持分开（后续会分块）

        Returns:
            合并后的行列表，小孔打断的行会变为 1 个段
        """
        merged_rows: List[List[LineString]] = []

        for row in rows:
            if len(row) <= 1:
                merged_rows.append(row)
                continue

            new_segments: List[LineString] = []
            current = row[0]

            for i in range(len(row) - 1):
                seg_a = current
                seg_b = row[i + 1]

                end_pt = Point(seg_a.coords[-1])
                start_pt = Point(seg_b.coords[0])
                mid_x = (end_pt.x + start_pt.x) / 2.0
                mid_y = (end_pt.y + start_pt.y) / 2.0
                midpoint = Point(mid_x, mid_y)

                small_hole_idx = -1
                for j, hole in enumerate(hole_polygons):
                    if j in big_hole_ids:
                        continue  # 大孔不管
                    if hole.contains(midpoint) or hole.distance(midpoint) < 0.01:
                        small_hole_idx = j
                        break

                if small_hole_idx >= 0:
                    hole = hole_polygons[small_hole_idx]
                    # 安全: 孔离 polygon 边界太近(< 0.1m)时, 绕行路径会贴外形
                    if working_area is not None and working_area.exterior.distance(hole) < 0.1:
                        new_segments.append(current)
                        current = seg_b
                        continue
                    # 小孔: 沿孔边界取较短弧绕过去
                    detour = self._compute_hole_detour(end_pt, start_pt, hole)
                    coords = list(seg_a.coords) + detour + list(seg_b.coords)
                    new_line = LineString(coords)
                    # 二次检查: 绕行结果如果跑出 polygon, 就放弃绕行
                    if working_area is not None and not new_line.within(working_area.buffer(1e-3)):
                        new_segments.append(current)
                        current = seg_b
                        continue
                    current = new_line
                else:
                    # 大孔(或无孔匹配): 保持分段
                    new_segments.append(current)
                    current = seg_b

            new_segments.append(current)
            merged_rows.append(new_segments)

        return merged_rows

    def _compute_hole_detour(
        self,
        A: Point,
        B: Point,
        hole: Polygon,
    ) -> List[Point2D]:
        """计算从 A 到 B 绕过小孔的中间路径点（不含 A、B）。

        在孔边界上找到离 A、B 最近的点 PA、PB，然后沿边界走较短弧。
        """
        boundary = LineString(hole.exterior)

        # 在孔边界上找离 A、B 最近的点
        PA = boundary.interpolate(boundary.project(A))
        PB = boundary.interpolate(boundary.project(B))

        # 把 PA、PB 插入到边界坐标序列中
        coords = list(hole.exterior.coords)[:-1]
        coords, idx_a = self._insert_point_on_ring(PA, coords)
        coords, idx_b = self._insert_point_on_ring(PB, coords)
        # PB 插入位置在 PA 之前时，PA 的索引会向后移 1
        if idx_b >= 0 and idx_b <= idx_a:
            idx_a += 1

        if idx_a < 0 or idx_b < 0 or idx_a == idx_b:
            # 退化/异常：直接连 PA-PB
            return [(PA.x, PA.y), (PB.x, PB.y)]

        n = len(coords)

        # 正向弧
        arc1: List[Point2D] = []
        i = idx_a
        while i != idx_b:
            arc1.append(coords[i])
            i = (i + 1) % n
        arc1.append(coords[idx_b])

        # 反向弧
        arc2: List[Point2D] = []
        i = idx_a
        while i != idx_b:
            arc2.append(coords[i])
            i = (i - 1 + n) % n
        arc2.append(coords[idx_b])

        # 选择 A -> 弧 -> B 总长度更短的
        def arc_total_length(arc_pts: List[Point2D]) -> float:
            total = 0.0
            prev = (A.x, A.y)
            for p in arc_pts:
                total += math.hypot(p[0] - prev[0], p[1] - prev[1])
                prev = p
            total += math.hypot(B.x - prev[0], B.y - prev[1])
            return total

        return arc1 if arc_total_length(arc1) <= arc_total_length(arc2) else arc2

    def _insert_point_on_ring(
        self,
        point: Point,
        coords: List[Point2D],
    ) -> Tuple[List[Point2D], int]:
        """将 point 插入到环 coords 中它所在的那条边上，返回 (新坐标, 插入索引)。"""
        for i in range(len(coords)):
            p1 = coords[i]
            p2 = coords[(i + 1) % len(coords)]
            line = LineString([p1, p2])
            if line.distance(point) < 1e-9:
                new_coords = coords[:i + 1] + [(point.x, point.y)] + coords[i + 1:]
                return new_coords, i + 1
        return coords, -1

    # ==================== 第5.5步: 大孔几何切分多边形 ====================

    def _split_polygon_at_holes(
        self,
        polygon: Polygon,
        hole_polygons: List[Polygon],
        big_hole_ids: set,
        angle: float,
    ) -> List[Polygon]:
        """f2c 梯形分解: 沿大孔左右极值画垂直扫描方向的切割线切多边形。

        在旋转坐标系中，切割线是水平方向 → 垂直于扫描方向。
        对每个大孔，取其 x 范围的 min 和 max 画两条竖直线切割。
        最终用 shapely 的 union + unary_union 拆分为独立子多边形。
        """
        # 旋转角: 使扫描线水平，切割线竖直(即平行于旋转后的 x 轴)
        cos_a = math.cos(-angle)
        sin_a = math.sin(-angle)

        sub_polys = [polygon]

        for hole_id in big_hole_ids:
            hole = hole_polygons[hole_id]
            # 孔在旋转坐标系中的 x 范围
            rot_xs = [c[0] * cos_a - c[1] * sin_a
                      for c in hole.exterior.coords]
            x_left = min(rot_xs)
            x_right = max(rot_xs)

            # 在旋转坐标系中画两条无限长竖直线，再旋转回原始坐标系
            new_subs = []
            for sub in sub_polys:
                pieces = [sub]
                for cut_x in (x_left, x_right):
                    # 切割线: 在旋转坐标系中 x=cut_x 的竖直线
                    # 转回原始坐标系: 两点连线
                    cos_inv = math.cos(angle)
                    sin_inv = math.sin(angle)
                    # 取两个很远的 y 值
                    y1 = -1000.0
                    y2 = 1000.0
                    p1 = (cut_x * cos_inv - y1 * sin_inv,
                          cut_x * sin_inv + y1 * cos_inv)
                    p2 = (cut_x * cos_inv - y2 * sin_inv,
                          cut_x * sin_inv + y2 * cos_inv)
                    cut_line = LineString([p1, p2])

                    next_pieces = []
                    for piece in pieces:
                        if cut_line.intersects(piece):
                            result = piece.difference(cut_line.buffer(1e-6))
                            if result.geom_type == 'Polygon':
                                next_pieces.append(result)
                            elif result.geom_type == 'MultiPolygon':
                                next_pieces.extend(list(result.geoms))
                            elif result.geom_type == 'GeometryCollection':
                                for g in result.geoms:
                                    if g.geom_type == 'Polygon':
                                        next_pieces.append(g)
                            else:
                                next_pieces.append(piece)
                        else:
                            next_pieces.append(piece)
                    pieces = next_pieces
                new_subs.extend(pieces)
            sub_polys = new_subs

        return [p for p in sub_polys if not p.is_empty and p.area > 1e-6]

    # ==================== 第6步: 连通分量分块 ====================

    def _decompose_blocks(
        self,
        rows: List[List[LineString]],
        hole_polygons: List[Polygon],
        big_hole_ids: set,
        angle: float = 0.0,
    ) -> List[List[List[LineString]]]:
        """基于连通分量将线段自然分块。

        在旋转坐标系(扫描线水平)中判断相邻行 x 区间重叠，
        避免扫描方向非水平时原始坐标误判。

        Returns:
            blocks[block_id][row_in_block] = [seg1, seg2, ...]
            每个块内的行按 y 坐标升序排列
        """
        n_rows = len(rows)
        if n_rows == 0:
            return []

        cos_a = math.cos(-angle)
        sin_a = math.sin(-angle)

        # --- 给每个段分配 ID ---
        id_counter = 0
        seg_info: dict = {}  # seg_id -> (row_idx, col_idx, seg_xmin, seg_xmax)

        for row_idx, row in enumerate(rows):
            for col_idx, seg in enumerate(row):
                coords = list(seg.coords)
                # 旋转到扫描方向水平，取 x 区间(扫描线方向)
                rot_x = [c[0] * cos_a - c[1] * sin_a for c in coords]
                xmin = min(rot_x)
                xmax = max(rot_x)
                id_counter += 1
                seg_info[id_counter] = (row_idx, col_idx, xmin, xmax)

        # --- 并查集 ---
        parent = {sid: sid for sid in seg_info}

        def find(x):
            while parent[x] != x:
                parent[x] = parent[parent[x]]
                x = parent[x]
            return x

        def union(a, b):
            ra, rb = find(a), find(b)
            if ra != rb:
                parent[ra] = rb

        # 预计算每个孔在旋转坐标系中的 x 区间
        hole_x_ranges = []
        for hole in hole_polygons:
            rot_xs = [c[0] * cos_a - c[1] * sin_a for c in hole.exterior.coords]
            hx_min = min(rot_xs)
            hx_max = max(rot_xs)
            hole_x_ranges.append((hx_min, hx_max))

        def on_opposite_sides_of_hole(sid_a, sid_b) -> bool:
            """A 和 B 是否在某个孔的两侧（避免跨孔连接）"""
            _, _, xmin_a, xmax_a = seg_info[sid_a]
            _, _, xmin_b, xmax_b = seg_info[sid_b]
            for hx_min, hx_max in hole_x_ranges:
                a_left = xmax_a < hx_min + 0.01   # A 在孔左边
                a_right = xmin_a > hx_max - 0.01  # A 在孔右边
                b_left = xmax_b < hx_min + 0.01
                b_right = xmin_b > hx_max - 0.01
                if (a_left and b_right) or (a_right and b_left):
                    return True
            return False

        # --- 连接相邻行间 x 区间有重叠的段 ---
        overlap_threshold = self.sweep_width * 0.5

        for row_idx in range(n_rows - 1):
            curr_segs = [
                sid for sid, (r, c, xmn, xmx) in seg_info.items()
                if r == row_idx
            ]
            next_segs = [
                sid for sid, (r, c, xmn, xmx) in seg_info.items()
                if r == row_idx + 1
            ]

            for sid_a in curr_segs:
                _, _, xmin_a, xmax_a = seg_info[sid_a]
                for sid_b in next_segs:
                    _, _, xmin_b, xmax_b = seg_info[sid_b]
                    overlap = min(xmax_a, xmax_b) - max(xmin_a, xmin_b)
                    if overlap > overlap_threshold:
                        # 孔两侧的段不能连
                        if not on_opposite_sides_of_hole(sid_a, sid_b):
                            union(sid_a, sid_b)

        # --- 按根分组 ---
        root_to_segs: dict = {}
        for sid in seg_info:
            root = find(sid)
            if root not in root_to_segs:
                root_to_segs[root] = []
            root_to_segs[root].append(sid)

        # --- 每个块重建行结构 ---
        blocks: List[List[List[LineString]]] = []

        for seg_ids in root_to_segs.values():
            # 收集该块覆盖的行
            block_rows: dict = {}
            for sid in seg_ids:
                row_idx, col_idx, _, _ = seg_info[sid]
                if row_idx not in block_rows:
                    block_rows[row_idx] = []
                block_rows[row_idx].append((col_idx, rows[row_idx][col_idx]))

            # 按行号排序，每行内按列号排序
            sorted_row_indices = sorted(block_rows.keys())
            block = []
            for ri in sorted_row_indices:
                row_segs = [
                    seg for _, seg in sorted(block_rows[ri], key=lambda x: x[0])
                ]
                block.append(row_segs)

            blocks.append(block)

        # 按块的起始行排序(从上到下)
        blocks.sort(key=lambda b: b[0][0].coords[0][1] if b and b[0] else 0)

        return blocks

    # ==================== 延边路径 ====================

    def _generate_boundary_path(
        self,
        polygon_points: List[Point2D],
        holes: List[Hole],
        offset: float,
    ) -> List[Waypoint]:
        """延边路径: 沿多边形内缩 offset 米的外边界走一圈。

        注意: 延边【只沿外边界】走, 不绕内孔。内孔的贴边清扫由内部弓形
        (_merge_small_hole_gaps / 分块)负责, 延边不参与。

        Args:
            polygon_points: 外多边形顶点
            holes: 内孔列表(不再使用, 延边只走外边界)
            offset: 离墙距离(米), 即内缩量

        Returns:
            闭合延边轨迹 [(x, y, yaw), ...]
        """
        outer = Polygon(polygon_points)
        if not outer.is_valid:
            outer = outer.buffer(0)
        # 之前把 holes 塞进 nav 会导致: 当孔靠边(< offset)时, 内缩后的外边界
        # 被孔"挤"成绕孔形状, 延边轨迹错误地绕内孔一圈。延边应只贴外墙走。
        nav = outer

        # 内缩 offset 米, 得到贴着墙的延边多边形
        inner = nav.buffer(-offset)
        if inner.is_empty or inner.area < 1e-6:
            # 地块太窄内缩后为空, 退化为沿原始边界
            inner = nav.buffer(-max(0.05, offset * 0.3))
        if inner.is_empty:
            return []

        # 取外边界点列(闭合, 首尾同点)
        coords = list(inner.exterior.coords)[:-1]
        n = len(coords)
        if n < 3:
            return []

        # ---- 拐角圆角化: 先用原始角点做贝塞尔, 再密度化 ----
        # 重要: 必须在密度化之前! 密度化后邻点距离变短, 圆角半径被错算
        if self.edge_corner_radius > 0:
            coords = self._round_corners(coords, self.edge_corner_radius)
            if len(coords) < 3:
                return []
            n = len(coords)

        # 按固定间距(~0.1m)插值, 避免长边中间没点导致 RViz 看着像缺边,
        # 同时让 path_tracker 的前视跟踪更稳
        step = 0.1
        ring: List[Point2D] = []
        for i in range(n):
            a = coords[i]
            b = coords[(i + 1) % n]
            seg_len = math.hypot(b[0] - a[0], b[1] - a[1])
            if seg_len < 1e-9:
                ring.append(a)
                continue
            num = max(2, int(math.ceil(seg_len / step)) + 1)
            for k in range(num):
                t = k / (num - 1)
                ring.append((a[0] + t * (b[0] - a[0]),
                             a[1] + t * (b[1] - a[1])))
            # 移除重复的角点(下一段起点会重复加入)
        # 去重连续相同点
        deduped: List[Point2D] = []
        for p in ring:
            if not deduped or math.hypot(p[0] - deduped[-1][0],
                                          p[1] - deduped[-1][1]) > 1e-6:
                deduped.append(p)
        # 闭合: 最后一个点应等于第一个
        if len(deduped) > 1 and math.hypot(
                deduped[-1][0] - deduped[0][0],
                deduped[-1][1] - deduped[0][1]) < 1e-6:
            deduped.pop()

        m = len(deduped)
        if m < 3:
            return []

        # 计算每个点的切线 yaw (沿边界行进方向, 用前后点平均)
        result: List[Waypoint] = []
        for i in range(m):
            prev = deduped[i - 1]
            cur = deduped[i]
            nxt = deduped[(i + 1) % m]
            dx = (nxt[0] - prev[0])
            dy = (nxt[1] - prev[1])
            yaw = math.atan2(dy, dx)
            result.append((cur[0], cur[1], yaw))
        print(f"[edge_debug] 延边路径点数={m}, "
              f"首点=({result[0][0]:.2f},{result[0][1]:.2f}), "
              f"末点=({result[-1][0]:.2f},{result[-1][1]:.2f}), "
              f"首末距离={math.hypot(result[-1][0]-result[0][0], result[-1][1]-result[0][1]):.3f}m")
        return result

    @staticmethod
    def _round_corners(
        ring: List[Point2D], radius: float
    ) -> List[Point2D]:
        """把闭合多边形每个角点替换为固定半径圆弧(拐角圆角化/fillet)。

        自适应半径: R = min(radius, len1/2, len2/2), 圆弧不会越出两条边.
        圆心方向: 凸角圆心在多边形内部 (corner + d*bis_u), bis_u = (-u1+u2)/|...|
        """
        n = len(ring)
        if n < 3 or radius <= 0:
            return ring

        arc_res = 0.05   # 圆弧采样间距(m)
        out: List[Point2D] = []

        for i in range(n):
            p_prev = ring[(i - 1) % n]
            corner = ring[i]
            p_next = ring[(i + 1) % n]

            v1 = (corner[0] - p_prev[0], corner[1] - p_prev[1])
            v2 = (p_next[0] - corner[0], p_next[1] - corner[1])
            len1 = math.hypot(*v1)
            len2 = math.hypot(*v2)
            if len1 < 1e-9 or len2 < 1e-9:
                out.append(corner)
                continue

            u1 = (v1[0] / len1, v1[1] / len1)
            u2 = (v2[0] / len2, v2[1] / len2)

            # 转角 θ (0..π): θ=π 直线, θ=0 反向, θ=π/2 90°转弯
            cos_theta = max(-1.0, min(1.0,
                             u1[0] * (-u2[0]) + u1[1] * (-u2[1])))
            theta = math.acos(cos_theta)
            if theta < 0.20:
                out.append(corner)
                continue

            # 自适应半径: 不超过两条边可用长度的一半
            R = min(radius, len1 * 0.5, len2 * 0.5)
            if R < 0.02:
                out.append(corner)
                continue

            L = R / math.tan(theta / 2.0)
            L = max(0.0, min(L, len1 * 0.5, len2 * 0.5))
            if L < 0.01:
                out.append(corner)
                continue

            t1 = (corner[0] - L * u1[0], corner[1] - L * u1[1])
            t2 = (corner[0] + L * u2[0], corner[1] + L * u2[1])

            # ---- 三次贝塞尔圆角: 从 t1 平滑过渡到 t2 ----
            # 控制点: P1/P2 都在角点 corner, 曲线在 corner 处最"圆"
            # P0=t1, P1=corner, P2=corner, P3=t2
            # 这样两端与直线段切线连续, 无需算圆心/半径方向, 不会鼓包
            bezier_pts: List[Point2D] = []
            segs = max(8, int(L / arc_res) + 1)
            for k in range(segs + 1):
                s = k / segs
                u1m = 1.0 - s
                x = (u1m ** 3) * t1[0] \
                    + 3 * (u1m ** 2) * s * corner[0] \
                    + 3 * u1m * (s ** 2) * corner[0] \
                    + (s ** 3) * t2[0]
                y = (u1m ** 3) * t1[1] \
                    + 3 * (u1m ** 2) * s * corner[1] \
                    + 3 * u1m * (s ** 2) * corner[1] \
                    + (s ** 3) * t2[1]
                bezier_pts.append((x, y))
            out.extend(bezier_pts)

        result = list(out)
        if len(result) > 1 and math.hypot(
                result[-1][0] - result[0][0],
                result[-1][1] - result[0][1]) < 1e-6:
            result.pop()
        return result

    @staticmethod
    def _build_nav_polygon(
        polygon_points: List[Point2D],
        holes: List[Hole],
    ) -> Polygon:
        """构建 A* 导航约束多边形(原始地块含孔, 不收缩)。"""
        outer = Polygon(polygon_points)
        if not outer.is_valid:
            outer = outer.buffer(0)
        if holes:
            hole_ext = [Polygon(h).exterior for h in holes]
            nav = Polygon(outer.exterior, hole_ext)
        else:
            nav = outer
        if not nav.is_valid:
            nav = nav.buffer(0)
        return nav

    def _connect_trajectories(
        self,
        trajectories: List[List[Waypoint]],
        nav_polygon: Polygon,
    ) -> List[Waypoint]:
        """贪心最近邻排序 + A* 连接各块轨迹。

        - 排序: 从第一个块终点出发，每次选最近的未访问块起点
        - 连接: A* 在 nav_polygon 内寻最短无碰路径
        """
        if not trajectories:
            return []
        if len(trajectories) == 1:
            return list(trajectories[0])

        n = len(trajectories)
        visited = [False] * n
        order = [0]
        visited[0] = True

        # 贪心最近邻
        for _ in range(n - 1):
            last_end = trajectories[order[-1]][-1][:2]
            best_idx = -1
            best_dist = float('inf')
            for i in range(n):
                if visited[i]:
                    continue
                d = math.hypot(
                    trajectories[i][0][0] - last_end[0],
                    trajectories[i][0][1] - last_end[1],
                )
                if d < best_dist:
                    best_dist = d
                    best_idx = i
            visited[best_idx] = True
            order.append(best_idx)

        print(f"[cover_path] greedy order: {order}")

        # A* 连接
        full: List[Waypoint] = list(trajectories[order[0]])
        for i in range(1, len(order)):
            prev_traj = trajectories[order[i - 1]]
            curr_traj = trajectories[order[i]]
            p_start = prev_traj[-1][:2]
            p_end = curr_traj[0][:2]

            link = self._a_star_in_polygon(p_start, p_end, nav_polygon)
            if link:
                full.extend(link)
            else:
                # A* 失败, 兜底直线
                dy, dx = p_end[1] - p_start[1], p_end[0] - p_start[0]
                yaw = math.atan2(dy, dx)
                full.append((p_start[0], p_start[1], yaw))
                full.append((p_end[0], p_end[1], yaw))

            full.extend(curr_traj)

        return full

    def _a_star_in_polygon(
        self,
        p_start: Point2D,
        p_end: Point2D,
        polygon: Polygon,
    ) -> List[Waypoint]:
        """在 polygon 内做网格 A* 寻路(避开孔)。"""
        d = math.hypot(p_end[0] - p_start[0], p_end[1] - p_start[1])
        if d < self.sweep_width * 0.5:
            # 很近, 直线够了
            yaw = math.atan2(p_end[1] - p_start[1], p_end[0] - p_start[0])
            return [(p_end[0], p_end[1], yaw)]

        cell = self.sweep_width * 0.5
        bounds = polygon.bounds
        gx0, gy0 = bounds[0], bounds[1]
        gx1, gy1 = bounds[2], bounds[3]

        cols = max(int((gx1 - gx0) / cell) + 1, 2)
        rows = max(int((gy1 - gy0) / cell) + 1, 2)

        def xy_to_rc(x, y):
            return (
                max(0, min(rows - 1, int((y - gy0) / cell))),
                max(0, min(cols - 1, int((x - gx0) / cell))),
            )

        def rc_to_xy(r, c):
            return (gx0 + (c + 0.5) * cell, gy0 + (r + 0.5) * cell)

        # 预计算可通行网格 (在 polygon 内且不在孔内)
        # 用 buffer(0) 修一下边界, polygon.contains 在边界返回 False
        poly_check = polygon.buffer(0)
        walkable = [[False] * cols for _ in range(rows)]
        for r in range(rows):
            for c in range(cols):
                x, y = rc_to_xy(r, c)
                # contains + 中心点在多边形外但邻接多边形也算可通行
                pt = Point(x, y)
                walkable[r][c] = poly_check.contains(pt) or poly_check.touches(pt)

        sr, sc = xy_to_rc(*p_start)
        er, ec = xy_to_rc(*p_end)
        # 起点/终点如果在边界外或孔内, 挪到最近的可通行格子
        if not walkable[sr][sc]:
            sr, sc = self._nearest_walkable(sr, sc, walkable, rows, cols)
        if not walkable[er][ec]:
            er, ec = self._nearest_walkable(er, ec, walkable, rows, cols)
        if sr is None or er is None:
            return None

        # A*
        open_set = [(0, 0, sr, sc)]
        came_from = {}
        g_score = {(sr, sc): 0.0}
        dirs = [(-1, 0), (1, 0), (0, -1), (0, 1),
                (-1, -1), (-1, 1), (1, -1), (1, 1)]

        found = False
        while open_set:
            _, g, r, c = heapq.heappop(open_set)
            if (r, c) == (er, ec):
                found = True
                break
            if g > g_score.get((r, c), float('inf')):
                continue
            for dr, dc in dirs:
                nr, nc = r + dr, c + dc
                if not (0 <= nr < rows and 0 <= nc < cols):
                    continue
                if not walkable[nr][nc]:
                    continue
                move_cost = cell * math.hypot(dr, dc)
                ng = g + move_cost
                if ng < g_score.get((nr, nc), float('inf')):
                    g_score[(nr, nc)] = ng
                    ex, ey = rc_to_xy(er, ec)
                    nx, ny = rc_to_xy(nr, nc)
                    h = math.hypot(ex - nx, ey - ny)
                    heapq.heappush(open_set, (ng + h, ng, nr, nc))
                    came_from[(nr, nc)] = (r, c)

        if not found:
            return None

        # 重建路径
        path_cells = [(er, ec)]
        while path_cells[-1] != (sr, sc):
            path_cells.append(came_from[path_cells[-1]])
        path_cells.reverse()

        # 转 Waypoint
        result: List[Waypoint] = []
        for i, (r, c) in enumerate(path_cells):
            x, y = rc_to_xy(r, c)
            if i < len(path_cells) - 1:
                nr, nc = path_cells[i + 1]
                nx, ny = rc_to_xy(nr, nc)
                yaw = math.atan2(ny - y, nx - x)
            else:
                yaw = math.atan2(p_end[1] - y, p_end[0] - x)
            result.append((x, y, yaw))

        return result

    @staticmethod
    def _nearest_walkable(r: int, c: int, walkable, rows: int, cols: int):
        """BFS 找最近的可通行格子 (8 邻域)"""
        from collections import deque
        if walkable[r][c]:
            return r, c
        visited = {(r, c)}
        q = deque([(r, c, 0)])
        while q:
            cr, cc, d = q.popleft()
            if d > 20:
                return None
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    if dr == 0 and dc == 0:
                        continue
                    nr, nc = cr + dr, cc + dc
                    if not (0 <= nr < rows and 0 <= nc < cols):
                        continue
                    if (nr, nc) in visited:
                        continue
                    visited.add((nr, nc))
                    if walkable[nr][nc]:
                        return nr, nc
                    q.append((nr, nc, d + 1))
        return None

    # --- 保留旧方法(内部 fallback, 已废弃) ---

    def _connect_blocks(
        self,
        blocks: List[List[List[LineString]]],
    ) -> List[Waypoint]:
        """仅作为兜底保留, 不直接调用。"""
        full_trajectory: List[Waypoint] = []
        for bi, block in enumerate(blocks):
            traj = self._plan_single_block(block)
            if bi > 0 and full_trajectory and traj:
                prev_end = full_trajectory[-1]
                curr_start = traj[0]
                dx, dy = curr_start[0] - prev_end[0], curr_start[1] - prev_end[1]
                d = math.hypot(dx, dy)
                if d > 0.01:
                    yaw = math.atan2(dy, dx)
                    full_trajectory.append((prev_end[0], prev_end[1], yaw))
                    full_trajectory.append((curr_start[0], curr_start[1], yaw))
            full_trajectory.extend(traj)
        return full_trajectory

    # ==================== 单块覆盖规划 ====================

    def _plan_single_block(
        self,
        rows: List[List[LineString]],
        start_xy: Optional[Point2D] = None,
    ) -> List[Waypoint]:
        """对单一连通块规划 boustrophedon 覆盖路径。

        - 每行先确定方向(偶数正向 L→R, 奇数反向 R→L)
        - 同一行的多段按顺序串成一条 swath (段间直线连接穿越孔间隙)
        - 行间用弧线连接 (和无缝场景一样)

        Args:
            start_xy: 弓形起点目标位置(通常是延边出口点)。
                      非 None 时:
                        1) 选最接近 start_xy 的行作为起点行
                        2) 让起点行方向(start_forward)指向靠近 start_xy 的端点
                      目的: 让延边→弓形衔接处的切线差最小, 消除生硬甩尾。
                      None 时, 按默认从最上面一行正向开始。
        """
        # 计算起点行 + 起点方向
        start_row_idx = 0
        start_forward = True
        if start_xy is not None and rows:
            best_row = 0
            best_end = 0        # 0=左端(forward), 1=右端(backward)
            best_cost = float('inf')
            for ri, row in enumerate(rows):
                if not row or len(row[0].coords) < 2:
                    continue
                left_pt = row[0].coords[0]
                right_pt = row[-1].coords[-1]
                # 行总长度: 累加所有段(小孔可能造成多段)
                row_len = 0.0
                for seg in row:
                    row_len += seg.length
                # 代价: 距离 / 行长度
                #   行越长代价越低, 天然避开"被 scan_end_margin 砍光"的短行
                #   例: 行长 5m, 距离 1m → cost = 0.20 (优选)
                #   例: 行长 0.8m, 距离 0.5m → cost = 0.625 (远离)
                for end_idx, pt in enumerate([left_pt, right_pt]):
                    d = math.hypot(pt[0] - start_xy[0], pt[1] - start_xy[1])
                    cost = d / max(row_len, 0.5)
                    if cost < best_cost:
                        best_cost = cost
                        best_row = ri
                        best_end = end_idx
            start_row_idx = best_row
            start_forward = (best_end == 0)
            print(f"[cover_path] 弓形起点: 行={start_row_idx}, 方向="
                  f"{'forward' if start_forward else 'backward'}, "
                  f"距离延边出口={best_cost:.2f}m")

        # 先把每行拍平成一条 swath: [(x,y), ...]
        swaths: List[List[Point2D]] = []
        for row_idx, row in enumerate(rows):
            # 起点行: 用计算出的 start_forward
            # 其它行: 在起点行方向基础上, 奇偶交替反向 (boustrophedon 牛耕式)
            if row_idx == start_row_idx:
                forward = start_forward
            else:
                # 相对 start_row_idx 的奇偶
                forward = ((row_idx - start_row_idx) % 2 == 0) == start_forward
            seg_indices = list(range(len(row)))
            if not forward:
                seg_indices = seg_indices[::-1]

            row_pts: List[Point2D] = []
            for seg_idx in seg_indices:
                seg = row[seg_idx]
                coords = list(seg.coords)
                if not forward:
                    coords = coords[::-1]
                row_pts.extend(coords)

            swaths.append(row_pts)

        # 复用无孔场景的弧线连接逻辑
        return self._connect_with_arcs(swaths)

    # ==================== 弧线连接 ====================

    def _connect_with_arcs(
        self, swaths: List[List[Point2D]]
    ) -> List[Waypoint]:
        """用弧线连接扫描线，输出 (x, y, yaw) 轨迹。

        每条 swath 内部可能有多个点(多段合并的)，按相邻点计算 yaw。
        """
        trajectory: List[Waypoint] = []

        for i, swath in enumerate(swaths):
            if len(swath) < 2:
                continue

            # 整条 swath 的方向(从首到尾)
            start = swath[0]
            end = swath[-1]
            yaw = math.atan2(end[1] - start[1], end[0] - start[0])

            if i == 0:
                trajectory.append((start[0], start[1], yaw))

            # swath 中间点: 每个点用其与前一点的连线方向作为 yaw
            for j in range(1, len(swath)):
                prev = swath[j - 1]
                cur = swath[j]
                seg_yaw = math.atan2(cur[1] - prev[1], cur[0] - prev[0])
                trajectory.append((cur[0], cur[1], seg_yaw))

            # 连接弧线到下一条线
            if i < len(swaths) - 1:
                next_swath = swaths[i + 1]
                next_start = next_swath[0]
                # 用两端点的【真实切线方向】而非 swath 整体方向/反向假设:
                #   - 当前 swath 末端切线: 最后一个点指向它前一点的方向(反向)
                #   - 下条 swath 起点切线: 第一个点指向第二个点的方向
                # 这样短行↔长行在凹角处方向不平行时, 贝塞尔也能贴合真实走向。
                last_dir = 0.0
                if len(swath) >= 2:
                    px, py = swath[-2]
                    ex, ey = end
                    if math.hypot(ex - px, ey - py) > 1e-9:
                        last_dir = math.atan2(ey - py, ex - px)
                first_dir = 0.0
                if len(next_swath) >= 2:
                    sx, sy = next_start
                    nx_, ny_ = next_swath[1]
                    if math.hypot(nx_ - sx, ny_ - sy) > 1e-9:
                        first_dir = math.atan2(ny_ - sy, nx_ - sx)

                arc_points = self._generate_arc(
                    end, next_start, last_dir, first_dir)
                trajectory.extend(arc_points)

        return trajectory

    def _generate_arc(
        self,
        p_start: Point2D,
        p_end: Point2D,
        start_yaw: float,
        end_yaw: Optional[float] = None,
    ) -> List[Waypoint]:
        """连接两条扫描线的端点。

        - 端点间距 <= sweep_width → 半圆弧线
        - 端点间距 > sweep_width → 三次贝塞尔曲线圆滑连接

        Args:
            start_yaw: p_start 处的切线方向(进入方向, 指向 p_end)
            end_yaw: p_end 处的切线方向(离开方向)。None 时默认 = start_yaw+π(标准来回扫)
        """
        dx = p_end[0] - p_start[0]
        dy = p_end[1] - p_start[1]
        d = math.hypot(dx, dy)

        if d < 1e-6:
            return []

        if d <= self.sweep_width * 1.1:
            return self._generate_semicircle(p_start, p_end, start_yaw)
        else:
            return self._generate_bezier_link(
                p_start, p_end, start_yaw, end_yaw)

    def _generate_semicircle(
        self,
        p_start: Point2D,
        p_end: Point2D,
        start_yaw: float,
    ) -> List[Waypoint]:
        """半圆弧线连接（端点垂直对齐情况）。"""
        dx = p_end[0] - p_start[0]
        dy = p_end[1] - p_start[1]
        d = math.hypot(dx, dy)

        radius = d / 2.0
        cx = (p_start[0] + p_end[0]) / 2.0
        cy = (p_start[1] + p_end[1]) / 2.0

        heading_x = math.cos(start_yaw)
        heading_y = math.sin(start_yaw)
        cross = heading_x * dy - heading_y * dx
        direction = 1 if cross > 0 else -1

        a_start = math.atan2(p_start[1] - cy, p_start[0] - cx)
        steps = max(int(math.pi / math.radians(self.arc_resolution_deg)), 2)

        arc_points: List[Waypoint] = []
        for i in range(1, steps + 1):
            t = i / steps
            ang = a_start + direction * math.pi * t
            x = cx + radius * math.cos(ang)
            y = cy + radius * math.sin(ang)
            yaw = ang + direction * math.pi / 2
            arc_points.append((x, y, yaw))

        return arc_points

    def _generate_bezier_link(
        self,
        p_start: Point2D,
        p_end: Point2D,
        start_yaw: float,
        end_yaw: Optional[float] = None,
    ) -> List[Waypoint]:
        """三次贝塞尔曲线连接（端点错位情况）。

        Args:
            start_yaw: p_start 处切线(指向 p_end 的进入方向)
            end_yaw: p_end 处切线(离开方向)。None 时默认 = start_yaw+π
        """
        if end_yaw is None:
            end_yaw = start_yaw + math.pi
        d = math.hypot(p_end[0] - p_start[0], p_end[1] - p_start[1])
        bevel = min(d * 0.3, self.sweep_width * 0.5)

        P0 = p_start
        P1 = (p_start[0] + bevel * math.cos(start_yaw),
              p_start[1] + bevel * math.sin(start_yaw))
        P2 = (p_end[0] + bevel * math.cos(end_yaw),
              p_end[1] + bevel * math.sin(end_yaw))
        P3 = p_end

        steps = max(int(d / 0.05), 10)
        points: List[Waypoint] = []
        for i in range(1, steps + 1):
            t = i / steps
            u = 1 - t
            x = u**3 * P0[0] + 3*u**2*t * P1[0] + 3*u*t**2 * P2[0] + t**3 * P3[0]
            y = u**3 * P0[1] + 3*u**2*t * P1[1] + 3*u*t**2 * P2[1] + t**3 * P3[1]
            dx_dt = 3*u**2*(P1[0]-P0[0]) + 6*u*t*(P2[0]-P1[0]) + 3*t**2*(P3[0]-P2[0])
            dy_dt = 3*u**2*(P1[1]-P0[1]) + 6*u*t*(P2[1]-P1[1]) + 3*t**2*(P3[1]-P2[1])
            yaw = math.atan2(dy_dt, dx_dt)
            points.append((x, y, yaw))

        return points

    # ==================== 路径平滑 ====================

    @staticmethod
    def _catmull_rom_smooth(
        trajectory: List[Waypoint],
        iterations: int = 5,
    ) -> List[Waypoint]:
        """移动平均平滑 — 每个点向两边邻居拉拢，迭代多次把锐角磨圆。"""
        n = len(trajectory)
        if n < 3:
            return trajectory[:]

        pts = [(p[0], p[1]) for p in trajectory]

        for _ in range(iterations):
            new_pts = [pts[0]]
            for i in range(1, n - 1):
                x = (pts[i - 1][0] + pts[i][0] + pts[i + 1][0]) / 3.0
                y = (pts[i - 1][1] + pts[i][1] + pts[i + 1][1]) / 3.0
                new_pts.append((x, y))
            new_pts.append(pts[-1])
            pts = new_pts

        # 从平滑后位置重算 yaw
        result: List[Waypoint] = []
        for i in range(n):
            if i < n - 1:
                dx = pts[i + 1][0] - pts[i][0]
                dy = pts[i + 1][1] - pts[i][1]
                yaw = math.atan2(dy, dx) if abs(dx) > 1e-9 or abs(dy) > 1e-9 else trajectory[i][2]
            else:
                yaw = result[-1][2] if result else trajectory[i][2]
            result.append((pts[i][0], pts[i][1], yaw))
        return result

    @staticmethod
    def _bezier_arc(
        P0: Point2D, P1: Point2D, P2: Point2D, P3: Point2D,
        samples: int = 12,
    ) -> List[Waypoint]:
        """三次贝塞尔采样, 返回 samples 个中间点(不含 P0/P3 端点, 含 yaw)。

        P0→P1 决定起点切线方向, P2→P3 决定终点切线方向。切线连续。
        """
        bezier: List[Waypoint] = []
        prev_x, prev_y = P0
        for i in range(1, samples + 1):
            t = i / (samples + 1)
            u = 1.0 - t
            x = (u ** 3) * P0[0] + 3 * (u ** 2) * t * P1[0] \
                + 3 * u * (t ** 2) * P2[0] + (t ** 3) * P3[0]
            y = (u ** 3) * P0[1] + 3 * (u ** 2) * t * P1[1] \
                + 3 * u * (t ** 2) * P2[1] + (t ** 3) * P3[1]
            yaw = math.atan2(y - prev_y, x - prev_x)
            bezier.append((x, y, yaw))
            prev_x, prev_y = x, y
        return bezier

    @staticmethod
    def _bezier_junction(
        trajectory: List[Waypoint],
        junction_idx: int,
        samples: int = 12,
        head_window: int = 6,
        tail_window: int = 6,
    ) -> List[Waypoint]:
        """在衔接点用三次贝塞尔替换: 延边终点→弓形起点。

        端点切线分别沿"延边末段方向"和"弓形首行方向"(独立), 切线连续。
        移动平均不能把"延边方向 → 弓形方向"的大角度差缩成弧, 贝塞尔可以。
        """
        if junction_idx <= 0 or junction_idx >= len(trajectory):
            return trajectory[:]
        n = len(trajectory)
        # 拟合延边末端切线方向: 用末尾 head_window 点
        head_lo = max(0, junction_idx - head_window)
        head_pts = trajectory[head_lo:junction_idx]
        if len(head_pts) < 2:
            return trajectory[:]
        ax, ay = head_pts[0][0], head_pts[0][1]
        bx, by = head_pts[-1][0], head_pts[-1][1]
        vhx, vhy = bx - ax, by - ay
        if math.hypot(vhx, vhy) < 1e-9:
            return trajectory[:]
        hn = math.hypot(vhx, vhy)
        tan_head = (vhx / hn, vhy / hn)

        # 拟合弓形首段切线方向: 用开头 tail_window 点
        tail_hi = min(n - 1, junction_idx + tail_window)
        tail_pts = trajectory[junction_idx:tail_hi + 1]
        if len(tail_pts) < 2:
            return trajectory[:]
        cx, cy = tail_pts[0][0], tail_pts[0][1]
        dx_, dy_ = tail_pts[-1][0] - cx, tail_pts[-1][1] - cy
        if math.hypot(dx_, dy_) < 1e-9:
            return trajectory[:]
        tn = math.hypot(dx_, dy_)
        tan_tail = (dx_ / tn, dy_ / tn)

        # 端点: P0 = 延边终点, P3 = 弓形起点
        P0 = (trajectory[junction_idx - 1][0], trajectory[junction_idx - 1][1])
        P3 = (trajectory[junction_idx][0], trajectory[junction_idx][1])
        # 控制点偏移距离: 至少 0.3m, 端距一半内
        chord = math.hypot(P3[0] - P0[0], P3[1] - P0[1])
        bevel = max(0.3, min(chord * 0.5, 1.5))
        P1 = (P0[0] + bevel * tan_head[0], P0[1] + bevel * tan_head[1])
        P2 = (P3[0] - bevel * tan_tail[0], P3[1] - bevel * tan_tail[1])

        # 生成 samples 个贝塞尔中间点
        bezier = CoveragePlanner._bezier_arc(P0, P1, P2, P3, samples)

        # 替换衔接段: 去掉 junction_idx-1 和 junction_idx 两个端点, 插入 samples 个贝塞尔中间点
        new_traj = trajectory[:junction_idx - 1] + bezier + trajectory[junction_idx + 1:]
        return new_traj

    @staticmethod
    def _smooth_sharp_corners(
        trajectory: List[Waypoint],
        sharp_deg: float = 35.0,
        samples: int = 12,
    ) -> List[Waypoint]:
        """逐点高曲率贝塞尔替换: 把路径中的尖锐角(转向角>sharp_deg)磨成平滑弧。

        方案A(全面改造): 扫描整个轨迹, 对每个"前段→后段方向变化 > sharp_deg"的
        中间点, 用三次贝塞尔替换该点及其前一点、后一点:
          P0=前一点, P3=后一点, P1 沿前段方向延伸, P2 沿后段方向反向延伸。
        端点切线分别贴合前段/后段方向 → 切线连续, 磨掉扫描线连接处的尖刺。
        注意: 只处理真尖角, 直线段/已有平滑弧不受影响。
        """
        n = len(trajectory)
        if n < 4:
            return trajectory[:]
        # 遍历原轨迹, 记录所有尖角点索引(i), 从后往前替换避免索引偏移。
        # 每个尖角替换 [i-1, i, i+1] 三点为 samples 个贝塞尔中间点。
        result: List[Waypoint] = list(trajectory)
        sharp_idx: List[int] = []
        for i in range(1, n - 1):
            dx0 = trajectory[i][0] - trajectory[i - 1][0]
            dy0 = trajectory[i][1] - trajectory[i - 1][1]
            dx1 = trajectory[i + 1][0] - trajectory[i][0]
            dy1 = trajectory[i + 1][1] - trajectory[i][1]
            l0 = math.hypot(dx0, dy0)
            l1 = math.hypot(dx1, dy1)
            if l0 < 1e-9 or l1 < 1e-9:
                continue
            yaw0 = math.atan2(dy0, dx0)
            yaw1 = math.atan2(dy1, dx1)
            turn = abs((yaw1 - yaw0 + math.pi) % (2 * math.pi) - math.pi)
            if turn > math.radians(sharp_deg):
                sharp_idx.append(i)
        # 避免相邻尖角重叠(替换会占用邻居点), 只保留间隔>=2的尖角
        filtered: List[int] = []
        for idx in sharp_idx:
            if filtered and idx - filtered[-1] < 2:
                continue
            filtered.append(idx)
        # 从后往前替换
        for i in reversed(filtered):
            P0 = (result[i - 1][0], result[i - 1][1])
            P3 = (result[i + 1][0], result[i + 1][1])
            dx0 = result[i][0] - result[i - 1][0]
            dy0 = result[i][1] - result[i - 1][1]
            dx1 = result[i + 1][0] - result[i][0]
            dy1 = result[i + 1][1] - result[i][1]
            l0 = math.hypot(dx0, dy0)
            l1 = math.hypot(dx1, dy1)
            if l0 < 1e-9 or l1 < 1e-9:
                continue
            tan_head = (dx0 / l0, dy0 / l0)
            tan_tail = (dx1 / l1, dy1 / l1)
            chord = math.hypot(P3[0] - P0[0], P3[1] - P0[1])
            bevel = max(0.25, min(chord * 0.5, 1.2))
            P1 = (P0[0] + bevel * tan_head[0], P0[1] + bevel * tan_head[1])
            P2 = (P3[0] - bevel * tan_tail[0], P3[1] - bevel * tan_tail[1])
            bezier = CoveragePlanner._bezier_arc(P0, P1, P2, P3, samples)
            # 从后往前替换, 前面索引不受影响
            result = result[:i - 1] + bezier + result[i + 2:]
        return result

    
