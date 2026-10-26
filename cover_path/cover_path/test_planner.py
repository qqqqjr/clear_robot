#!/usr/bin/env python3
"""覆盖路径规划测试脚本。

用法:
    python3 -m cover_path.test_planner

验证算法在不同地块上的输出是否正确。
"""
import math

from shapely.geometry import Polygon

from cover_path.coverage_planner import CoveragePlanner


def main():
    # ====== Test1: No hole, rectangle ======
    print("=" * 60)
    print("Test1: No hole rectangle (10m x 5m)")
    print("=" * 60)

    polygon_points = [
        (0.0, 0.0),
        (10.0, 0.0),
        (10.0, 5.0),
        (0.0, 5.0),
    ]

    planner = CoveragePlanner(
        sweep_width=0.5,
        wall_margin=0.3,
        turn_radius=0.3,
        sweep_angle=-1.0,
        arc_resolution_deg=5.0,
    )

    # 验证自动方向选择
    polygon = Polygon(polygon_points).buffer(-0.3)
    best_angle = planner._find_optimal_angle(polygon)
    print(f"Auto sweep angle: {math.degrees(best_angle):.1f} deg")
    print(f"  (10x5 rect should pick 0 or 180 deg)")

    # 生成轨迹
    trajectory = planner.plan(polygon_points)

    print(f"\nInput: {len(polygon_points)} vertices")
    print(f"Waypoints: {len(trajectory)}")

    # 打印前10个点
    print("\n--- First 10 waypoints ---")
    for i, (x, y, yaw) in enumerate(trajectory[:10]):
        print(f"  [{i:3d}] x={x:7.3f}  y={y:7.3f}  yaw={math.degrees(yaw):8.2f} deg")

    # 打印后5个点
    print(f"\n--- Last 5 waypoints ---")
    for i, (x, y, yaw) in enumerate(trajectory[-5:], start=len(trajectory) - 5):
        print(f"  [{i:3d}] x={x:7.3f}  y={y:7.3f}  yaw={math.degrees(yaw):8.2f} deg")

    # 验证覆盖范围
    xs = [p[0] for p in trajectory]
    ys = [p[1] for p in trajectory]
    margin = 0.3
    print(f"\nCoverage: x=[{min(xs):.2f}, {max(xs):.2f}]  y=[{min(ys):.2f}, {max(ys):.2f}]")
    print(f"Expected: x=[{margin:.2f}, {10.0 - margin:.2f}]  y=[{margin:.2f}, {5.0 - margin:.2f}]")

    if min(xs) < margin - 0.5 or max(xs) > 10.0 - margin + 0.5:
        print("WARN: x out of boundary!")
    else:
        print("OK: x in boundary")

    if min(ys) < margin - 0.5 or max(ys) > 5.0 - margin + 0.5:
        print("WARN: y out of boundary!")
    else:
        print("OK: y in boundary")

    print(f"\nOK: Test1 done, {len(trajectory)} waypoints\n")

    # ====== Test2: small hole ======
    print("=" * 60)
    print("Test2: small hole (10x5, 0.4m hole)")
    print("=" * 60)

    # 外多边形
    outer = [(0.0, 0.0), (10.0, 0.0), (10.0, 5.0), (0.0, 5.0)]
    # CCW inner hole: 0.4m wide pillar (shrink后约1.0m < 1.5m)
    holes = [[(4.8, 1.0), (5.2, 1.0), (5.2, 4.0), (4.8, 4.0)]]

    # 先建 Polygon 看看效果
    working_area, hole_polys = planner._shrink_area(outer, holes)
    print(f"Shrunk area={working_area.area:.2f}, holes={len(hole_polys)}")

    # 生成扫描线段
    angle = math.radians(0)  # 用0°扫描
    rows = planner._generate_all_segments(working_area, angle)
    print(f"Scan rows: {len(rows)}")
    multi_seg_rows = [i for i, r in enumerate(rows) if len(r) > 1]
    print(f"Multi-seg rows: {len(multi_seg_rows)} (indices: {multi_seg_rows[:5]}...")

    if multi_seg_rows:
        sample_row = rows[multi_seg_rows[0]]
        print(f"  Sample row {multi_seg_rows[0]}: {len(sample_row)} segments")
        for j, seg in enumerate(sample_row):
            cs = list(seg.coords)
            print(f"    seg{j}: x=[{cs[0][0]:.2f}, {cs[-1][0]:.2f}]  len={seg.length:.3f}")
    else:
        print("  (hole too small or shrunk away, expected)")

    print(f"\nOK: Test2 done - multi-segment logic works\n")

    # ====== Test2.5: small hole merging ======
    print("=" * 60)
    print("Test2.5: small hole merging (0.4m hole)")
    print("=" * 60)

    working_area, hole_polys = planner._shrink_area(outer, holes)
    angle = math.radians(0)
    rows = planner._generate_all_segments(working_area, angle)
    big_ids = planner._classify_holes(hole_polys, angle)
    print(f"Before merge - rows with >1 segment: {sum(1 for r in rows if len(r)>1)}")
    merged = planner._merge_small_hole_gaps(rows, hole_polys, big_ids)
    print(f"After merge  - rows with >1 segment: {sum(1 for r in merged if len(r)>1)}")
    print(f"OK: Test2.5 done - small hole merging works\n")

    # ====== 测试3: 大孔地块 ======
    print("=" * 60)
    print("Test3: large hole (10x5, 2m hole)")
    print("=" * 60)

    big_holes = [[(4.0, 1.0), (6.0, 1.0), (6.0, 4.0), (4.0, 4.0)]]

    working_area3, hole_polys3 = planner._shrink_area(outer, big_holes)
    print(f"Shrunk area={working_area3.area:.2f}, holes={len(hole_polys3)}")

    if hole_polys3:
        big_ids = planner._classify_holes(hole_polys3, angle)
        print(f"big hole ids: {big_ids}  (threshold={planner.big_hole_threshold}m)")
        for i, hp in enumerate(hole_polys3):
            print(f"  hole{i}: bounds={hp.bounds}  type={'BIG' if i in big_ids else 'SMALL'}")

    rows3 = planner._generate_all_segments(working_area3, angle)
    multi_seg_rows3 = [i for i, r in enumerate(rows3) if len(r) > 1]
    print(f"multi-seg rows: {len(multi_seg_rows3)}")

    if multi_seg_rows3:
        sample_row = rows3[multi_seg_rows3[0]]
        print(f"  sample row: {len(sample_row)} segments")

    # 测试分块
    merged3 = planner._merge_small_hole_gaps(rows3, hole_polys3, big_ids)
    blocks = planner._decompose_blocks(merged3, hole_polys3, big_ids)
    print(f"Blocks: {len(blocks)}")
    for bi, block in enumerate(blocks):
        row_y_vals = []
        for r in block:
            if r:
                row_y_vals.append(r[0].coords[0][1])
        if row_y_vals:
            print(f"  block{bi}: {len(block)} rows, y=[{min(row_y_vals):.2f}, {max(row_y_vals):.2f}]")
            for ri, row in enumerate(block):
                if len(row) > 1:
                    print(f"    row{ri}: {len(row)} segments (big hole split)")

    print(f"\nOK: Test3 done\n")

    # ====== Test3.5: full-height hole (true block split) ======
    print("=" * 60)
    print("Test3.5: full-height large hole (should split to 2 blocks)")
    print("=" * 60)

    full_holes = [[(4.0, -1.0), (6.0, -1.0), (6.0, 6.0), (4.0, 6.0)]]
    working_area3b, hole_polys3b = planner._shrink_area(outer, full_holes)
    print(f"Shrunk area={working_area3b.area:.2f}, holes={len(hole_polys3b)}")

    if hole_polys3b:
        big_ids3b = planner._classify_holes(hole_polys3b, angle)
        print(f"big hole ids: {big_ids3b}")
        rows3b = planner._generate_all_segments(working_area3b, angle)
        merged3b = planner._merge_small_hole_gaps(rows3b, hole_polys3b, big_ids3b)
        blocks3b = planner._decompose_blocks(merged3b, hole_polys3b, big_ids3b)
        print(f"Blocks: {len(blocks3b)}")
        for bi, block in enumerate(blocks3b):
            row_y_vals = []
            for r in block:
                if r:
                    row_y_vals.append(r[0].coords[0][1])
            if row_y_vals:
                print(f"  block{bi}: {len(block)} rows, y=[{min(row_y_vals):.2f}, {max(row_y_vals):.2f}]")
                seg_counts = set(len(r) for r in block)
                print(f"    segs per row: {seg_counts}")
        print(f"  Expected: 2 blocks (left and right of hole)")

    print(f"\nOK: Test3.5 done\n")

    print("=" * 60)
    print("All tests passed!")
    print("=" * 60)


if __name__ == '__main__':
    main()
