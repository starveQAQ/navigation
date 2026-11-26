#!/usr/bin/env python3
"""从 Gazebo 世界文件（.world）生成一份“真值地图”，输出 PGM + YAML。

为什么需要这个工具？
    作业要求先 SLAM 建图、再用 AMCL + Nav2 导航。但每次演示都先手推车建一遍图
    太慢，所以仓库里额外提供一份“与仿真世界完全一致”的先验地图，方便：
      1) 第一次跑导航就能直接成功（减少环境因素干扰）
      2) 与真实 SLAM 建出的地图做对比（考核点：地图整洁无重影）

    它也是单一数据源做法的体现：墙体/障碍物只在 nav_demo.world 里写一次，
    地图从这个文件解析生成，改世界后重跑本脚本即可，永远对齐。

用法（在仓库根目录）：
    python3 tools/generate_map_from_world.py \
        --world src/nav_bot_gazebo/worlds/nav_demo.world \
        --out   src/nav_bot_bringup/maps/nav_demo_map \
        --bounds -7 7 -7 7 --resolution 0.05 --spawn 0.0 -1.0

输出：
    <out>.pgm   —— 占用栅格图（0=障碍, 254=空闲, 205=未知）
    <out>.yaml  —— map_server 的地图描述文件

依赖：numpy, Pillow（ROS 2 的 python3-numpy / python3-pil 已自带）
"""

import argparse
import math
import sys
import xml.etree.ElementTree as ET
from collections import deque

import numpy as np
from PIL import Image, ImageDraw

# 三种灰度约定（与 ROS map_server 的 trinary 模式一致）
OCCUPIED = 0
FREE = 254
UNKNOWN = 205

SUPERSAMPLE = 4  # 超采样倍数，让墙体边缘更“硬”、不出现锯齿


# ---------------------------------------------------------------------------
# 1. 解析世界文件
# ---------------------------------------------------------------------------
def parse_pose(elem):
    """解析 <pose>x y z roll pitch yaw</pose>，缺省时返回全 0。"""
    pose = elem.find('pose')
    if pose is None or not pose.text:
        return (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    vals = [float(v) for v in pose.text.split()]
    while len(vals) < 6:
        vals.append(0.0)
    return tuple(vals[:6])


def parse_shapes(model):
    """返回模型里所有碰撞几何的二维轮廓（世界坐标下的多边形点列）。

    支持 box（矩形）和 cylinder（用正多边形近似），忽略 z 方向：
    本项目的雷达是 2D 的，只要障碍物的水平投影。
    """
    px, py, pz, roll, pitch, yaw = parse_pose(model)
    shapes = []

    # 只取 <collision> 里的几何体（<visual> 是渲染用的，与碰撞体重复）
    for collision in model.iter('collision'):
        geometry = collision.find('geometry')
        if geometry is None:
            continue

        box = geometry.find('box')
        if box is not None and box.find('size') is not None:
            vals = [float(v) for v in box.find('size').text.split()]
            sx, sy = vals[0], vals[1]
            hx, hy = sx / 2.0, sy / 2.0
            corners = [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)]
            shapes.append(rotate_translate(corners, px, py, yaw))

        cyl = geometry.find('cylinder')
        if cyl is not None and cyl.find('radius') is not None:
            r = float(cyl.find('radius').text)
            if r > 0.0:
                n = 24    # 用 24 边形近似圆
                corners = [(r * math.cos(2 * math.pi * i / n),
                            r * math.sin(2 * math.pi * i / n))
                           for i in range(n)]
                shapes.append(rotate_translate(corners, px, py, yaw))

    return shapes


def rotate_translate(corners, tx, ty, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    out = []
    for x, y in corners:
        out.append((tx + c * x - s * y, ty + s * x + c * y))
    return out


def load_world(world_path):
    """返回 [(模型名, [多边形, ...]), ...]；跳过动态障碍物与非静态模型。"""
    tree = ET.parse(world_path)
    root = tree.getroot()
    models = []
    for model in root.iter('model'):
        name = model.get('name', 'unnamed')
        # 动态障碍物会移动，不属于“静态先验地图”
        if name.startswith('dynamic_'):
            continue
        # 没有几何体的模型（比如纯坐标系）跳过
        shapes = parse_shapes(model)
        if shapes:
            models.append((name, shapes))
    return models


# ---------------------------------------------------------------------------
# 2. 栅格化
# ---------------------------------------------------------------------------
def rasterize(models, bounds, resolution):
    """把多边形画到栅格图上，返回 (灰度图 numpy 数组, 行列换算函数)。"""
    xmin, xmax, ymin, ymax = bounds
    width = int(round((xmax - xmin) / resolution))
    height = int(round((ymax - ymin) / resolution))
    if width <= 0 or height <= 0:
        raise ValueError(f'地图尺寸非法: {width}x{height}')

    # 先画在超采样画布上，再降采样，边缘更锐利
    canvas = Image.new('L', (width * SUPERSAMPLE, height * SUPERSAMPLE), UNKNOWN)
    draw = ImageDraw.Draw(canvas)

    def world_to_px(x, y):
        """世界坐标 -> 超采样画布像素坐标（注意图像 y 轴向下，世界 y 轴向上）。"""
        col = (x - xmin) / resolution * SUPERSAMPLE
        row = (ymax - y) / resolution * SUPERSAMPLE
        return col, row

    for _name, shapes in models:
        for poly in shapes:
            pts = [world_to_px(x, y) for x, y in poly]
            draw.polygon(pts, fill=OCCUPIED)

    # 降采样：4x4 块里只要有一个障碍像素，该格就算障碍
    arr = np.array(canvas, dtype=np.uint8)
    blocks = arr.reshape(height, SUPERSAMPLE, width, SUPERSAMPLE)
    small = blocks.min(axis=(1, 3))
    return small, (xmin, ymax, resolution)


def flood_fill_free(grid, start_xy, meta):
    """从机器人出生点做 4 连通洪水填充，能到达的格子标为 FREE，其余保持 UNKNOWN。

    这正好模拟“在房间里走一圈建图”的效果：墙外面自然保持未知（灰色）。
    """
    xmin, ymax, resolution = meta
    height, width = grid.shape
    sx, sy = start_xy
    col = int((sx - xmin) / resolution)
    row = int((ymax - sy) / resolution)
    if not (0 <= row < height and 0 <= col < width):
        raise ValueError(f'出生点 {start_xy} 不在地图范围内')
    if grid[row, col] == OCCUPIED:
        raise ValueError(f'出生点 {start_xy} 落在障碍物里，请检查世界文件')

    free_mask = np.zeros_like(grid, dtype=bool)
    queue = deque([(row, col)])
    free_mask[row, col] = True
    while queue:
        r, c = queue.popleft()
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nr, nc = r + dr, c + dc
            if 0 <= nr < height and 0 <= nc < width:
                if not free_mask[nr, nc] and grid[nr, nc] != OCCUPIED:
                    free_mask[nr, nc] = True
                    queue.append((nr, nc))

    out = grid.copy()
    out[free_mask] = FREE
    return out


# ---------------------------------------------------------------------------
# 3. 输出
# ---------------------------------------------------------------------------
def write_map(grid, meta, out_prefix, bounds):
    xmin, ymax, resolution = meta
    xmin_b, xmax_b, ymin_b, ymax_b = bounds
    height, width = grid.shape

    pgm_path = out_prefix + '.pgm'
    yaml_path = out_prefix + '.yaml'

    Image.fromarray(grid, mode='L').save(pgm_path)

    yaml_text = (
        '# 由 tools/generate_map_from_world.py 自动生成，请勿手改\n'
        '# 世界文件 -> 先验地图（与 Gazebo 场景严格一致）\n'
        f'image: {pgm_path.split("/")[-1].split(chr(92))[-1]}\n'
        f'resolution: {resolution}\n'
        f'origin: [{xmin_b:.3f}, {ymin_b:.3f}, 0.000]\n'
        'negate: 0\n'
        'occupied_thresh: 0.65\n'
        'free_thresh: 0.196\n'
        'mode: trinary\n'
    )
    with open(yaml_path, 'w', encoding='utf-8') as f:
        f.write(yaml_text)

    return pgm_path, yaml_path, width, height


def print_ascii(grid, meta, step=5):
    """终端里打印缩略图，方便肉眼检查布局对不对。"""
    xmin, ymax, resolution = meta
    chars = {OCCUPIED: '#', FREE: '.', UNKNOWN: ' '}
    height, width = grid.shape
    print('    俯视图（# 障碍  . 空闲  空白 未知）')
    for r in range(0, height, step):
        line = ''.join(chars.get(int(v), '?') for v in grid[r, ::step])
        y = ymax - r * resolution
        print(f'{y:6.1f} {line}')


# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description='从 Gazebo world 生成 PGM/YAML 地图')
    ap.add_argument('--world', required=True, help='输入 .world 文件')
    ap.add_argument('--out', required=True, help='输出前缀（不含扩展名）')
    ap.add_argument('--bounds', nargs=4, type=float,
                    default=[-7.0, 7.0, -7.0, 7.0],
                    metavar=('XMIN', 'XMAX', 'YMIN', 'YMAX'),
                    help='地图覆盖的世界坐标范围')
    ap.add_argument('--resolution', type=float, default=0.05, help='分辨率 m/格')
    ap.add_argument('--spawn', nargs=2, type=float, default=[0.0, -1.0],
                    metavar=('X', 'Y'), help='机器人出生点（洪水填充起点）')
    args = ap.parse_args()

    models = load_world(args.world)
    print(f'从 {args.world} 解析到 {len(models)} 个静态模型：')
    for name, shapes in models:
        print(f'  - {name} ({len(shapes)} 个几何体)')

    grid, meta = rasterize(models, args.bounds, args.resolution)
    grid = flood_fill_free(grid, args.spawn, meta)
    pgm, yml, width, height = write_map(grid, meta, args.out, args.bounds)

    print_ascii(grid, meta)
    print(f'\n输出完成：\n  {pgm} ({width}x{height})\n  {yml}')
    stat_free = int((grid == FREE).sum())
    stat_occ = int((grid == OCCUPIED).sum())
    stat_unk = int((grid == UNKNOWN).sum())
    print(f'统计：free={stat_free} occupied={stat_occ} unknown={stat_unk}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
