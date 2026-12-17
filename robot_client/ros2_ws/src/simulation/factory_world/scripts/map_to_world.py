#!/usr/bin/env python3
"""把 ROS 2D 占据栅格地图（PGM + YAML）转成 Gz Sim 世界。

为什么需要转换：
  .pgm/.yaml 是 Nav2/AMCL 用的二维占据栅格，Gazebo 不认识这种文件；
  Gazebo 需要的是三维几何（SDF）。这里把“占据”像素变成 3D 墙体盒子，
  于是 Gazebo 的碰撞、激光、相机和 Nav2 的地图在同一个坐标系里对齐。

坐标约定（很重要）：
  ROS 地图 YAML 的 origin 是「左下角像素在地图坐标系中的位姿」；
  PGM 第 0 行是图像顶部（y 最大）。本脚本按此把像素换算到地图坐标系，
  生成的 Gazebo 世界坐标 x/y 与 ROS 的 map 坐标系完全一致。

用法：
  python3 scripts/map_to_world.py \
      --map-yaml maps/factory_map.yaml \
      --output worlds/factory_map.sdf \
      --wall-height 1.5

  # 未知区域（YAML 里 205 灰度）默认当空地；如果希望未知也当墙：
  #   --unknown wall
"""

import argparse
import os
import sys

import yaml


def read_pgm(path):
    """读 P5 二进制 PGM，返回 (width, height, maxval, bytes)。"""
    with open(path, 'rb') as f:
        data = f.read()

    tokens = []
    i = 0
    while len(tokens) < 4:
        while i < len(data) and data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            while i < len(data) and data[i:i + 1] not in b'\r\n':
                i += 1
            continue
        j = i
        while j < len(data) and not data[j:j + 1].isspace():
            j += 1
        tokens.append(data[i:j])
        i = j

    magic = tokens[0]
    if magic != b'P5':
        raise ValueError(f'只支持 P5 二进制 PGM，实际是 {magic!r}')
    width, height, maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
    i += 1  # 跳过 maxval 后的单个空白
    pixels = data[i:i + width * height]
    if len(pixels) != width * height:
        raise ValueError('PGM 像素数据长度不符')
    return width, height, maxval, pixels


def classify(value, maxval, negate, occupied_thresh, free_thresh):
    """按 ROS map_server 规则返回 'occupied' / 'free' / 'unknown'。"""
    v = value * 255.0 / maxval
    occ_prob = (255.0 - v) / 255.0 if not negate else v / 255.0
    if occ_prob > occupied_thresh:
        return 'occupied'
    if occ_prob < free_thresh:
        return 'free'
    return 'unknown'


def occupied_grid(pixels, width, height, maxval, negate,
                  occupied_thresh, free_thresh, unknown_as_wall):
    grid = []
    for r in range(height):
        row = []
        base = r * width
        for c in range(width):
            kind = classify(pixels[base + c], maxval, negate,
                            occupied_thresh, free_thresh)
            if kind == 'occupied':
                row.append(True)
            elif kind == 'unknown':
                row.append(unknown_as_wall)
            else:
                row.append(False)
        grid.append(row)
    return grid


def merge_rectangles(grid, width, height):
    """逐行做游程编码，再把上下相邻且区间完全相同的游程合并成矩形。

    返回 [(row_start, row_end, col_start, col_end), ...]（闭区间）。
    这样几万个像素变成几百个盒子，Gazebo 才跑得动。
    """
    rectangles = []
    active = {}  # (col_start, col_end) -> row_start

    for r in range(height):
        current = set()
        c = 0
        row = grid[r]
        while c < width:
            if row[c]:
                start = c
                while c < width and row[c]:
                    c += 1
                current.add((start, c - 1))
            else:
                c += 1

        for interval in list(active):
            if interval not in current:
                rectangles.append((active.pop(interval), r - 1,
                                   interval[0], interval[1]))
        for interval in current:
            active.setdefault(interval, r)

    for interval, row_start in active.items():
        rectangles.append((row_start, height - 1, interval[0], interval[1]))
    return rectangles


def rect_to_pose(rect, width, height, resolution, origin):
    """把像素矩形换算成世界坐标中心与尺寸。"""
    r0, r1, c0, c1 = rect
    ncols = c1 - c0 + 1
    nrows = r1 - r0 + 1

    x = origin[0] + (c0 + ncols / 2.0) * resolution
    # 第 r 行像素中心的 y：origin_y + (height - 0.5 - r) * resolution
    y = origin[1] + (height - 0.5 - (r0 + r1) / 2.0) * resolution
    return x, y, ncols * resolution, nrows * resolution


def add_factory_interior(add, width, height, resolution, origin):
    """Add finishes outside the lidar scan plane without adding collisions."""
    size_x, size_y = width * resolution, height * resolution
    x_mid = origin[0] + size_x / 2
    y_mid = origin[1] + size_y / 2

    def box(name, pose, size, color, emissive=False):
        x, y, z = pose
        sx, sy, sz = size
        add(f'        <visual name="{name}">')
        add(f'          <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose>')
        add(f'          <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>')
        add(f'          <material><ambient>{color}</ambient><diffuse>{color}</diffuse>')
        if emissive:
            add(f'            <emissive>{color}</emissive>')
        add('          </material>')
        add('        </visual>')

    add('    <model name="factory_interior">')
    add('      <static>true</static><link name="finishes">')
    for index, x in enumerate((x_mid - 0.85, x_mid + 0.85)):
        box(f'aisle_line_{index}', (x, y_mid, 0.002), (0.06, size_y * 0.82, 0.002),
            '0.94 0.66 0.08 1')
    for index in range(10):
        box(f'crosswalk_{index}', (x_mid - 0.68 + index * 0.15, y_mid + 1.4, 0.003),
            (0.07, 0.72, 0.002), '0.83 0.85 0.81 1')

    for index in range(6):
        y = origin[1] + (index + 0.5) * size_y / 6
        box(f'roof_beam_{index}', (x_mid, y, 3.28), (size_x, 0.16, 0.29),
            '0.15 0.19 0.23 1')
        for bay in range(3):
            x = origin[0] + (bay + 0.5) * size_x / 3
            box(f'light_housing_{index}_{bay}', (x, y, 3.08), (2.0, 0.32, 0.12),
                '0.22 0.24 0.25 1')
            box(f'light_diffuser_{index}_{bay}', (x, y, 3.007), (1.88, 0.23, 0.025),
                '0.85 0.88 0.91 1', emissive=True)
    for index, x in enumerate((x_mid - size_x * 0.32, x_mid + size_x * 0.32)):
        box(f'overhead_service_tray_{index}', (x, y_mid, 2.72), (0.24, size_y, 0.10),
            '0.54 0.19 0.08 1')
    add('      </link>')
    add('    </model>')

    for index in range(3):
        y = origin[1] + (index + 0.5) * size_y / 3
        add(f'    <light name="bay_light_{index}" type="point">')
        add(f'      <pose>{x_mid:.3f} {y:.3f} 2.95 0 0 0</pose>')
        add('      <diffuse>0.62 0.65 0.70 1</diffuse>')
        add('      <specular>0.20 0.21 0.23 1</specular>')
        add('      <cast_shadows>false</cast_shadows>')
        add('      <attenuation><range>12</range><constant>0.55</constant>'
            '<linear>0.08</linear><quadratic>0.03</quadratic></attenuation>')
        add('    </light>')


def add_rack_docking_tag(box, depth, offset, tag_id):
    """Render a distinct tag36h11 at each column's docking center."""
    import cv2
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    draw = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
    cells = draw(dictionary, tag_id, 8)
    # The black-bordered tag is 0.15 m wide, with a white quiet zone.
    cell = 0.15 / 8
    front = -depth / 2
    box('visual', f'dock_tag_{tag_id}_board', (offset, front - 0.004, 0.50),
        (0.19, 0.008, 0.19), '1 1 1 1')
    for row, pixels in enumerate(cells):
        for column, pixel in enumerate(pixels):
            if pixel == 0:
                box('visual', f'dock_tag_{tag_id}_{row}_{column}',
                    (offset + (column - 3.5) * cell, front - 0.0085,
                     0.50 + (3.5 - row) * cell),
                    (cell, 0.001, cell), '0 0 0 1')


def add_workstation(box, number, width, depth):
    """North-facing cabinet bench. The handover markings are flush with the top."""
    accent = ('0.05 0.42 0.78 1', '0.04 0.59 0.42 1', '0.96 0.44 0.06 1',
              '0.54 0.29 0.76 1')[number - 1]
    steel = '0.15 0.20 0.26 1'
    white = '0.91 0.94 0.96 1'
    front = depth / 2

    def visual(label, pose, size, color):
        box('visual', label, pose, size, color)

    box('collision', 'cabinet_collision', (0, 0, 0.35), (width, depth, 0.70))
    box('collision', 'worktop_collision', (0, 0, 0.73), (width, depth, 0.06))
    visual('cabinet', (0, 0, 0.35), (width, depth, 0.70), steel)
    visual('worktop', (0, 0, 0.73), (width, depth, 0.06), white)
    for k, side in enumerate((-1, 1)):
        for drawer in range(3):
            z = 0.19 + drawer * 0.19
            visual(f'drawer_{k}_{drawer}', (side * 0.34, front + 0.002, z),
                   (0.65, 0.004, 0.177), accent)
            visual(f'handle_{k}_{drawer}', (side * 0.34, front + 0.006, z + 0.04),
                   (0.22, 0.006, 0.018), steel)
        visual(f'bay_{k}', (side * 0.55, front + 0.82, 0.003),
               (0.035, 1.35, 0.002), accent)
        visual(f'pad_x_{k}', (side * 0.14, front - 0.10, 0.7605),
               (0.012, 0.18, 0.001), accent)
        visual(f'pad_y_{k}', (0, front - 0.10 + side * 0.09, 0.7605),
               (0.29, 0.012, 0.001), accent)
    # Seven-segment station number on the rear sign, visible from the aisle.
    visual('sign', (0, -front + 0.02, 0.92), (width, 0.04, 0.32), accent)
    box('collision', 'sign_collision', (0, -front + 0.02, 0.92), (width, 0.04, 0.32))
    segments = [(0, 1), (-1, 0.5), (-1, -0.5), (0, -1),
                (1, -0.5), (1, 0.5), (0, 0)]
    for i in ('12', '01643', '01623', '5612')[number - 1]:
        dx, dz = segments[int(i)]
        visual('digit_' + i, (dx * 0.055, -front + 0.042, 0.92 + dz * 0.11),
               (0.02, 0.004, 0.11) if dx else (0.11, 0.004, 0.02), white)


def add_factory_fixtures(add, fixtures):
    for name, kind, (x, y, width, depth) in fixtures:
        add(f'    <model name="{name}">')
        add('      <static>true</static>')
        add(f'      <pose>{x:.4f} {y:.4f} 0 0 0 0</pose>')
        add('      <link name="fixture">')

        def box(tag, label, position, size, color=None):
            pose = ' '.join(f'{value:.4f}' for value in position)
            dimensions = ' '.join(f'{value:.4f}' for value in size)
            add(f'        <{tag} name="{label}">')
            add(f'          <pose>{pose} 0 0 0</pose>')
            add(f'          <geometry><box><size>{dimensions}</size></box></geometry>')
            if color:
                add(f'          <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>')
            add(f'        </{tag}>')

        if kind == 'rack':
            if name in ('rack_a', 'rack_b', 'rack_c'):
                first_tag = 8 + 3 * (ord(name[-1]) - ord('a'))
                for column in range(3):
                    add_rack_docking_tag(box, depth, (column - 1) * 0.8 + 0.1, first_tag + column)

            def solid(label, position, size, color):
                box('collision', f'{label}_collision', position, size)
                box('visual', label, position, size, color)

            # Match the mapped footprint at lidar height while leaving the bays open.
            solid('kick_plate', (0, 0, 0.16), (width, depth, 0.32), '0.15 0.20 0.27 1')
            for index, z in enumerate((0.60, 0.80, 1.00)):
                solid(f'shelf_{index}', (0, 0, z), (width, depth, 0.06), '0.91 0.42 0.08 1')
                box('visual', f'deck_{index}', (0, 0, z + 0.029),
                    (width - 0.09, depth - 0.08, 0.004), '0.49 0.43 0.35 1')
            for end, px in enumerate((-width / 2 + 0.025, width / 2 - 0.025)):
                for side, py in enumerate((-depth / 2 + 0.025, depth / 2 - 0.025)):
                    solid(f'upright_{end}_{side}', (px, py, 1.06),
                          (0.05, 0.05, 1.48), '0.12 0.25 0.42 1')
                for level, z in enumerate((0.70, 0.90, 1.10)):
                    box('visual', f'post_marker_{end}_{level}',
                        (px, -depth / 2 - 0.001, z), (0.032, 0.002, 0.033),
                        '0.94 0.88 0.58 1')
            for index, px in enumerate((-width / 3, 0, width / 3)):
                box('visual', f'bay_label_{index}', (px, -depth / 2 - 0.001, 0.60),
                    (0.10, 0.002, 0.035), '0.94 0.93 0.87 1')
        elif kind == 'workstation':
            add_workstation(box, int(name.split('_')[-1]), width, depth)
        else:
            box('collision', 'footprint', (0, 0, 0.5), (width, depth, 1.0))
            box('visual', 'charger_cabinet', (0, 0, 0.5), (width, depth, 1.0), '0.12 0.35 0.30 1')
            box('visual', 'indicator_panel', (0, -depth / 2 - 0.005, 0.79),
                (0.36, 0.01, 0.18), '0.30 0.85 0.48 1')
            box('visual', 'parking_bay', (0, -0.88, 0.004),
                (1.35, 1.38, 0.002), '0.16 0.42 0.32 1')
            for index, px in enumerate((-0.66, 0.66)):
                box('visual', f'bay_edge_{index}', (px, -0.88, 0.006),
                    (0.045, 1.38, 0.002), '0.93 0.79 0.24 1')
        add('      </link>')
        add('    </model>')

        if kind == 'rack':
            for index, offset in enumerate((-width / 3, 0, width / 3), start=1):
                # Front-row parts fit the 85 mm jaws along their 55 mm axis.
                add_carton(add, f'{name}_l01_c{index:02d}',
                           (x + offset, y - depth / 2 + 0.08, 0.631),
                           (0.055, 0.09, 0.07), 0.09)
                for level, z in ((2, 0.831), (3, 1.031)):
                    add_carton(add, f'{name}_l{level:02d}_c{index:02d}',
                               (x + offset, y - depth / 2 + 0.06, z),
                               (0.055, 0.09, 0.07), 0.09)


def add_carton(add, name, position, size, mass):
    """Add a movable carton with a box collision and matching inertia."""
    x, y, bottom = position
    length, width, height = size
    dimensions = f'{length:.4f} {width:.4f} {height:.4f}'
    inertia_x = mass * (width**2 + height**2) / 12
    inertia_y = mass * (length**2 + height**2) / 12
    inertia_z = mass * (length**2 + width**2) / 12
    add(f'    <model name="{name}">')
    add(f'      <pose>{x:.4f} {y:.4f} {bottom + height / 2:.4f} 0 0 0</pose>')
    add('      <link name="carton">')
    add('        <inertial>')
    add(f'          <mass>{mass}</mass>')
    add(f'          <inertia><ixx>{inertia_x:.9f}</ixx><iyy>{inertia_y:.9f}</iyy>'
        f'<izz>{inertia_z:.9f}</izz></inertia>')
    add('        </inertial>')
    add('        <collision name="carton">')
    add(f'          <geometry><box><size>{dimensions}</size></box></geometry>')
    add('          <surface><friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode>'
        '</friction></surface>')
    add('        </collision>')
    for label, pose, dimensions, color in (
        ('cardboard', '0 0 0', dimensions, '0.62 0.42 0.24 1'),
        ('tape', f'0 0 {height / 2 + 0.0003:.4f}',
         f'{length * 0.28:.4f} {width:.4f} 0.0005', '0.80 0.62 0.34 1'),
        ('label', f'0 {-width / 2 - 0.0003:.4f} {height * 0.14:.4f}',
         f'{length * 0.58:.4f} 0.0005 {height * 0.31:.4f}', '0.92 0.90 0.82 1'),
    ):
        add(f'        <visual name="{label}"><pose>{pose} 0 0 0</pose>')
        add(f'          <geometry><box><size>{dimensions}</size></box></geometry>')
        add(f'          <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>')
        add('        </visual>')
    add('      </link>')
    add('    </model>')


def render_world(world_name, rectangles, width, height, resolution, origin,
                 wall_height, map_yaml, source_rel, factory_interior=False, fixtures=()):
    lines = []
    add = lines.append

    add('<?xml version="1.0" ?>')
    add('<!--')
    add('  由 factory_world/scripts/map_to_world.py 自动生成，请勿手工编辑。')
    add(f'  来源地图: {source_rel}')
    add(f'  分辨率: {resolution} m/px, 尺寸: {width} x {height} px')
    add(f'  origin: [{origin[0]}, {origin[1]}, {origin[2]}]')
    add(f'  墙体: {len(rectangles)} 个盒子, 高度 {wall_height} m')
    add('  坐标系与 ROS map 坐标系一致（x/y 直接对应）。')
    add('-->')
    add('<sdf version="1.9">')
    add(f'  <world name="{world_name}">')
    add('')
    add('    <physics name="1ms" type="ignored">')
    add('      <max_step_size>0.001</max_step_size>')
    add('      <real_time_factor>1.0</real_time_factor>')
    add('    </physics>')
    add('')
    add('    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>')
    add('    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>')
    add('    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>')
    add('    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>')
    add('')
    add('    <!-- 渲染类传感器（lidar/camera）必需 -->')
    add('    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">')
    add('      <render_engine>ogre2</render_engine>')
    add('    </plugin>')
    add('    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>')
    add('')
    if factory_interior:
        add('    <scene><ambient>0.42 0.42 0.42 1</ambient></scene>')
        add_factory_interior(add, width, height, resolution, origin)

    add('    <light type="directional" name="sun">')
    add('      <cast_shadows>true</cast_shadows>')
    add('      <pose>0 0 10 0 0 0</pose>')
    add('      <diffuse>0.8 0.8 0.8 1</diffuse>')
    add('      <specular>0.2 0.2 0.2 1</specular>')
    add('      <attenuation>')
    add('        <range>1000</range><constant>0.9</constant>')
    add('        <linear>0.01</linear><quadratic>0.001</quadratic>')
    add('      </attenuation>')
    add('      <direction>-0.5 0.1 -0.9</direction>')
    add('    </light>')
    add('')
    add('    <model name="ground_plane">')
    add('      <static>true</static>')
    add('      <link name="link">')
    add('        <collision name="collision">')
    add('          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>')
    add('        </collision>')
    add('        <visual name="visual">')
    add('          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>')
    if factory_interior:
        add('          <material><ambient>0.36 0.38 0.39 1</ambient>'
            '<diffuse>0.36 0.38 0.39 1</diffuse><specular>0.14 0.14 0.14 1</specular></material>')
    else:
        add('          <material><ambient>0.8 0.8 0.8 1</ambient>'
            '<diffuse>0.8 0.8 0.8 1</diffuse><specular>0.8 0.8 0.8 1</specular></material>')
    add('        </visual>')
    add('      </link>')
    add('    </model>')
    add('')
    add('    <!-- 地图墙体：一个静态 link 下挂所有 collision/visual -->')
    add('    <model name="map_walls">')
    add('      <static>true</static>')
    add('      <link name="walls">')

    for i, rect in enumerate(rectangles):
        x, y, sx, sy = rect_to_pose(rect, width, height, resolution, origin)
        z = wall_height / 2.0
        add(f'        <collision name="wall_col_{i}">')
        add(f'          <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>')
        add(f'          <geometry><box><size>{sx:.4f} {sy:.4f} {wall_height:.4f}</size></box></geometry>')
        add('        </collision>')
        add(f'        <visual name="wall_vis_{i}">')
        add(f'          <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>')
        add(f'          <geometry><box><size>{sx:.4f} {sy:.4f} {wall_height:.4f}</size></box></geometry>')
        add('          <material>')
        color = '0.6 0.6 0.6 1'
        if factory_interior:
            color = '0.30 0.43 0.51 1' if abs(x - origin[0] - width * resolution / 2) < 6 else '0.64 0.65 0.63 1'
        add(f'            <ambient>{color}</ambient>')
        add(f'            <diffuse>{color}</diffuse>')
        add('          </material>')
        add('        </visual>')

    add('      </link>')
    add('    </model>')
    add('')
    add_factory_fixtures(add, fixtures)
    add('  </world>')
    add('</sdf>')
    return '\n'.join(lines) + '\n'


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    pkg_dir = os.path.dirname(here)
    if not os.path.isdir(os.path.join(pkg_dir, 'maps')):
        # 安装后运行时（share/factory_world），从 ament 索引取包目录
        from ament_index_python.packages import get_package_share_directory
        pkg_dir = get_package_share_directory('factory_world')

    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--map-yaml',
                        default=os.path.join(pkg_dir, 'maps', 'factory_map.yaml'))
    parser.add_argument('--output',
                        default=os.path.join(pkg_dir, 'worlds', 'factory_map.sdf'))
    parser.add_argument('--world-name', default='factory_map')
    parser.add_argument('--factory-interior', action='store_true',
                        help='加入厂房灯具、钢梁和地面标线')
    parser.add_argument('--wall-height', type=float, default=1.5,
                        help='墙体高度（米）')
    parser.add_argument('--unknown', choices=['free', 'wall'], default='free',
                        help='未知区域按空地还是墙处理')
    args = parser.parse_args()

    with open(args.map_yaml) as f:
        meta = yaml.safe_load(f)

    image_path = meta['image']
    if not os.path.isabs(image_path):
        image_path = os.path.join(os.path.dirname(args.map_yaml), image_path)

    resolution = float(meta.get('resolution', 0.05))
    origin = list(meta.get('origin', [0.0, 0.0, 0.0]))
    if len(origin) > 2 and abs(float(origin[2])) > 1e-6:
        print(f'警告: map origin yaw={origin[2]} 未处理，按 0 生成墙体；'
              '如需支持请先旋转地图或扩展本脚本', file=sys.stderr)
    negate = int(meta.get('negate', 0))
    occupied_thresh = float(meta.get('occupied_thresh', 0.65))
    free_thresh = float(meta.get('free_thresh', 0.196))

    width, height, maxval, pixels = read_pgm(image_path)
    grid = occupied_grid(pixels, width, height, maxval, negate,
                         occupied_thresh, free_thresh,
                         unknown_as_wall=(args.unknown == 'wall'))
    occupied_count = sum(sum(row) for row in grid)
    fixtures = []
    for name, fixture in meta.get('factory_fixtures', {}).items():
        row, col, rows, cols = fixture['cells']
        if not (0 <= row < row + rows <= height and 0 <= col < col + cols <= width):
            raise ValueError(f'设施 {name} 超出地图')
        for r in range(row, row + rows):
            for c in range(col, col + cols):
                if not grid[r][c]:
                    raise ValueError(f'设施 {name} 的地图占用格缺失或重叠')
                grid[r][c] = False
        rect = (row, row + rows - 1, col, col + cols - 1)
        fixtures.append((name, fixture['type'], rect_to_pose(rect, width, height, resolution, origin)))
    rectangles = merge_rectangles(grid, width, height)

    source_rel = os.path.relpath(args.map_yaml, pkg_dir)
    text = render_world(args.world_name, rectangles, width, height,
                        resolution, origin, args.wall_height,
                        args.map_yaml, source_rel, args.factory_interior, fixtures)

    os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
    with open(args.output, 'w') as f:
        f.write(text)

    print(f'地图: {width}x{height} px @ {resolution} m/px '
          f'-> {width * resolution:.2f} x {height * resolution:.2f} m')
    print(f'占据像素: {occupied_count}，合并为 {len(rectangles)} 个墙体盒子和 {len(fixtures)} 个设施')
    print(f'已生成: {args.output}')


if __name__ == '__main__':
    sys.exit(main())
