#!/usr/bin/env python3
"""将 ROS2 2D 栅格地图（.yaml + .pgm）转换为 Gazebo Classic 11 3D 宿舍世界（.world + 3 个合并 STL 网格）。

设计要点（方案 C + VMware 软渲染性能优化）：
1. 严格沿用 map_server 的像素→世界坐标公式，保证激光扫描面（z=0.10m）与 corridor.pgm 1:1 重合，
   可直接复用真机地图 corridor.yaml 与 config/real/mission.yaml 6 点巡检配置；
2. 按位置将障碍物分为三层高度与配色：
   - 外圈墙体（2.20 m 暖白乳胶漆）
   - 两侧床位/衣柜区（1.65 m 胡桃木色）
   - 过道边缘书桌/柜体（0.78 m 浅橡木色）
3. 视觉与碰撞分离优化：
   - 视觉层把数百个小方块合并成 3 个整体二进制 STL 网格（仅 3 次渲染调用，VMware llvmpipe 不卡顿）；
   - 碰撞层保留合并后的轴对齐长方体（ODE 静态 AABB 碰撞极快且与激光射线 100% 精确）；
4. 在过道北侧空位预放一个可鼠标拖拽的快递纸箱（cardboard_box），随时拖到车前体验 bypass/retreat。
"""
from pathlib import Path
import argparse
import struct
import yaml
from PIL import Image
import numpy as np


CATEGORIES = {
    'wall': {
        'height': 2.20,
        'ambient': '0.78 0.76 0.72 1',
        'diffuse': '0.92 0.90 0.85 1',
    },
    'wardrobe': {
        'height': 1.65,
        'ambient': '0.45 0.34 0.25 1',
        'diffuse': '0.62 0.48 0.36 1',
    },
    'desk': {
        'height': 0.78,
        'ambient': '0.60 0.48 0.35 1',
        'diffuse': '0.80 0.66 0.49 1',
    },
}


def classify_pixels(occ: np.ndarray, res: float, ox: float, oy: float) -> dict[str, np.ndarray]:
    """根据世界坐标位置区分外墙、深处高柜/床架与过道边桌椅。"""
    h, w = occ.shape
    masks = {name: np.zeros((h, w), dtype=bool) for name in CATEGORIES}

    for r in range(h):
        wy = oy + (h - 1 - r + 0.5) * res
        for c in range(w):
            if not occ[r, c]:
                continue
            wx = ox + (c + 0.5) * res
            if wx < -1.65 or wx > 4.25 or wy > 1.00 or wy < -1.20:
                masks['wall'][r, c] = True
            elif wy > 0.48 or wy < -0.60:
                masks['wardrobe'][r, c] = True
            else:
                masks['desk'][r, c] = True
    return masks


def merge_rectangles(mask: np.ndarray) -> list[tuple[int, int, int, int]]:
    """贪心最大矩形合并，把零碎的 5cm 像素块合成整块墙面/家具块。"""
    h, w = mask.shape
    used = np.zeros((h, w), dtype=bool)
    rects: list[tuple[int, int, int, int]] = []
    for r in range(h):
        for c in range(w):
            if mask[r, c] and not used[r, c]:
                c2 = c
                while c2 < w and mask[r, c2] and not used[r, c2]:
                    c2 += 1
                r2 = r + 1
                while r2 < h and mask[r2, c:c2].all() and not used[r2, c:c2].any():
                    r2 += 1
                used[r:r2, c:c2] = True
                rects.append((r, c, r2, c2))
    return rects


def box_triangles(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float):
    """返回长方体 5 个可见面（略去贴地底面）的 10 个外法向逆时针三角形。"""
    return [
        # +Z 顶面
        ((0.0, 0.0, 1.0), (x0, y0, z1), (x1, y0, z1), (x1, y1, z1)),
        ((0.0, 0.0, 1.0), (x0, y0, z1), (x1, y1, z1), (x0, y1, z1)),
        # +X 右侧面
        ((1.0, 0.0, 0.0), (x1, y0, z0), (x1, y1, z0), (x1, y1, z1)),
        ((1.0, 0.0, 0.0), (x1, y0, z0), (x1, y1, z1), (x1, y0, z1)),
        # -X 左侧面
        ((-1.0, 0.0, 0.0), (x0, y1, z0), (x0, y0, z0), (x0, y0, z1)),
        ((-1.0, 0.0, 0.0), (x0, y1, z0), (x0, y0, z1), (x0, y1, z1)),
        # +Y 北侧面
        ((0.0, 1.0, 0.0), (x1, y1, z0), (x0, y1, z0), (x0, y1, z1)),
        ((0.0, 1.0, 0.0), (x1, y1, z0), (x0, y1, z1), (x1, y1, z1)),
        # -Y 南侧面
        ((0.0, -1.0, 0.0), (x0, y0, z0), (x1, y0, z0), (x1, y0, z1)),
        ((0.0, -1.0, 0.0), (x0, y0, z0), (x1, y0, z1), (x0, y0, z1)),
    ]


def write_binary_stl(path: Path, triangles: list) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    header = b'ROS2_patrol_robot dorm_corridor merged visual mesh'.ljust(80, b'\x00')[:80]
    with path.open('wb') as f:
        f.write(header)
        f.write(struct.pack('<I', len(triangles)))
        for n, v1, v2, v3 in triangles:
            f.write(struct.pack('<12fH', *n, *v1, *v2, *v3, 0))


def write_model_config(model_dir: Path) -> None:
    model_dir.mkdir(parents=True, exist_ok=True)
    (model_dir / 'model.config').write_text(
        '''<?xml version="1.0"?>
<model>
  <name>dorm_corridor</name>
  <version>1.0</version>
  <author><name>ROS2_patrol_robot</name></author>
  <description>Merged visual meshes for 3D dorm corridor generated from corridor.pgm.</description>
</model>
''',
        encoding='utf-8',
    )


def build_world_sdf(map_yaml: Path, out_world: Path) -> dict[str, int]:
    meta = yaml.safe_load(map_yaml.read_text(encoding='utf-8'))
    pgm_path = (map_yaml.parent / meta['image']).resolve()
    res = float(meta['resolution'])
    ox, oy = float(meta['origin'][0]), float(meta['origin'][1])
    occ_thresh = float(meta.get('occupied_thresh', 0.65))
    pixel_cutoff = int(round(255.0 * (1.0 - occ_thresh)))

    arr = np.array(Image.open(pgm_path).convert('L'))
    h, w = arr.shape
    occ = arr < pixel_cutoff

    model_dir = out_world.parent / 'models' / 'dorm_corridor'
    mesh_dir = model_dir / 'meshes'
    write_model_config(model_dir)

    masks = classify_pixels(occ, res, ox, oy)
    stats: dict[str, int] = {'occupied_pixels': int(occ.sum())}
    collision_elements: list[str] = []
    visual_elements: list[str] = []

    idx = 0
    for cat, cfg in CATEGORIES.items():
        rects = merge_rectangles(masks[cat])
        stats[cat] = len(rects)
        height = cfg['height']
        amb = cfg['ambient']
        diff = cfg['diffuse']
        tris: list = []

        for r1, c1, r2, c2 in rects:
            idx += 1
            x0 = ox + c1 * res
            x1 = ox + c2 * res
            y0 = oy + (h - r2) * res
            y1 = oy + (h - r1) * res
            sx = x1 - x0
            sy = y1 - y0
            cx = 0.5 * (x0 + x1)
            cy = 0.5 * (y0 + y1)
            cz = 0.5 * height
            tag = f'{cat}_{idx}'
            collision_elements.append(
                f'        <collision name="{tag}_col">\n'
                f'          <pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 0</pose>\n'
                f'          <geometry><box><size>{sx:.4f} {sy:.4f} {height:.2f}</size></box></geometry>\n'
                f'        </collision>'
            )
            tris.extend(box_triangles(x0, x1, y0, y1, 0.0, height))

        if tris:
            stl_name = f'dorm_{cat}.stl'
            write_binary_stl(mesh_dir / stl_name, tris)
            visual_elements.append(
                f'        <visual name="dorm_{cat}_vis">\n'
                f'          <geometry>\n'
                f'            <mesh><uri>model://dorm_corridor/meshes/{stl_name}</uri></mesh>\n'
                f'          </geometry>\n'
                f'          <material>\n'
                f'            <ambient>{amb}</ambient>\n'
                f'            <diffuse>{diff}</diffuse>\n'
                f'            <specular>0.05 0.05 0.05 1</specular>\n'
                f'          </material>\n'
                f'        </visual>'
            )

    stats['total_boxes'] = idx
    geometry_block = '\n'.join(visual_elements + collision_elements)

    sdf = f'''<?xml version="1.0"?>
<!--
  自动生成自 {map_yaml.name} ({w}x{h} px, {res} m/px, origin=[{ox}, {oy}])
  生成命令：python3 tools/pgm_to_gazebo_world.py
  合并统计：{stats['occupied_pixels']} 个占据像素 -> 3 个合并 STL 视觉网格 + {stats['total_boxes']} 个 ODE 碰撞块
  （外墙 {stats['wall']} / 两侧高柜床位 {stats['wardrobe']} / 过道边桌椅 {stats['desk']}）
-->
<sdf version="1.6">
  <world name="dorm_corridor">
    <!-- 针对 VMware 4 核虚拟机优化：2ms 步长 / 500Hz 兼顾物理稳定与低 CPU 占用 -->
    <physics type="ode">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>500</real_time_update_rate>
    </physics>

    <!-- 明亮柔和室内光（关闭实时阴影以显著提升 VMware 帧率） -->
    <scene>
      <ambient>0.68 0.68 0.70 1</ambient>
      <background>0.82 0.86 0.90 1</background>
      <shadows>false</shadows>
    </scene>

    <light name="dorm_ceiling_light" type="directional">
      <cast_shadows>false</cast_shadows>
      <pose>1.0 0.0 6.0 0 0 0</pose>
      <diffuse>0.82 0.82 0.80 1</diffuse>
      <specular>0.12 0.12 0.12 1</specular>
      <direction>-0.25 0.15 -0.95</direction>
    </light>

    <!-- 1. 宿舍浅灰地砖地面 -->
    <model name="dorm_floor">
      <static>true</static>
      <link name="floor_link">
        <collision name="floor_col">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>30 30</size>
            </plane>
          </geometry>
          <surface>
            <friction>
              <ode>
                <mu>1.0</mu>
                <mu2>1.0</mu2>
              </ode>
            </friction>
          </surface>
        </collision>
        <visual name="floor_vis">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>30 30</size>
            </plane>
          </geometry>
          <material>
            <ambient>0.74 0.75 0.77 1</ambient>
            <diffuse>0.84 0.85 0.87 1</diffuse>
            <specular>0.04 0.04 0.04 1</specular>
          </material>
        </visual>
      </link>
    </model>

    <!-- 2. 真机宿舍过道 1:1 3D 墙体与家具结构（3 个合并 STL 视觉网格 + 精确 AABB 碰撞） -->
    <model name="dorm_structure">
      <static>true</static>
      <link name="structure_link">
{geometry_block}
      </link>
    </model>

    <!-- 3. 可拖拽实验快递纸箱：默认停在北侧空位 (2.25, 0.45)，不挡巡检；
            在 Gazebo 中选中它按 T 键拖到过道中间即可实时测试 bypass 绕障 / retreat 撤离！ -->
    <model name="cardboard_box">
      <pose>2.25 0.45 0.14 0 0 0</pose>
      <static>false</static>
      <link name="box_link">
        <inertial>
          <mass>1.2</mass>
          <inertia>
            <ixx>0.015</ixx><ixy>0</ixy><ixz>0</ixz>
            <iyy>0.015</iyy><iyz>0</iyz>
            <izz>0.014</izz>
          </inertia>
        </inertial>
        <collision name="box_col">
          <geometry><box><size>0.26 0.26 0.28</size></box></geometry>
          <surface>
            <friction><ode><mu>0.8</mu><mu2>0.8</mu2></ode></friction>
          </surface>
        </collision>
        <visual name="box_body">
          <geometry><box><size>0.26 0.26 0.28</size></box></geometry>
          <material>
            <ambient>0.64 0.44 0.24 1</ambient>
            <diffuse>0.76 0.55 0.32 1</diffuse>
          </material>
        </visual>
        <visual name="box_tape">
          <pose>0 0 0.141 0 0 0</pose>
          <geometry><box><size>0.262 0.05 0.004</size></box></geometry>
          <material>
            <ambient>0.85 0.78 0.62 1</ambient>
            <diffuse>0.92 0.86 0.72 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

    <!-- 默认启动相机：直接俯瞰整条宿舍过道与出生在 WP1 的 FishBot -->
    <gui fullscreen="0">
      <camera name="user_camera">
        <pose>0.85 -4.10 4.20 0 0.78 1.57</pose>
        <view_controller>orbit</view_controller>
        <projection_type>perspective</projection_type>
      </camera>
    </gui>
  </world>
</sdf>
'''
    out_world.parent.mkdir(parents=True, exist_ok=True)
    out_world.write_text(sdf, encoding='utf-8')
    return stats


def main():
    repo = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description='从 2D ROS 地图生成 Gazebo 3D 宿舍世界')
    parser.add_argument(
        '--map',
        type=Path,
        default=repo / 'src/patrol_bringup/maps/real/corridor.yaml',
        help='输入地图 yaml 路径',
    )
    parser.add_argument(
        '--out',
        type=Path,
        default=repo / 'src/patrol_bringup/worlds/dorm_corridor.world',
        help='输出 Gazebo world 路径',
    )
    args = parser.parse_args()
    stats = build_world_sdf(args.map, args.out)
    print(
        f"Generated {args.out} + 3 merged STL meshes from {args.map}: "
        f"{stats['occupied_pixels']} px -> {stats['total_boxes']} collision boxes "
        f"(wall={stats['wall']}, wardrobe={stats['wardrobe']}, desk={stats['desk']})"
    )


if __name__ == '__main__':
    main()
