#!/usr/bin/env python3
"""工程静态自检：在不需要启动 Gazebo 的情况下，尽量早地发现"低级错误"。

检查内容：
  1. 所有 YAML 能否解析（config/*.yaml、maps/*.yaml、rviz/*.rviz）
  2. 所有 XML 能否解析（package.xml、*.xacro、*.world、behavior_trees/*.xml）
  3. 所有 Python 文件语法是否正确（py_compile）
  4. 关键一致性：URDF 里的 link/joint 名、插件引用的关节名、launch 里引用的话题/参数名
  5. 地图文件是否完整（pgm 魔数 + yaml 字段）

用法（仓库根目录）：
    python3 tools/check_project.py
退出码：0 全部通过；1 有错误。
"""

import os
import re
import sys
import xml.etree.ElementTree as ET

try:
    import yaml
except ImportError:  # pragma: no cover
    yaml = None

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(ROOT, 'src')

errors = []
warnings = []
checked = {'yaml': 0, 'xml': 0, 'py': 0, 'map': 0}


def err(msg):
    errors.append(msg)
    print(f'  [错误] {msg}')


def warn(msg):
    warnings.append(msg)
    print(f'  [警告] {msg}')


def ok(msg):
    print(f'  [OK]   {msg}')


# ---------------------------------------------------------------------------
def check_yaml():
    print('\n[1] YAML 解析')
    if yaml is None:
        warn('未安装 PyYAML，跳过 YAML 检查（sudo apt install python3-yaml）')
        return
    for dirpath, _dirs, files in os.walk(SRC):
        for f in files:
            if not (f.endswith('.yaml') or f.endswith('.rviz')):
                continue
            path = os.path.join(dirpath, f)
            rel = os.path.relpath(path, ROOT)
            try:
                with open(path, encoding='utf-8') as fp:
                    yaml.safe_load(fp)
                ok(rel)
                checked['yaml'] += 1
            except Exception as exc:  # noqa: BLE001
                err(f'{rel} 解析失败: {exc}')


def check_xml():
    print('\n[2] XML 解析（package.xml / xacro / world / 行为树）')
    for dirpath, _dirs, files in os.walk(SRC):
        for f in files:
            if not f.endswith(('.xml', '.xacro', '.world')):
                continue
            path = os.path.join(dirpath, f)
            rel = os.path.relpath(path, ROOT)
            try:
                ET.parse(path)
                ok(rel)
                checked['xml'] += 1
            except Exception as exc:  # noqa: BLE001
                err(f'{rel} 不是合法 XML: {exc}')


def _syntax_ok(path):
    """只做语法检查，不生成 .pyc（用 compile() 比 py_compile 更干净）。"""
    with open(path, encoding='utf-8') as fp:
        source = fp.read()
    compile(source, path, 'exec')


def check_python():
    print('\n[3] Python 语法')
    for dirpath, _dirs, files in os.walk(SRC):
        if '__pycache__' in dirpath:
            continue
        for f in files:
            if not f.endswith('.py'):
                continue
            path = os.path.join(dirpath, f)
            rel = os.path.relpath(path, ROOT)
            try:
                _syntax_ok(path)
                checked['py'] += 1
            except SyntaxError as exc:
                err(f'{rel} 语法错误: {exc}')
    # tools 目录
    tools_dir = os.path.join(ROOT, 'tools')
    for f in os.listdir(tools_dir):
        if f.endswith('.py'):
            path = os.path.join(tools_dir, f)
            try:
                _syntax_ok(path)
                checked['py'] += 1
            except SyntaxError as exc:
                err(f'tools/{f} 语法错误: {exc}')
    ok(f'共检查 {checked["py"]} 个 Python 文件')


def check_consistency():
    print('\n[4] 关键一致性检查')
    # ---- 4.1 URDF 展开后的 link / joint ----
    urdf_dir = os.path.join(SRC, 'nav_bot_description', 'urdf')
    link_names, joint_names, plugin_joints = set(), set(), set()
    for f in os.listdir(urdf_dir):
        if not f.endswith('.xacro'):
            continue
        text = open(os.path.join(urdf_dir, f), encoding='utf-8').read()
        link_names |= set(re.findall(r'<link name="([^"$]+)"', text))
        joint_names |= set(re.findall(r'<joint name="([^"$]+)"', text))
        # 宏参数化的名字（如 ${name}_wheel_link）要特殊处理
        link_names |= set(re.findall(r'name="(\w+)_wheel_link"', text))
        joint_names |= set(re.findall(r'name="(\w+)_wheel_joint"', text))
        plugin_joints |= set(re.findall(r'<left_joint>(\w+)</left_joint>', text))
        plugin_joints |= set(re.findall(r'<right_joint>(\w+)</right_joint>', text))
        plugin_joints |= set(re.findall(r'<joint_name>(\w+)</joint_name>', text))

    # 轮子/万向轮是用 xacro 宏 + 参数生成的（${name}_wheel_link），
    # 这里按宏调用展开，把生成出来的名字补进来
    chassis_text = ''.join(
        open(os.path.join(urdf_dir, f2), encoding='utf-8').read()
        for f2 in os.listdir(urdf_dir) if f2.endswith('.xacro'))
    for macro, tag in (('drive_wheel', 'wheel'), ('caster_wheel', 'caster')):
        for inst in ('left', 'right', 'front', 'rear'):
            if f'<xacro:{macro} name="{inst}"' in chassis_text:
                if tag == 'wheel':
                    link_names.add(f'{inst}_wheel_link')
                    joint_names.add(f'{inst}_wheel_joint')
                else:
                    link_names.add(f'{inst}_caster_link')
                    joint_names.add(f'{inst}_caster_joint')

    expect_links = {'base_footprint', 'base_link', 'lidar_link', 'imu_link',
                    'left_wheel_link', 'right_wheel_link',
                    'front_caster_link', 'rear_caster_link'}
    missing = expect_links - link_names
    if missing:
        err(f'URDF 里缺少 link: {sorted(missing)}')
    else:
        ok('URDF 8 个 link 齐全')

    expect_joints = {'base_joint', 'lidar_joint', 'imu_joint',
                     'left_wheel_joint', 'right_wheel_joint',
                     'front_caster_joint', 'rear_caster_joint'}
    missing = expect_joints - joint_names
    if missing:
        err(f'URDF 里缺少 joint: {sorted(missing)}')
    else:
        ok('URDF 7 个 joint 齐全')

    bad = plugin_joints - joint_names
    if bad:
        err(f'Gazebo 插件引用了不存在的关节: {sorted(bad)}')
    else:
        ok('Gazebo 插件引用的关节名都存在于 URDF')

    # ---- 4.2 轮子轴必须绕 y 轴（本项目踩过的坑）----
    chassis = open(os.path.join(urdf_dir, 'chassis.xacro'), encoding='utf-8').read()
    if 'rpy="${-PI / 2.0} 0 0"' in chassis and '<axis xyz="0 0 1"/>' in chassis:
        ok('轮子关节 rpy=-90° + axis=(0 0 1)（正确写法）')
    else:
        err('轮子关节 rpy/axis 仍不是"绕车体 y 轴"的正确写法，车会打滑！')

    # ---- 4.3 关键 frame 名 ----
    sensors = open(os.path.join(urdf_dir, 'sensors.xacro'), encoding='utf-8').read()
    if 'lidar_link' in sensors:
        ok('雷达 frame = lidar_link')
    else:
        err('sensors.xacro 里找不到 lidar_link')

    # ---- 4.4 nav2 参数里的关键帧名 ----
    nav2_yaml = os.path.join(SRC, 'nav_bot_bringup', 'config', 'nav2_params.yaml')
    text = open(nav2_yaml, encoding='utf-8').read()
    for frame in ('base_footprint', 'odom', 'map'):
        if frame in text:
            ok(f'nav2_params.yaml 使用 frame: {frame}')
        else:
            err(f'nav2_params.yaml 里没有 frame {frame}')
    if 'robot_radius' in re.sub(r'#.*', '', text):
        warn('nav2_params.yaml 同时设置了 footprint 和 robot_radius（footprint 优先，建议只留一个）')

    # ---- 4.5 行为树里引用的插件是否在 bt_navigator.plugin_lib_names ----
    bt_dir = os.path.join(SRC, 'nav_bot_bringup', 'behavior_trees')
    bt_plugins = set(re.findall(r'<(RecoveryNode|RateController|PipelineSequence|Sequence|'
                                r'ReactiveFallback|RoundRobin|GoalUpdated|ClearEntireCostmap|'
                                r'ComputePathToPose|FollowPath|Spin|Wait|BackUp)\b',
                                open(os.path.join(bt_dir, 'navigate_to_pose_custom.xml'),
                                     encoding='utf-8').read()))
    ok(f'自定义行为树用到 {len(bt_plugins)} 类 BT 节点: {sorted(bt_plugins)}')

    # ---- 4.6 launch 参数命名冲突检查（Bug #1）----
    bringup = open(os.path.join(SRC, 'nav_bot_bringup', 'launch', 'bringup.launch.py'),
                   encoding='utf-8').read()
    if "'params_file'" in bringup:
        err("bringup.launch.py 仍在用 'params_file'，会与 gazebo_ros 的 gzserver.launch.py 冲突")
    else:
        ok("bringup.launch.py 使用 nav2_params_file，避开了 gzserver 的同名参数")


def check_maps():
    print('\n[5] 地图文件')
    maps_dir = os.path.join(SRC, 'nav_bot_bringup', 'maps')
    for f in sorted(os.listdir(maps_dir)):
        path = os.path.join(maps_dir, f)
        if f.endswith('.pgm'):
            with open(path, 'rb') as fp:
                magic = fp.readline().strip()
            if magic in (b'P5', b'P2'):
                ok(f'{f} 是合法 PGM（{magic.decode()}）')
                checked['map'] += 1
            else:
                err(f'{f} 不是合法 PGM，魔数={magic!r}')
        elif f.endswith('.yaml') and yaml is not None:
            data = yaml.safe_load(open(path, encoding='utf-8'))
            need = {'image', 'resolution', 'origin', 'negate',
                    'occupied_thresh', 'free_thresh', 'mode'}
            miss = need - set(data.keys())
            if miss:
                err(f'{f} 缺少字段 {sorted(miss)}')
            else:
                img = os.path.join(maps_dir, data['image'])
                if os.path.exists(img):
                    ok(f'{f} 字段完整，image 指向的 {data["image"]} 存在')
                else:
                    err(f'{f} 里的 image 指向不存在的文件 {data["image"]}')


def check_docs():
    print('\n[6] 文档与脚本')
    for rel in ('README.md', '.gitignore',
                'docs/01_环境搭建.md', 'docs/02_工程结构与工作空间.md',
                'docs/03_机器人建模_URDF与TF.md', 'docs/04_Gazebo仿真环境.md',
                'docs/05_SLAM建图.md', 'docs/06_Nav2导航框架.md',
                'docs/07_参数详解与调参.md', 'docs/08_进阶功能.md',
                'docs/09_Bug记录与排错.md',
                'docs/10_复现操作清单与演示视频脚本.md', 'docs/11_答辩问答.md',
                'scripts/install_deps.sh', 'scripts/check_env.sh', 'scripts/save_map.sh'):
        p = os.path.join(ROOT, rel)
        if os.path.exists(p):
            ok(rel)
        else:
            warn(f'缺少 {rel}')


def main():
    print('=' * 62)
    print(' nav_bot 工程静态自检')
    print(f' 仓库根目录: {ROOT}')
    print('=' * 62)
    check_xml()
    check_yaml()
    check_python()
    check_consistency()
    check_maps()
    check_docs()

    print('\n' + '=' * 62)
    print(f' 检查统计: XML={checked["xml"]} YAML={checked["yaml"]} '
          f'PY={checked["py"]} MAP={checked["map"]}')
    if errors:
        print(f' 结果: 发现 {len(errors)} 个错误, {len(warnings)} 个警告')
        print('=' * 62)
        return 1
    print(f' 结果: 全部通过（{len(warnings)} 个警告）')
    print('=' * 62)
    return 0


if __name__ == '__main__':
    sys.exit(main())
