#!/usr/bin/env python3
"""把 3.2 的 URDF 在论文 q0 处装配成有两个固定抓取关节的 Classic 世界。"""
import argparse
import math
import os
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import numpy as np
from scipy.spatial.transform import Rotation

Q0 = [2.7213418525, -1.4122802846, -1.7563551820, -3.1145697349, .3651510355, -.0000198944,
      2.0167814840, -1.7293211059, 1.7563489954, -.0270285190, 2.8021833206, -.0000006294]
NAMES = [f'{s}_joint{i}' for s in ('left', 'right') for i in range(1, 7)]
sub = ET.SubElement


def values(x):
    return ' '.join(f'{v:.15g}' for v in x)


def tag(parent, name, text):
    node = sub(parent, name)
    node.text = str(text)
    return node


def transform(origin):
    T = np.eye(4)
    if origin is not None:
        T[:3, 3] = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ')
        T[:3, :3] = Rotation.from_euler('xyz', np.fromstring(origin.get('rpy', '0 0 0'), sep=' ')).as_matrix()
    return T


def pose(T):
    return values([*T[:3, 3], *Rotation.from_matrix(T[:3, :3]).as_euler('xyz')])


def fixed_or_hinge(model, name, kind, parent, child):
    j = sub(model, 'joint', name=name, type=kind)
    tag(j, 'parent', parent)
    tag(j, 'child', child)
    return j


def build_world(urdf, plugin):
    # 将固定连接的腕、掌和夹指合并到其上游刚体；旋转惯量按平行轴定理汇总。
    robot = ET.parse(urdf).getroot()
    links = {n.get('name'): n for n in robot.findall('link')}
    transforms = {'world': np.eye(4)}
    body = {'world': 'world'}
    groups, hinges = {}, []
    q0 = dict(zip(NAMES, Q0))
    for j in robot.findall('joint'):  # 本工程展开后的 URDF 按父子拓扑顺序保存
        name, kind = j.get('name'), j.get('type')
        a, b = j.find('parent').get('link'), j.find('child').get('link')
        T = transforms[a] @ transform(j.find('origin'))
        if kind in ('revolute', 'prismatic'):
            axis = np.fromstring(j.find('axis').get('xyz'), sep=' ')
            if kind == 'revolute':
                T[:3, :3] = T[:3, :3] @ Rotation.from_rotvec(axis*q0[name]).as_matrix()
            else:
                T[:3, 3] += T[:3, :3] @ (.0215*axis)
        transforms[b] = T
        new_body = a == 'world' or kind == 'revolute'
        body[b] = b if new_body else body[a]
        groups.setdefault(body[b], []).append(b)
        if new_body:
            hinges.append((j, body[a], b))

    sdf = ET.Element('sdf', version='1.6')
    world = sub(sdf, 'world', name='plate32')
    tag(world, 'gravity', '0 0 -9.81')
    physics = sub(world, 'physics', name='ode32', type='ode')
    tag(physics, 'max_step_size', '.001')
    tag(physics, 'real_time_update_rate', '1000')
    ode = sub(physics, 'ode')
    solver = sub(ode, 'solver')
    tag(solver, 'type', 'world')
    constraints = sub(ode, 'constraints')
    tag(constraints, 'cfm', '1e-10')
    tag(constraints, 'erp', '0.2')
    light = sub(world, 'light', name='sun', type='directional')
    tag(light, 'direction', '-0.5 0.2 -1')
    tag(light, 'diffuse', '0.95 0.95 0.95 1')
    model = sub(world, 'model', name='plate32_rig')
    tag(model, 'allow_auto_disable', 'false')
    for owner, members in groups.items():
        link = sub(model, 'link', name=owner)
        tag(link, 'pose', pose(transforms[owner]))
        parts = []
        for member in members:
            local = np.linalg.inv(transforms[owner]) @ transforms[member]
            element = links[member]
            inertia = element.find('inertial')
            if inertia is not None:
                I = inertia.find('inertia').attrib
                I = np.array([[float(I['i'+a+b if a<=b else 'i'+b+a]) for b in 'xyz'] for a in 'xyz'])
                com = local @ transform(inertia.find('origin'))
                R = com[:3, :3]
                parts.append((float(inertia.find('mass').get('value')), com[:3, 3], R @ I @ R.T))
            for idx, visual in enumerate(element.findall('visual')):
                mesh = visual.find('geometry/mesh')
                package, rel = mesh.get('filename').removeprefix('package://').split('/', 1)
                file = Path(get_package_share_directory(package)) / rel
                if not file.is_file():
                    raise FileNotFoundError(file)
                v = sub(link, 'visual', name=f'{member}_{idx}')
                tag(v, 'pose', pose(local @ transform(visual.find('origin'))))
                m = sub(sub(v, 'geometry'), 'mesh')
                tag(m, 'uri', file.as_uri())
                tag(m, 'scale', mesh.get('scale', '1 1 1'))
        mass = sum(p[0] for p in parts)
        centre = sum(m*x for m, x, _ in parts) / mass
        tensor = np.zeros((3, 3))
        for m, x, I in parts:
            d = x-centre
            tensor += I + m*(np.dot(d, d)*np.eye(3)-np.outer(d, d))
        inert = sub(link, 'inertial')
        tag(inert, 'mass', mass)
        tag(inert, 'pose', values([*centre, 0, 0, 0]))
        inertia = sub(inert, 'inertia')
        for i in range(3):
            for k in range(i, 3):
                tag(inertia, 'i'+'xyz'[i]+'xyz'[k], tensor[i, k])
    for original, parent, child in hinges:
        name = original.get('name')
        j = fixed_or_hinge(model, name, original.get('type'), parent, child)
        if name in q0:
            axis = sub(j, 'axis')
            tag(axis, 'xyz', original.find('axis').get('xyz'))
            limit = sub(axis, 'limit')
            for key, val in original.find('limit').attrib.items():
                tag(limit, key, float(val)-(q0[name] if key in ('lower','upper') else 0))
            # 3.2 armEvaluate 使用理想名义动力学；此实验中的轴摩擦和阻尼均取零。
    plate = sub(model, 'link', name='plate')
    tag(plate, 'pose', values([0, 0, .4, 0, 0, math.pi/4]))
    inert = sub(plate, 'inertial')
    tag(inert, 'mass', .15)
    inertia = sub(inert, 'inertia')
    for key, val in zip(('ixx','iyy','izz','ixy','ixz','iyz'), (.00112625,.00112625,.00225,0,0,0)):
        tag(inertia, key, val)
    v = sub(plate, 'visual', name='board')
    tag(sub(sub(v, 'geometry'), 'box'), 'size', '.30 .30 .01')
    mat = sub(v, 'material')
    tag(mat, 'ambient', '.12 .52 .7 1')
    tag(mat, 'diffuse', '.12 .52 .7 1')
    R0 = Rotation.from_euler('z', math.pi/4).as_matrix()
    for side, sign in [('left', 1), ('right', -1)]:
        palm = side+'_pgc140_base_link'
        T = transforms[palm]
        tcp = T[:3, 3]+.110*T[:3, 2]
        expected = [0,0,.4]+R0 @ np.array([-.15*sign,0,0])
        expected_R = R0 @ np.array([[0,0,sign],[sign,0,0],[0,1,0]])
        assert np.linalg.norm(tcp-expected)<1e-7 and np.linalg.norm(T[:3,:3]-expected_R)<2e-7
        fixed_or_hinge(model, side+'_rigid_grasp', 'fixed', body[palm], 'plate')
    bridge = sub(model, 'plugin', name='plate32_bridge', filename=str(plugin))
    tag(bridge, 'q0', values(Q0))
    return ET.ElementTree(sdf)


def main():
    cli = argparse.ArgumentParser()
    cli.add_argument('--headless', action='store_true')
    cli.add_argument('--world-only', type=Path, help='只生成 SDF，便于逐项核实')
    args = cli.parse_args()
    share = Path(get_package_share_directory('plate32_sim'))
    plugin = Path(get_package_prefix('plate32_sim'))/'lib/libplate32_step.so'
    if not plugin.is_file():
        raise FileNotFoundError(plugin)
    tree = build_world(share/'model/dualarm_effort.urdf', plugin)
    out = args.world_only or Path(tempfile.mkdtemp(prefix='plate32_'))/'plate32.world'
    ET.indent(tree)
    tree.write(out, encoding='utf-8', xml_declaration=True)
    print('World:', out, flush=True)
    if not args.world_only:
        exe = 'gzserver' if args.headless else 'gazebo'
        os.execlp(exe, exe, '--verbose', '--pause', '-s', 'libgazebo_ros_init.so', str(out))


if __name__ == '__main__':
    main()
