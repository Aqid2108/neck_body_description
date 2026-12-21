#!/usr/bin/env python3
"""Regenerate urdf/neck_body.urdf.xacro and config/home_pose.yaml from config/fusion_export.json.

fusion_export.json is written by tools/fusion_export.py (run inside Fusion). No third-party
packages are needed.

Usage:  python3 tools/generate_urdf.py [--density 1.24] [--limit 1.5708]
  --density  g/cm^3 of the 3D-printed parts (PLA). Fusion gave every body "Steel" (7.85),
             so each part's mass is rescaled: printed parts to --density, STS3215 servos to
             a fixed 55 g, aluminium profiles to 2.70 g/cm^3.
  --limit    +/- joint limit (rad) for joints that have no limit in Fusion
             (lower_pitch_joint and head_yaw_joint).
"""
import argparse
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
PKG_NAME = 'neck_body_description_v2'

LINK_COLORS = {
    'base_link': '0.25 0.25 0.27 1',
    'lower_neck_link': '0.55 0.55 0.58 1',
    'upper_neck_link': '0.40 0.40 0.43 1',
    'head_link': '0.80 0.80 0.82 1',
}
JOINT_ORDER = ['lower_pitch_joint', 'upper_pitch_joint', 'head_yaw_joint']
SERVO_MASS_KG = 0.055   # Feetech STS3215
ALU_DENSITY = 2.70      # g/cm^3
EFFORT = 2.9            # N*m, STS3215 at 12 V
VELOCITY = 4.7          # rad/s


def part_mass(part, pla_density):
    name = part['occurrence']
    if 'STS3215' in name:
        return SERVO_MASS_KG
    density = ALU_DENSITY if 'alminum' in name else pla_density
    return part['volume_cm3'] * density / 1000.0


def clean(x, eps=1e-9):
    return 0.0 if abs(x) < eps else float(x)


def fmt(v):
    return ' '.join(f'{clean(x):.6g}' for x in v)


def link_inertial(link, pla_density, frame):
    """Mass, COM (link frame, m) and inertia (kg m^2, about COM) summed over the link's parts."""
    m_tot = 0.0
    mc = [0.0, 0.0, 0.0]
    I0 = [[0.0] * 3 for _ in range(3)]
    for p in link['parts']:
        m = part_mass(p, pla_density)
        s = m / p['mass_kg']
        xx, yy, zz, xy, yz, xz = p['I_world_origin_kgcm2']
        part_I = [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]]
        for i in range(3):
            for j in range(3):
                I0[i][j] += s * part_I[i][j]
        m_tot += m
        for i in range(3):
            mc[i] += m * p['com_cm'][i]
    c = [x / m_tot for x in mc]                      # cm, world
    c2 = sum(x * x for x in c)
    Ic = [[I0[i][j] - m_tot * ((c2 if i == j else 0.0) - c[i] * c[j]) for j in range(3)]
          for i in range(3)]
    Ic = [[x * 1e-4 for x in row] for row in Ic]     # kg cm^2 -> kg m^2
    com = [c[i] / 100.0 - frame[i] for i in range(3)]
    return m_tot, com, Ic


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--density', type=float, default=1.24)
    ap.add_argument('--limit', type=float, default=1.5708)
    args = ap.parse_args()

    data = json.load(open(os.path.join(PKG, 'config', 'fusion_export.json')))
    frames = {ln: l['frame_world_m'] for ln, l in data['links'].items()}

    links_xml = []
    for ln, link in data['links'].items():
        m, com, Ic = link_inertial(link, args.density, frames[ln])
        links_xml.append(f'''
  <!-- {ln}: {', '.join(p['occurrence'].split('+')[-1] for p in link['parts'])} -->
  <link name="{ln}">
    <visual>
      <geometry><mesh filename="package://{PKG_NAME}/meshes/visual/{ln}.stl"/></geometry>
      <material name="{ln}_mat"><color rgba="{LINK_COLORS[ln]}"/></material>
    </visual>
    <collision>
      <geometry><mesh filename="package://{PKG_NAME}/meshes/collision/{ln}.stl"/></geometry>
    </collision>
    <inertial>
      <origin xyz="{fmt(com)}" rpy="0 0 0"/>
      <mass value="{m:.6g}"/>
      <inertia ixx="{Ic[0][0]:.6g}" ixy="{Ic[0][1]:.6g}" ixz="{Ic[0][2]:.6g}" iyy="{Ic[1][1]:.6g}" iyz="{Ic[1][2]:.6g}" izz="{Ic[2][2]:.6g}"/>
    </inertial>
  </link>''')

    by_urdf = {j['urdf_name']: (fn, j) for fn, j in data['joints'].items()}
    joints_xml = []
    for name in JOINT_ORDER:
        fn, j = by_urdf[name]
        xyz = [frames[j['child']][i] - frames[j['parent']][i] for i in range(3)]
        ax = [clean(a, 1e-6) for a in j['axis_world']]
        lo = j['lower'] if j['lower'] is not None else -args.limit
        hi = j['upper'] if j['upper'] is not None else args.limit
        joints_xml.append(f'''
  <!-- Fusion "{fn}" ({j['child']} relative to {j['parent']}); Fusion value v = URDF angle v -->
  <joint name="{name}" type="revolute">
    <parent link="{j['parent']}"/>
    <child link="{j['child']}"/>
    <origin xyz="{fmt(xyz)}" rpy="0 0 0"/>
    <axis xyz="{fmt(ax)}"/>
    <limit lower="{lo:.6f}" upper="{hi:.6f}" effort="{EFFORT}" velocity="{VELOCITY}"/>
    <dynamics damping="0.1" friction="0.05"/>
  </joint>''')

    home = {n: data['fusion_joint_values_at_export_time'][by_urdf[n][0]] for n in JOINT_ORDER}
    ros2_control = '\n'.join(f'''      <joint name="{n}">
        <command_interface name="position"/>
        <state_interface name="position"><param name="initial_value">{home[n]:.6f}</param></state_interface>
        <state_interface name="velocity"/>
      </joint>''' for n in JOINT_ORDER)

    with open(os.path.join(PKG, 'config', 'home_pose.yaml'), 'w', newline='\n') as fh:
        fh.write('# Pose the Fusion design was saved in: start pose of the joint_state_publisher_gui\n'
                 '# sliders (Gazebo uses the same values from the URDF).\n'
                 '/**:\n  ros__parameters:\n    zeros:\n')
        for n in JOINT_ORDER:
            fh.write(f'      {n}: {home[n]:.6f}\n')

    xacro = f'''<?xml version="1.0"?>
<!-- GENERATED by tools/generate_urdf.py from config/fusion_export.json (Fusion 360 "{data['source_document']}").
     Printed-part density: {args.density} g/cm^3. Edit the generator, not this file. -->
<robot name="neck_body_v2" xmlns:xacro="http://www.ros.org/wiki/xacro">

  <xacro:arg name="use_gazebo" default="false"/>
  <xacro:arg name="fix_to_world" default="true"/>

  <xacro:if value="$(arg fix_to_world)">
    <link name="world"/>
    <joint name="world_to_base" type="fixed">
      <parent link="world"/>
      <child link="base_link"/>
      <origin xyz="0 0 0" rpy="0 0 0"/>
    </joint>
  </xacro:if>
{''.join(links_xml)}
{''.join(joints_xml)}

  <xacro:if value="$(arg use_gazebo)">
    <ros2_control name="NeckBodyV2Gz" type="system">
      <hardware>
        <plugin>gz_ros2_control/GazeboSimSystem</plugin>
      </hardware>
{ros2_control}
    </ros2_control>

    <gazebo>
      <plugin filename="gz_ros2_control-system" name="gz_ros2_control::GazeboSimROS2ControlPlugin">
        <parameters>$(find {PKG_NAME})/config/controllers.yaml</parameters>
      </plugin>
    </gazebo>
  </xacro:if>
</robot>
'''
    out = os.path.join(PKG, 'urdf', 'neck_body.urdf.xacro')
    with open(out, 'w', newline='\n') as fh:
        fh.write(xacro)
    print('wrote', out)
    for ln, link in data['links'].items():
        print(f'  {ln}: {link_inertial(link, args.density, frames[ln])[0]:.3f} kg')


if __name__ == '__main__':
    main()
