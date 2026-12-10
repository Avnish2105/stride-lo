# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The stride-lo authors
"""STRIDE LiDAR odometry: lifecycle node (respawned on crash) + lifecycle supervisor.

  ros2 launch stride_ros stride_lo.launch.py robot:=anymal_c use_sim_time:=true
  args: robot (anymal_c | stride_rig | default), sensor (config/sensors/<name>.yaml: livox_mid360,
        ouster_os1, velodyne_vlp16, hesai_xt32; '' = the Mid-360 defaults), compute
        (config/compute/<name>.yaml, e.g. jetson_orin; '' = defaults), config (extra params file), use_sim_time,
        requests (true: emit.mode request on /stride_lo/node_request), supervisor, log_level,
        rviz (default true: RViz with rviz/stride_lo.rviz + lo_viz; rviz:=false on a headless robot),
        gt_topic (nav_msgs/Odometry ground truth for lo_viz, e.g. /sim/raw/odom; '' = none),
        viz_base_tf (lo_viz publishes stride_odom -> base; false if another node owns base's TF),
        deskewed (publish /stride_lo/deskewed for RViz; default: same as rviz)
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    share = get_package_share_directory('stride_ros')
    robot = LaunchConfiguration('robot').perform(context)
    sensor = LaunchConfiguration('sensor').perform(context)
    compute = LaunchConfiguration('compute').perform(context)
    extra = LaunchConfiguration('config').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    requests = LaunchConfiguration('requests').perform(context).lower() == 'true'
    supervisor = LaunchConfiguration('supervisor').perform(context).lower() == 'true'
    log_level = LaunchConfiguration('log_level').perform(context)
    rviz = LaunchConfiguration('rviz').perform(context).lower() == 'true'
    gt_topic = LaunchConfiguration('gt_topic').perform(context)
    viz_base_tf = LaunchConfiguration('viz_base_tf').perform(context).lower() == 'true'
    deskewed = LaunchConfiguration('deskewed').perform(context).lower()
    deskewed = rviz if deskewed in ('', 'auto') else deskewed == 'true'
    respawn = LaunchConfiguration('respawn').perform(context).lower() == 'true'
    lidar_only = LaunchConfiguration('lidar_only').perform(context).lower() == 'true'
    twist_bridge = LaunchConfiguration('twist_bridge').perform(context).lower() == 'true'
    twist_frame = LaunchConfiguration('twist_frame').perform(context)

    params = [os.path.join(share, 'config', 'default.yaml')]
    if sensor:
        sensor_file = os.path.join(share, 'config', 'sensors', f'{sensor}.yaml')
        if not os.path.exists(sensor_file):
            presets = sorted(f[:-5] for f in os.listdir(os.path.join(share, 'config', 'sensors')))
            raise RuntimeError(f'no sensor preset "{sensor}" (have: {", ".join(presets)})')
        params.append(sensor_file)
    if compute:
        compute_file = os.path.join(share, 'config', 'compute', f'{compute}.yaml')
        if not os.path.exists(compute_file):
            presets = sorted(f[:-5] for f in os.listdir(os.path.join(share, 'config', 'compute')))
            raise RuntimeError(f'no compute preset "{compute}" (have: {", ".join(presets)})')
        params.append(compute_file)
    robot_file = os.path.join(share, 'config', f'{robot}.yaml')
    if robot != 'default':
        if not os.path.exists(robot_file):
            raise RuntimeError(f'no config for robot "{robot}": {robot_file}')
        params.append(robot_file)
    if extra:
        params.append(extra)
    overrides = {'use_sim_time': use_sim_time, 'debug.publish_deskewed': deskewed}
    if requests:
        overrides.update({'emit.mode': 'request', 'topics.node_request': '/stride_lo/node_request'})
    if lidar_only:   # no IMU on the robot: constant-velocity deskew and seed (INTEGRATION 2.2)
        overrides.update({'imu.enabled': False})
    params.append(overrides)

    nodes = [Node(package='stride_ros', executable='lo_node', name='stride_lo', output='screen',
                  parameters=params, respawn=respawn, respawn_delay=2.0,
                  arguments=['--ros-args', '--log-level', log_level])]
    if supervisor:
        nodes.append(Node(package='stride_ros', executable='lo_supervisor', name='lo_supervisor',
                          output='screen',
                          parameters=[{'node_name': 'stride_lo', 'use_sim_time': use_sim_time}]))
    if twist_bridge:   # LoFactor -> TwistWithCovarianceStamped for an EKF (INTEGRATION 5.4)
        nodes.append(Node(package='stride_ros', executable='twist_bridge', name='stride_twist_bridge',
                          output='screen',
                          parameters=[{'frame_id': twist_frame, 'use_sim_time': use_sim_time,
                                       'output_topic': '/stride_lo/twist'}]))
    if rviz:
        try:   # lo_viz lives in stride_sim (no hard dependency: stride_sim depends on stride_ros)
            get_package_share_directory('stride_sim')
            nodes.append(Node(package='stride_sim', executable='lo_viz.py', name='lo_viz', output='log',
                              parameters=[{'use_sim_time': use_sim_time, 'gt_topic': gt_topic,
                                           'publish_base_tf': viz_base_tf}]))
        except PackageNotFoundError:
            pass
        nodes.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
                          arguments=['-d', os.path.join(share, 'rviz', 'stride_lo.rviz')],
                          parameters=[{'use_sim_time': use_sim_time}],
                          # software GL: 2 render threads, below STRIDE's priority (I37)
                          prefix='nice -n 10', additional_env={'LP_NUM_THREADS': '2'}))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='anymal_c'),
        DeclareLaunchArgument('sensor', default_value=''),
        DeclareLaunchArgument('compute', default_value=''),
        DeclareLaunchArgument('config', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('requests', default_value='false'),
        DeclareLaunchArgument('supervisor', default_value='true'),
        DeclareLaunchArgument('log_level', default_value='info'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('gt_topic', default_value=''),
        DeclareLaunchArgument('viz_base_tf', default_value='true'),
        DeclareLaunchArgument('deskewed', default_value='auto'),
        # crash respawn (robot). Demos / sims pass false: ros2 launch SIGINTs its nodes on
        # shutdown before it marks itself shutting down, and would respawn lo_node then.
        DeclareLaunchArgument('respawn', default_value='true'),
        DeclareLaunchArgument('lidar_only', default_value='false'),
        DeclareLaunchArgument('twist_bridge', default_value='false'),
        DeclareLaunchArgument('twist_frame', default_value='base_link'),
        OpaqueFunction(function=_setup),
    ])
