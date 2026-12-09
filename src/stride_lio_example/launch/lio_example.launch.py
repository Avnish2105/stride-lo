# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The stride-lo authors
"""stride_lio_example's lio_node next to the STRIDE node: graph nodes every 100 ms on IMU stamps,
answered by STRIDE in request mode. Start STRIDE separately, e.g. on GrandTour:
  ros2 launch stride_ros stride_lo.launch.py robot:=default requests:=true \
      config:=src/stride_ros/config/anymal_d_grandtour.yaml use_sim_time:=true
  ros2 launch stride_lio_example lio_example.launch.py use_sim_time:=true use_legs:=false
Defaults below are the GrandTour Mid-360 settings selected on 25 tuning missions (DECISIONS I51):
Livox IMU only, weak accelerometer (acc_noise 3), STRIDE Sigma x 0.25 (its mean NEES is ~1.3, i.e. Sigma
~4x too large). Leg ablation as benchmarked: use_legs:=true acc_noise:=10.0 cov_scale:=1.0
(legs 0.2 m / 0.05 rad per node). The node's own defaults are the FAST-LIO-like ones."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    def arg(name, default):
        return DeclareLaunchArgument(name, default_value=default)

    def p(name, t=float):
        return ParameterValue(LaunchConfiguration(name), value_type=t)

    return LaunchDescription([
        arg('imu_topic', '/livox/imu'),
        arg('factor_topic', '/stride_lo/factor'),
        arg('request_topic', '/stride_lo/node_request'),
        arg('leg_topic', '/bridge/odom'),
        arg('imu_frame', 'livox_imu'),
        arg('base_frame', 'base'),
        arg('node_period', '0.1'),
        arg('imu_time_offset', '-0.0095'),
        arg('acc_noise', '3.0'),
        arg('cov_scale', '0.25'),
        arg('gyro_noise', '0.3162'),
        arg('use_legs', 'false'),
        arg('leg_sigma_trans', '0.2'),
        arg('leg_sigma_rot', '0.05'),
        arg('lag', '3.0'),
        arg('publish_graph_odom', 'false'),
        arg('use_sim_time', 'false'),
        Node(package='stride_lio_example', executable='lio_node', name='lio_example', output='screen',
             parameters=[{
                 'imu_topic': LaunchConfiguration('imu_topic'),
                 'factor_topic': LaunchConfiguration('factor_topic'),
                 'request_topic': LaunchConfiguration('request_topic'),
                 'leg_topic': LaunchConfiguration('leg_topic'),
                 'imu_frame': LaunchConfiguration('imu_frame'),
                 'base_frame': LaunchConfiguration('base_frame'),
                 'node_period': p('node_period'),
                 'imu_time_offset': p('imu_time_offset'),
                 'acc_noise': p('acc_noise'),
                 'cov_scale': p('cov_scale'),
                 'gyro_noise': p('gyro_noise'),
                 'use_legs': p('use_legs', bool),
                 'leg_sigma_trans': p('leg_sigma_trans'),
                 'leg_sigma_rot': p('leg_sigma_rot'),
                 'lag': p('lag'),
                 'publish_graph_odom': p('publish_graph_odom', bool),
                 'use_sim_time': p('use_sim_time', bool),
             }]),
    ])
