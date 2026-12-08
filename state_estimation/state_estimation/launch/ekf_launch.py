# Copyright 2018 Open Source Robotics Foundation, Inc.
# Copyright 2019 Samsung Research America
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""EKF (robot_localization) fusing wheel odometry and IMU into /early_fusion/odom.

Arguments:
  ekf_config  YAML file name in state_estimation/config (default ekf.yaml = real car;
              the AutoDRIVE simulator uses ekf_autodrive.yaml)
  publish_tf  'true'/'false' to override the file's publish_tf; '' keeps the file value.
              On the real car with SynPF the EKF must publish odom->base_link.
  frequency   Hz override; '' keeps the file value.
  use_sim_time
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
import launch_ros.actions


def _ekf_node(context):
    cfg = LaunchConfiguration('ekf_config').perform(context)
    path = cfg if os.path.isabs(cfg) else os.path.join(
        get_package_share_directory('state_estimation'), 'config', cfg)
    overrides = {}
    publish_tf = LaunchConfiguration('publish_tf').perform(context).strip().lower()
    if publish_tf:
        overrides['publish_tf'] = publish_tf in ('true', '1', 'yes')
    frequency = LaunchConfiguration('frequency').perform(context).strip()
    if frequency:
        overrides['frequency'] = float(frequency)
    sim_time = LaunchConfiguration('use_sim_time').perform(context).strip().lower()
    overrides['use_sim_time'] = sim_time in ('true', '1', 'yes')
    return [launch_ros.actions.Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[path, overrides],
        remappings=[('/odometry/filtered', '/early_fusion/odom')],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('ekf_config', default_value='ekf.yaml'),
        DeclareLaunchArgument('publish_tf', default_value=''),
        DeclareLaunchArgument('frequency', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=_ekf_node),
    ])
