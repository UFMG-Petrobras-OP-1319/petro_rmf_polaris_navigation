"""Closed-loop obstacle-avoidance simulation of the Scout Polaris stack.

Runs the real closest_obstacle_detector, vector_field_controller and
follower_control with the Scout hardware profile (scout_params.yaml with its
``hardware`` overrides) against scripts/avoidance_sim.py, which plays the robot:
it integrates cmd_vel, publishes TF map -> base_link, a ray-cast scan, the
reference path and the body's clearance.

    ros2 launch polaris_control avoidance_sim.launch.py world:=course rviz:=true

Worlds: pillar, box, door, corridor_blocked, course. Watch
/navigation_status (FOLLOWING, AVOIDING, BLOCKED, GOAL_REACHED) and
/sim/clearance (body gap, negative on contact).
"""
import os

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _hardware_profile(config, section):
    values = dict(config[section]['ros__parameters'])
    hardware = values.pop('hardware', {}) or {}
    values.update(hardware)
    # Nested sections (picture_taker cameras) are not used here.
    return {k: v for k, v in values.items() if not isinstance(v, dict)}


def _setup(context, *_args, **_kwargs):
    share = FindPackageShare('polaris_control').perform(context)
    with open(os.path.join(share, 'config', 'scout_params.yaml'), encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    frames = {'map': 'map', 'base': 'base_link'}

    controller = _hardware_profile(config, 'controller')
    controller.update({
        'pose_topic_type': 'TFMessage', 'pose_topic_name': '/tf',
        'tf_reference_frame': frames['map'], 'tf_robot_pose': frames['base'],
        'require_obstacle_data': True,
    })
    blocked_timeout = LaunchConfiguration('blocked_timeout').perform(context)
    if blocked_timeout:
        controller['blocked_timeout'] = float(blocked_timeout)

    follower = _hardware_profile(config, 'follower_control')
    follower.update({
        'pose_topic_type': 'TFMessage', 'pose_topic': '/tf',
        'tf_inertial_link': frames['map'], 'tf_robot_pose': frames['base'],
    })

    nodes = [
        Node(package='polaris_control', executable='avoidance_sim.py', name='avoidance_sim',
             output='screen', parameters=[{
                 'world': LaunchConfiguration('world').perform(context),
                 'scan_noise': float(LaunchConfiguration('scan_noise').perform(context)),
                 'parent_frame': frames['map'], 'child_frame': frames['base'],
             }]),
        Node(package='polaris_control', executable='closest_obstacle_detector',
             name='closest_obstacle_detector', output='screen',
             parameters=[os.path.join(share, 'config', 'closest_obstacle_detector_params.yaml'), {
                 'input_topic': 'scan', 'output_topic': 'closest_obstacle',
                 'points_topic': 'obstacle_points',
                 'laser_frame': frames['base'], 'world_frame': frames['map'],
             }]),
        Node(package='polaris_control', executable='vector_field_controller', name='controller',
             output='screen', parameters=[controller]),
        Node(package='polaris_control', executable='follower_control.py', name='follower_control',
             output='screen', parameters=[follower]),
    ]
    if LaunchConfiguration('rviz').perform(context).lower() == 'true':
        nodes.append(Node(package='rviz2', executable='rviz2', name='rviz',
                          arguments=['-f', frames['map']]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='course',
                              description='pillar, box, door, corridor_blocked or course'),
        DeclareLaunchArgument('scan_noise', default_value='0.0',
                              description='Scan range noise (m, standard deviation).'),
        DeclareLaunchArgument('blocked_timeout', default_value='',
                              description='Override the controller blocked_timeout (s).'),
        DeclareLaunchArgument('rviz', default_value='false'),
        OpaqueFunction(function=_setup),
    ])
