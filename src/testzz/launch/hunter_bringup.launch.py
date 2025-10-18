# Jiajie 6.22 用于run.sh的启动，使得run.sh可以打开小车底盘，雷达、小车urdf，pc2laserscan,rviz

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    rviz_config = get_package_share_directory('testzz')
    rviz_config_dir = os.path.join(rviz_config, 'config', 'rviz.rviz')
    
    # 包含启动hunter_base功能包的launch文件
    hunter_base_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('hunter_base'), 'launch', 'hunter_basezz.launch.py')
        )
    )

    # 包含启动hunter_se_description功能包的launch文件
    hunter_se_description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('hunter_se_description'), 'launch', 'display.launch.py')
        )
    )

    # 启动hesai雷达节点
    hesai_launch = Node(
        namespace='hesai_ros_driver', 
        package='hesai_ros_driver', 
        executable='hesai_ros_driver_node', 
        output='log',
        arguments=['--ros-args', '--log-level', 'warn']
    )



    # 启动robot_localization节点，用于ekf，更准确的odom->base_link的发布
    robot_localizaiton_launch = Node(
        package='robot_localization', 
        executable='ekf_node',
        name='ekf_filter_node', 
        output='screen',
        parameters=[os.path.join(get_package_share_directory("robot_localization"), 'params', 'ekf.yaml')]
    )


    # 启动pointcloud2laserscan功能包
    pointcloud_to_laserscan_launch = Node(
        package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
        remappings=[('cloud_in', ['/lidar_points']),
                    ('scan', ['/scan'])],
        parameters=[{
            'target_frame': 'hesai_lidar',
            'transform_tolerance': 0.01,
            'min_height': -0.2,
            'max_height': 0.5,
            'angle_min': -3.1416,  # -M_PI/2
            'angle_max': 3.1416,  # M_PI/2
            'angle_increment': 0.0174, #0.0174,  # M_PI/360.0 #Latest:0.0087
            'scan_time': 0.1, #Latest: 0.3333
            'range_min': 0.45,
            'range_max': 4.0,
            'use_inf': True,
            'inf_epsilon': 1.0
        }],
        name='pointcloud_to_laserscan'
    )

    # 静态tf发布
    tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_transform_publisher_baselink2hesai',
        arguments=[
            '--x', '0.34058', '--y', '0', '--z', '0.3465',
            '--qx', '0', '--qy', '0', '--qz', '0.70710678', '--qw', '0.70710678',
            '--frame-id', 'base_link', '--child-frame-id', 'hesai_lidar'
        ]
    )
    
    # 启动RViz2
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_dir],
        output='screen'
    )
    
    return LaunchDescription([
        hunter_base_launch,
        hunter_se_description_launch,
        hesai_launch,
        tf_node,
        pointcloud_to_laserscan_launch,
        robot_localizaiton_launch,
        # rviz_node,
    ])
