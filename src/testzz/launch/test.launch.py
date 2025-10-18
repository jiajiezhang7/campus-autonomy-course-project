import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
# import launch_ros.actions


def generate_launch_description():
    #=============================1.定位到包的地址=============================================================
    fishbot_navigation2_dir = get_package_share_directory('testzz')
    rviz_config =  get_package_share_directory('testzz')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    hesai_dir = get_package_share_directory('hesai_ros_driver')
    pointcloud_to_laserscan_dir = get_package_share_directory('pointcloud_to_laserscan')
    
    #=============================2.声明参数，获取配置文件路径===================================================
    # use_sim_time 这里要设置成true,因为gazebo是仿真环境，其时间是通过/clock话题获取，而不是系统时间
    use_sim_time = LaunchConfiguration('use_sim_time', default='true') 
    map_yaml_path = LaunchConfiguration('map',default=os.path.join(fishbot_navigation2_dir,'maps','ele.yaml'))
    nav2_param_path = LaunchConfiguration('params_file',default=os.path.join(fishbot_navigation2_dir,'param','myrobot_nav2.yaml'))
    rviz_config_dir = os.path.join(rviz_config,'config','rviz.rviz')

    #=============================3.声明启动launch文件，传入：地图路径、是否使用仿真时间以及nav2参数文件==============
    
    # hesai_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource([hesai_dir,'/launch','/start.py'])
    # )
    hesai_launch = Node(namespace='hesai_ros_driver', package='hesai_ros_driver', executable='hesai_ros_driver_node', output='screen')

    tf_node = Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_transform_publisher',
            arguments=[
                '--x', '0', '--y', '0', '--z', '0',
                '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
                '--frame-id', 'base_link', '--child-frame-id', 'hesai_lidar'
            ]
        )
    
    tf_node2 = Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_transform_publisher',
            arguments=[
                '--x', '0', '--y', '0', '--z', '0',
                '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
                '--frame-id', 'map', '--child-frame-id', 'odom'
            ]
        )
    # pointcloud_to_laserscan_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource([pointcloud_to_laserscan_dir,'/launch','/sample_pointcloud_to_laserscan_launch.py'])
    # )
    pointcloud_to_laserscan_launch = Node(
            package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
            remappings=[('cloud_in', ['/lidar_points']),
                        ('scan', ['/scan'])],
            parameters=[{
                'target_frame': 'hesai_lidar',
                'transform_tolerance': 0.01,
                'min_height': -0.2,
                'max_height': 1.0,
                'angle_min': -3.1416,  # -M_PI/2
                'angle_max': 3.1416,  # M_PI/2
                'angle_increment': 0.0087,  # M_PI/360.0
                'scan_time': 0.3333,
                'range_min': 0.45,
                'range_max': 4.0,
                'use_inf': True,
                'inf_epsilon': 1.0
            }],
            name='pointcloud_to_laserscan'
        )
    
    # tf_node = Node(namespace='transform_publisher', package='transform_publisher', executable='transform_publisher', output='screen')
    
    # tf_node = Node(
    #         package='tf2_ros',
    #         executable='static_transform_publisher',
    #         name='static_transform_publisher',
    #         arguments=[
    #             '--x', '0', '--y', '0', '--z', '0',
    #             '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
    #             '--frame-id', 'base_link', '--child-frame-id', 'hesai_lidar'
    #         ]
    #     )
    

    # ### pointcloud_to_laserscan
    # pointcloud_to_laserscan_launch = launch_ros.actions.Node(
    #     package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
    #     remappings=[('cloud_in', ['/lidar_points']),
    #                 ('scan', ['/scan'])],
    #     parameters=[{
    #         'target_frame': 'hesai_lidar',
    #         'transform_tolerance': 0.01,
    #         'min_height': 0.0,
    #         'max_height': 5.0,
    #         # 'angle_min': -1.5708,  # -M_PI/2
    #         # 'angle_max': 1.5708,  # M_PI/2
    #         'angle_min': -3.1416,  # -M_PI/2
    #         'angle_max': 3.1416,  # M_PI/2
    #         'angle_increment': 0.0087,  # M_PI/360.0
    #         'scan_time': 0.3333,
    #         'range_min': 0.45,
    #         'range_max': 30.0,
    #         'use_inf': True,
    #         'inf_epsilon': 1.0
    #     }],
    #     name='pointcloud_to_laserscan',
    #     ),


    nav2_bringup_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource([nav2_bringup_dir,'/launch','/bringup_launch.py']),
            launch_arguments={
                'map': map_yaml_path,
                'use_sim_time': 'False',
                'params_file': nav2_param_path}.items(),
        )
    
    # print("asdasdad",map_yaml_path.describe)
    

    rviz_node =  Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config_dir],
            output='screen')
    
    return LaunchDescription([hesai_launch, tf_node, pointcloud_to_laserscan_launch, tf_node2, rviz_node, nav2_bringup_launch])