# 6.17 Jiajie Smac trying ...
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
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
    use_sim_time = LaunchConfiguration('use_sim_time', default='false') 
    map_yaml_path = LaunchConfiguration('map',default=os.path.join(fishbot_navigation2_dir,'maps','ele_new_map.yaml'))
    nav2_param_path = LaunchConfiguration('params_file',default=os.path.join(fishbot_navigation2_dir,'param','myrobot_nav2.yaml'))
    rviz_config_dir = os.path.join(rviz_config,'config','nav2.rviz')

    #=============================3.声明启动launch文件，传入：地图路径、是否使用仿真时间以及nav2参数文件==============
    

    # 在这里伪造了map->odom的tf关系发布
    tf_node2 = Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_transform_publisher_map2odom',
            arguments=[
                '--x', '0', '--y', '0', '--z', '0',
                '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
                '--frame-id', 'map', '--child-frame-id', 'odom'
            ]
        )

    nav2_bringup_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource([nav2_bringup_dir,'/launch','/bringup_launch.py']),
            launch_arguments={
                'map': map_yaml_path,
                'use_sim_time': 'False',
                'params_file': nav2_param_path}.items(),
        )
    
    # print("asdasdad",map_yaml_path.describe)
    
    # Introducing 5-second delay between rviz and nav2_bringup
    delayed_nav2_bringup = TimerAction(
        period=5.0,
        actions=[nav2_bringup_launch]
    )

    rviz_node =  Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config_dir],
            output='screen')
    

    return LaunchDescription([
        tf_node2, 
        rviz_node, 
        nav2_bringup_launch
    ])
