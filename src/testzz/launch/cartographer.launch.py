import os
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import PathJoinSubstitution

def generate_launch_description():
    # 定位到功能包的地址
    pkg_share = FindPackageShare(package='testzz').find('testzz')
    # 加入hunter的官方urdf
    hunter_se_description_path = FindPackageShare(package='hunter_se_description').find('hunter_se_description')
    
    pointcloud_to_laserscan_dir = get_package_share_directory('pointcloud_to_laserscan')
    rviz_config =  get_package_share_directory('testzz')
    rviz_config_dir = os.path.join(rviz_config,'config','rviz.rviz')
    
    # 定位到URDF文件的路径
    urdf_file_path = PathJoinSubstitution([hunter_se_description_path, 'urdf', 'hunter_se_description.urdf'])
    
       # 读取URDF文件内容
    with open(os.path.join(hunter_se_description_path, 'urdf', 'hunter_se_description.urdf'), 'r') as urdf_file:
        robot_description_content = urdf_file.read()
    
    
    #=====================运行节点需要的配置=======================================================================
    # 是否使用仿真时间，我们用gazebo，这里设置成true
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    # 地图的分辨率
    resolution = LaunchConfiguration('resolution', default='0.05')
    # 地图的发布周期
    publish_period_sec = LaunchConfiguration('publish_period_sec', default='1.0')
    # 配置文件夹路径
    configuration_directory = LaunchConfiguration('configuration_directory',default= os.path.join(pkg_share, 'config') )
    # 配置文件
    configuration_basename = LaunchConfiguration('configuration_basename', default='zzbot_2d.lua')

    
    #=====================声明三个节点，cartographer/occupancy_grid_node/rviz_node=================================
    cartographer_node = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['-configuration_directory', configuration_directory,
                   '-configuration_basename', configuration_basename])

    # 假定发布雷达与小车baselink的tf关系（为了不改变原始小车的urdf）
    # Jiajie修改：x轴与前轮x轴偏差一致:0.34058读自urdf
                #z轴高出baselink=0.5-0.1535=0.3465
                # 解释：雷达高出前轮joint 0.5m，前轮joint低于baselink 0.1535m读自urdf
    tf_node = Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_transform_publisher',
            arguments=[
                '--x', '0.34058', '--y', '0', '--z', '0.3465',
                '--qx', '0', '--qy', '0', '--qz', '0.70710678', '--qw', '0.70710678',
                '--frame-id', 'base_link', '--child-frame-id', 'hesai_lidar'
            ]
        )

    pointcloud_to_laserscan_launch = Node(
        package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
        remappings=[('cloud_in', ['/lidar_points']),
                    ('scan', ['/scan'])],
        parameters=[{
            'target_frame': 'hesai_lidar',
            'transform_tolerance': 0.01,
            'min_height': -0.1, #6.06 Jiajie:-0.2->-0.1
            'max_height': 0.5,  #6.06 Jiajie:1.0->0.5
            'angle_min': -3.1416,  # -M_PI/2
            'angle_max': 3.1416,  # M_PI/2
            'angle_increment': 0.005,  # M_PI/360.0 （0.0087）
            'scan_time': 0.03333, # 0.3333 # 与激光雷达的实际频率有关
            'range_min': 0.2,  # 过滤掉无用的近处数据 #6.06 Jiajie:0.45->0.2
            'range_max': 10.0,   # 过滤掉无用的远处数据              4.0->10.0
            'use_inf': True,
            'inf_epsilon': 1.0
        }],
        name='pointcloud_to_laserscan'
    )


    occupancy_grid_node = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        name='cartographer_occupancy_grid_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['-resolution', resolution, '-publish_period_sec', publish_period_sec])

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_dir],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen')

    hesai_node = Node(namespace='hesai_ros_driver', package='hesai_ros_driver', executable='hesai_ros_driver_node', output='screen')

    # 用于发布urdf机器人模型
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_content}]
    )

    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen'
    )
    #===============================================定义启动文件========================================================
    ld = LaunchDescription()
    ld.add_action(hesai_node)
    ld.add_action(rviz_node)
    ld.add_action(tf_node)
    ld.add_action(robot_state_publisher_node)
    ld.add_action(joint_state_publisher_node)
    ld.add_action(pointcloud_to_laserscan_launch)
    ld.add_action(cartographer_node)
    ld.add_action(occupancy_grid_node)



    return ld