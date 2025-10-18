from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution

from launch.actions import SetEnvironmentVariable, RegisterEventHandler
from launch.event_handlers import OnProcessExit

def generate_launch_description():
    area_graph_config = PathJoinSubstitution([
        FindPackageShare('area_graph_data_parser'),
        'config',
        'areaGraphRviz2.rviz'
    ])
    
    map_file = PathJoinSubstitution([
        FindPackageShare('area_graph_data_parser'),
        'data',
        'map1.yaml'
    ])

    return LaunchDescription([
        # 启动 RViz 节点
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz',
            output='screen',
            arguments=['-d', area_graph_config],
            parameters=[{'use_sim_time': False}]
        ),

        # 启动静态变换发布器 (AGmap to map)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='AGmap_map_bro',
            arguments=['80', '-30', '0', '0', '0', '0', '1', 'map', 'AGmap']
        ),

        # 启动静态变换发布器 (world to map)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='world_map',
            arguments=['0', '0', '0', '0', '0', '0', '1', 'world', 'map']
        ),

        # 启动数据处理节点
        Node(
            package='area_graph_data_parser',
            executable='data_process',
            name='data_process',
            output='screen'
        ),

        # 启动地图服务器节点
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server1',
            output='screen',
            parameters=[{'yaml_filename': map_file}]
        )
        
        # Node(
        #     package='lifecycle_manager',
        #     executable='lifecycle_manager',
        #     name='lifecycle_manager_map',
        #     output='screen',
        #     parameters=[{
        #         'use_sim_time': False,
        #         'autostart': True,
        #         'node_names': ['map_server1']
        #     }]
        # )
        # RegisterEventHandler(
        #     OnProcessExit(
        #         target_action=Node(
        #             package='nav2_map_server',
        #             executable='map_server',
        #             name='map_server1',
        #             parameters=[{'yaml_filename': map_file}],
        #             lifecycle=True
        #         ),
        #         on_exit=[
        #             Node(
        #                 package='lifecycle_manager',
        #                 executable='lifecycle_manager',
        #                 name='lifecycle_manager_map',
        #                 output='screen',
        #                 parameters=[{
        #                     'use_sim_time': False,
        #                     'autostart': True,
        #                     'node_names': ['map_server1']
        #                 }]
        #             )
        #         ]
        #     )
        #)
    ])
