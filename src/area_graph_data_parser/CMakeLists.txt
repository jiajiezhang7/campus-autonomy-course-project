cmake_minimum_required(VERSION 3.5)
project(area_graph_data_parser)

# 添加编译选项
add_compile_options(-Wall -Wextra)

# 设置编译类型和编译选项
set(CMAKE_BUILD_TYPE Debug)
set(CMAKE_CXX_FLAGS_DEBUG "$ENV{CXXFLAGS} -Wall -g -ggdb")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# 查找需要的包
find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(tf2 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(grid_map REQUIRED)
find_package(grid_map_core REQUIRED)
find_package(grid_map_msgs REQUIRED)
find_package(grid_map_cv REQUIRED)
find_package(grid_map_sdf REQUIRED)
find_package(grid_map_ros REQUIRED)

find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(rosidl_default_runtime REQUIRED)

find_package(rosidl_default_generators REQUIRED)
find_package(type_description_interfaces REQUIRED)
find_package(rosidl_dynamic_typesupport REQUIRED) # 添加这一行
find_package(rcl_interfaces REQUIRED) # 添加这一行

# grid_map_package()
# set(dependencies
#   grid_map_core
#   grid_map_msgs
#   grid_map_ros
#   rclcpp
# )


# 添加消息文件
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/AreaIndex.msg"
  "msg/AGindex.msg"
  DEPENDENCIES std_msgs geometry_msgs
)

# 将生成的消息添加到项目中
ament_export_dependencies(rosidl_default_runtime)


# 包含目录
include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${rclcpp_INCLUDE_DIRS}
  ${tf2_INCLUDE_DIRS}
  ${tf2_eigen_INCLUDE_DIRS}

  ${grid_map_INCLUDE_DIRS}
  ${grid_map_core_INCLUDE_DIRS}
  ${grid_map_msgs_INCLUDE_DIRS}
  ${grid_map_cv_INCLUDE_DIRS}
  ${grid_map_sdf_INCLUDE_DIRS}
  ${grid_map_ros_INCLUDE_DIRS}
  ${sensor_msgs_INCLUDE_DIRS}
  ${nav_msgs_INCLUDE_DIRS}
  ${std_msgs_INCLUDE_DIRS}
  ${geometry_msgs_INCLUDE_DIRS}
  ${cv_bridge_INCLUDE_DIRS}
  ${rosbag2_cpp_INCLUDE_DIRS}
  ${visualization_msgs_INCLUDE_DIRS}
  ${pcl_conversions_INCLUDE_DIRS}
  ${type_description_interfaces_INCLUDE_DIRS}
  ${rosidl_dynamic_typesupport_INCLUDE_DIRS} # 添加这一行
  /opt/ros/iron/include/rosidl_dynamic_typesupport # 添加这一行
  ${rcl_interfaces_INCLUDE_DIRS} # 添加这一行
  ${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp
)

# 添加库
add_library(${PROJECT_NAME}_lib
  src/node.cpp
  src/area.cpp
  src/astarcal.cpp
  src/path_graph.cpp
  tinyxml2/tinyxml2.cpp
)

# 添加可执行文件并链接库
add_executable(data_process src/data_load_save.cpp)

ament_target_dependencies(data_process 
  rclcpp
  tf2
  tf2_eigen
  grid_map
  grid_map_core
  grid_map_msgs
  grid_map_cv
  grid_map_sdf
  grid_map_ros
  sensor_msgs
  nav_msgs
  std_msgs
  geometry_msgs
  cv_bridge
  rosbag2_cpp
  visualization_msgs
  pcl_conversions
  Eigen3
  OpenCV
  type_description_interfaces
  rosidl_dynamic_typesupport # 添加这一行
  rcl_interfaces # 添加这一行
  rosidl_generator_cpp
  rosidl_default_runtime

)

# zyq 注意点:在同一个包中使用自定义消息在CMakeLists.txt中必须添加如下代码段,不然找不的自定义消息的头文件
rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} "rosidl_typesupport_cpp")

target_link_libraries(data_process ${PROJECT_NAME}_lib ${OpenCV_LIBS} "${cpp_typesupport_target}" ${grid_map_LIBRARIES})


# # zyq 注意点:在同一个包中使用自定义消息在CMakeLists.txt中必须添加如下代码段,不然找不的自定义消息的头文件
# rosidl_target_interfaces(data_process
#   ${PROJECT_NAME} "rosidl_typesupport_cpp")

# 安装目标
install(TARGETS data_process
  DESTINATION lib/${PROJECT_NAME}
)

# 安装库文件
install(TARGETS ${PROJECT_NAME}_lib
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include/
)

install(DIRECTORY launch config data
	    DESTINATION share/${PROJECT_NAME})



ament_package()