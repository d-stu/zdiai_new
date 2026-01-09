cmake_minimum_required(VERSION 3.0.2)
project(ais_projector)

# 1. 查找包 (必须包含 dynamic_reconfigure 和 zdiai_msgs)
find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  sensor_msgs
  cv_bridge
  dynamic_reconfigure
  image_transport
  zdiai_msgs
)


# 2. 生成动态调参头文件
generate_dynamic_reconfigure_options(
  cfg/CameraExtrinsic.cfg
)

# 3. 指定 Python 脚本安装
catkin_install_python(PROGRAMS
  scripts/ais_projection_node.py
  scripts/ais_click_calibration.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# 4. 指定包依赖
catkin_package(
  CATKIN_DEPENDS rospy dynamic_reconfigure zdiai_msgs
)