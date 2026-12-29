cmake_minimum_required(VERSION 3.0.2)
project(bucket_fill_vision)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  sensor_msgs
  geometry_msgs
  interfaces
)

catkin_python_setup()
# cv_bridge 由 Python 节点在图像话题模式下运行期使用，离线估计测试不依赖它。
catkin_package(CATKIN_DEPENDS rospy std_msgs sensor_msgs geometry_msgs interfaces)

catkin_install_python(PROGRAMS
  scripts/bucket_fill_vision_node.py
  scripts/calibrate_extrinsics.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test/test_geometry.py)
  catkin_add_nosetests(test/test_fill_ratio_estimator.py)
  catkin_add_nosetests(test/test_cycle_fusion.py)
endif()
