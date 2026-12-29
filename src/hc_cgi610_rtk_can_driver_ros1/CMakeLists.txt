# ============================================================================
# hc_cgi610_rtk_can_driver_ros1 —— ROS1 独立部署功能包（自包含，无外部core依赖）
# 组成：blackboard + rtk_business + rtk_socketcan_adaptor + rtk_ros1_pub_adaptor +
#       rtk_ros1_sub_adaptor + main.cpp
# 可执行节点：rtk_can_driver_node
# ============================================================================
cmake_minimum_required(VERSION 3.0.2)
project(hc_cgi610_rtk_can_driver_ros1)

add_compile_options(-std=c++17 -Wall -Wextra)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  interfaces
)

find_package(yaml-cpp REQUIRED)

catkin_package(
  CATKIN_DEPENDS roscpp std_msgs interfaces
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

# ========== core库：业务层 + SocketCAN输入适配层（无ROS依赖，可被测试链接） ==========
add_library(hc_cgi610_rtk_can_driver_ros1_core
  src/rtk_business.cpp
  src/rtk_socketcan_adaptor.cpp
)
target_link_libraries(hc_cgi610_rtk_can_driver_ros1_core yaml-cpp)

# ========== adaptor库（pub+sub，供节点与测试共同链接） ==========
add_library(hc_cgi610_rtk_can_driver_ros1_adaptor
  src/rtk_ros1_pub_adaptor.cpp
  src/rtk_ros1_sub_adaptor.cpp
)
add_dependencies(hc_cgi610_rtk_can_driver_ros1_adaptor ${catkin_EXPORTED_TARGETS})
target_link_libraries(hc_cgi610_rtk_can_driver_ros1_adaptor
  hc_cgi610_rtk_can_driver_ros1_core
  ${catkin_LIBRARIES}
)

# ========== 可执行节点 rtk_can_driver_node ==========
add_executable(rtk_can_driver_node
  src/main.cpp
)
add_dependencies(rtk_can_driver_node ${catkin_EXPORTED_TARGETS})
target_link_libraries(rtk_can_driver_node
  hc_cgi610_rtk_can_driver_ros1_core
  hc_cgi610_rtk_can_driver_ros1_adaptor
  ${catkin_LIBRARIES}
  yaml-cpp
)

install(TARGETS rtk_can_driver_node hc_cgi610_rtk_can_driver_ros1_core hc_cgi610_rtk_can_driver_ros1_adaptor
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)
install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)

# ========== 单元测试（catkin_add_gtest 需显式链接 gtest_main） ==========
if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_blackboard test/test_blackboard.cpp)
  target_link_libraries(test_blackboard hc_cgi610_rtk_can_driver_ros1_core gtest_main)

  catkin_add_gtest(test_rtk_business test/test_rtk_business.cpp)
  target_link_libraries(test_rtk_business hc_cgi610_rtk_can_driver_ros1_core yaml-cpp gtest_main)

  catkin_add_gtest(test_rtk_socketcan_adaptor test/test_rtk_socketcan_adaptor.cpp)
  target_link_libraries(test_rtk_socketcan_adaptor hc_cgi610_rtk_can_driver_ros1_core gtest_main)

  catkin_add_gtest(test_rtk_ros1_pub_adaptor test/test_rtk_ros1_pub_adaptor.cpp)
  add_dependencies(test_rtk_ros1_pub_adaptor ${catkin_EXPORTED_TARGETS})
  target_link_libraries(test_rtk_ros1_pub_adaptor hc_cgi610_rtk_can_driver_ros1_adaptor ${catkin_LIBRARIES} gtest_main)

  catkin_add_gtest(test_rtk_ros1_sub_adaptor test/test_rtk_ros1_sub_adaptor.cpp)
  add_dependencies(test_rtk_ros1_sub_adaptor ${catkin_EXPORTED_TARGETS})
  target_link_libraries(test_rtk_ros1_sub_adaptor hc_cgi610_rtk_can_driver_ros1_adaptor ${catkin_LIBRARIES} gtest_main)
endif()
