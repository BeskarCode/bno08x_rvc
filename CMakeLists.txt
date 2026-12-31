cmake_minimum_required(VERSION 3.8)
project(bno08x_rvc)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(Threads REQUIRED)

# the frame parser and the maths, without ROS
add_library(rvc STATIC src/rvc.cpp)
target_include_directories(rvc PUBLIC include)

add_executable(bno08x_rvc_node src/bno08x_rvc_node.cpp src/serial_reader.cpp)
target_link_libraries(bno08x_rvc_node rvc rclcpp::rclcpp ${sensor_msgs_TARGETS} ${std_srvs_TARGETS} Threads::Threads)

install(TARGETS bno08x_rvc_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_rvc test/test_rvc.cpp)
  target_link_libraries(test_rvc rvc)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_node test/test_node.py TIMEOUT 60
    ENV BNO08X_RVC_NODE=$<TARGET_FILE:bno08x_rvc_node>)
endif()

ament_package()
