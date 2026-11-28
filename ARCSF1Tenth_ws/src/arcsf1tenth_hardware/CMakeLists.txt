cmake_minimum_required(VERSION 3.5)
project(arcsf1tenth_hardware)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)

ament_python_install_package(${PROJECT_NAME})

# RPLidar C1 driver (Slamtec SDK in rplidar/sdk, node in rplidar/rplidar_node.cpp)
set(RPLIDAR_SDK_PATH "${PROJECT_SOURCE_DIR}/rplidar/sdk")
file(GLOB RPLIDAR_SDK_SRC
  "${RPLIDAR_SDK_PATH}/src/arch/linux/*.cpp"
  "${RPLIDAR_SDK_PATH}/src/dataunpacker/*.cpp"
  "${RPLIDAR_SDK_PATH}/src/dataunpacker/unpacker/*.cpp"
  "${RPLIDAR_SDK_PATH}/src/hal/*.cpp"
  "${RPLIDAR_SDK_PATH}/src/*.cpp"
)
add_executable(rplidar_node rplidar/rplidar_node.cpp ${RPLIDAR_SDK_SRC})
target_include_directories(rplidar_node PRIVATE ${RPLIDAR_SDK_PATH}/include ${RPLIDAR_SDK_PATH}/src)
ament_target_dependencies(rplidar_node rclcpp sensor_msgs std_srvs)
install(TARGETS rplidar_node RUNTIME DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS
  scripts/steering_bridge.py
  scripts/vesc_node.py
  scripts/vesc_bridge.py
  scripts/vesc_wheel_odometry.py
  scripts/bno055_usb_stick_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
