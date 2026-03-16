cmake_minimum_required(VERSION 3.0.2)
project(ros1_track)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  geometry_msgs
  std_msgs
)
find_package(OpenCV REQUIRED)
find_package(Threads REQUIRED)

catkin_package()

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

add_executable(robot_nexus
  src/robot_nexus.cpp
  src/web_comm.cpp
  src/android_comm.cpp
)
target_link_libraries(robot_nexus
  ${catkin_LIBRARIES}
  ${OpenCV_LIBS}
  Threads::Threads
)

add_executable(keyboard_cmd src/keyboard_cmd.cpp)
target_link_libraries(keyboard_cmd
  ${catkin_LIBRARIES}
)

install(TARGETS
  robot_nexus
  keyboard_cmd
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY
  launch
  web
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)