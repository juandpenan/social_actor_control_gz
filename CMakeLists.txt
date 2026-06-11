cmake_minimum_required(VERSION 3.8)
project(social_actor_control_gz)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_gtest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_package(PkgConfig REQUIRED)
find_package(rclcpp REQUIRED)
find_package(social_actor_control_interfaces REQUIRED)

pkg_check_modules(GZ_SIM REQUIRED gz-sim8)
pkg_check_modules(GZ_PLUGIN REQUIRED gz-plugin2)
pkg_check_modules(GZ_TRANSPORT REQUIRED gz-transport13)
pkg_check_modules(GZ_MSGS REQUIRED gz-msgs10)
pkg_check_modules(GZ_MATH REQUIRED gz-math7)
pkg_check_modules(SDFORMAT REQUIRED sdformat14)

set(GZ_INCLUDE_DIRS
  ${GZ_SIM_INCLUDE_DIRS}
  ${GZ_PLUGIN_INCLUDE_DIRS}
  ${GZ_TRANSPORT_INCLUDE_DIRS}
  ${GZ_MSGS_INCLUDE_DIRS}
  ${GZ_MATH_INCLUDE_DIRS}
  ${SDFORMAT_INCLUDE_DIRS}
)
set(GZ_LIBRARY_DIRS
  ${GZ_SIM_LIBRARY_DIRS}
  ${GZ_PLUGIN_LIBRARY_DIRS}
  ${GZ_TRANSPORT_LIBRARY_DIRS}
  ${GZ_MSGS_LIBRARY_DIRS}
  ${GZ_MATH_LIBRARY_DIRS}
  ${SDFORMAT_LIBRARY_DIRS}
)
set(GZ_LIBRARIES
  ${GZ_SIM_LIBRARIES}
  ${GZ_PLUGIN_LIBRARIES}
  ${GZ_TRANSPORT_LIBRARIES}
  ${GZ_MSGS_LIBRARIES}
  ${GZ_MATH_LIBRARIES}
  ${SDFORMAT_LIBRARIES}
)

add_library(actor_trajectory src/actor_trajectory.cpp)
target_include_directories(actor_trajectory
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${GZ_INCLUDE_DIRS}
)
target_link_directories(actor_trajectory PUBLIC ${GZ_LIBRARY_DIRS})
target_link_libraries(actor_trajectory PUBLIC ${GZ_LIBRARIES})

add_library(actor_command src/actor_command.cpp)
target_include_directories(actor_command
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

add_library(social_actor_control_system SHARED
  src/actor_control_system.cpp
)
target_include_directories(social_actor_control_system
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${GZ_INCLUDE_DIRS}
)
target_link_directories(social_actor_control_system PUBLIC ${GZ_LIBRARY_DIRS})
target_link_libraries(social_actor_control_system
  PUBLIC
    actor_command
    actor_trajectory
    ${GZ_LIBRARIES}
)

# ROS 2 bridge node
add_executable(actor_control_bridge_node
  src/actor_control_bridge_node.cpp
)
target_include_directories(actor_control_bridge_node
  PRIVATE
    ${GZ_TRANSPORT_INCLUDE_DIRS}
    ${GZ_MSGS_INCLUDE_DIRS}
)
target_link_directories(actor_control_bridge_node PRIVATE ${GZ_LIBRARY_DIRS})
target_link_libraries(actor_control_bridge_node
    ${GZ_TRANSPORT_LIBRARIES}
    ${GZ_MSGS_LIBRARIES}
)
ament_target_dependencies(actor_control_bridge_node
  rclcpp
  social_actor_control_interfaces
)

install(
  TARGETS actor_command actor_trajectory social_actor_control_system
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(
  TARGETS actor_control_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch worlds DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")

if(BUILD_TESTING)
  ament_add_gtest(test_actor_trajectory test/test_actor_trajectory.cpp)
  target_link_libraries(test_actor_trajectory actor_trajectory)

  ament_add_gtest(test_actor_command test/test_actor_command.cpp)
  target_link_libraries(test_actor_command actor_command)

  add_test(
    NAME test_actor_motion_smoke
    COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/test/test_actor_motion_smoke.py
      --world ${CMAKE_CURRENT_SOURCE_DIR}/worlds/actor_control_demo.sdf
      --plugin-path $<TARGET_FILE_DIR:social_actor_control_system>
  )
  set_tests_properties(test_actor_motion_smoke PROPERTIES TIMEOUT 45)
endif()

ament_export_include_directories(include)
ament_export_libraries(actor_command actor_trajectory social_actor_control_system)
ament_package()
