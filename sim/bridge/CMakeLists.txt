cmake_minimum_required(VERSION 3.20)
# C is for the code rosidl generates for Step.srv.
project(mantis_bridge LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(event_camera_plugin REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(verilator REQUIRED HINTS $ENV{VERILATOR_ROOT} /usr/local/share/verilator)

rosidl_generate_interfaces(${PROJECT_NAME} "srv/Step.srv")
rosidl_get_typesupport_target(step_typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)

get_filename_component(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(RTL "${REPO_ROOT}/rtl")
set(RTL_SOURCES
  ${RTL}/common/mantis_pkg.sv ${RTL}/common/sync_fifo.sv ${RTL}/common/stream_reg.sv
  ${RTL}/event_fifo.sv ${RTL}/tick_sync.sv ${RTL}/pixel_age_map.sv ${RTL}/noise_filter.sv
  ${RTL}/ego_comp.sv ${RTL}/region_motion.sv ${RTL}/looming_detect.sv ${RTL}/control_fsm.sv
  ${RTL}/mantis_top.sv)

# Generated model in its own library, so our warning flags do not apply to it.
# Assertions stay on: a broken input contract stops the run instead of passing silently.
add_library(mantis_rtl STATIC)
set_target_properties(mantis_rtl PROPERTIES POSITION_INDEPENDENT_CODE ON)
verilate(mantis_rtl
  SOURCES ${RTL_SOURCES}
  TOP_MODULE mantis_top
  PREFIX Vmantis_top
  DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/vmantis_top
  VERILATOR_ARGS -O3 --assert --x-assign fast --x-initial fast -Wno-fatal)

set(WARNINGS -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Werror)

add_library(mantis_bridge_core STATIC
  src/sensor_model.cpp
  src/release_schedule.cpp
  src/rtl_model.cpp)
target_include_directories(mantis_bridge_core PUBLIC src)
target_include_directories(mantis_bridge_core SYSTEM PRIVATE
  ${CMAKE_CURRENT_BINARY_DIR}/vmantis_top ${VERILATOR_ROOT}/include ${VERILATOR_ROOT}/include/vltstd)
target_compile_options(mantis_bridge_core PRIVATE ${WARNINGS})
target_link_libraries(mantis_bridge_core PRIVATE mantis_rtl)

add_executable(bridge_node src/bridge_node.cpp)
target_compile_options(bridge_node PRIVATE ${WARNINGS})
target_link_libraries(bridge_node mantis_bridge_core mantis_rtl ${step_typesupport})
ament_target_dependencies(bridge_node rclcpp sensor_msgs event_camera_plugin)

install(TARGETS bridge_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_bridge_core test/test_sensor_model.cpp test/test_release_schedule.cpp
    test/test_rtl_model.cpp)
  target_compile_options(test_bridge_core PRIVATE ${WARNINGS})
  target_link_libraries(test_bridge_core mantis_bridge_core mantis_rtl)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
