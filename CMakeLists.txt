cmake_minimum_required(VERSION 3.8)
project(ik_walk)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(humanoid_interfaces REQUIRED)
find_package(dynamixel_hardware_msgs REQUIRED)

# for Lifecycle
find_package(rclcpp_lifecycle REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rcl_lifecycle REQUIRED)
find_package(rcutils REQUIRED)

include_directories(
  include/ik_walk
  include/
  ${humanoid_interfaces_INCLUDE_DIRS}
)

set(headers
  include/ik_walk/ik_walk.hpp
  include/ik_walk/imu_position_control.hpp
  include/ik_walk/kick_module.hpp
  include/ik_walk/pid_control_float.hpp
  include/ik_walk/solve_kinematics.hpp
  include/ik_walk/walk_pattern.hpp
  include/ik_walk/zmp_position_control.hpp
)

set(sources
  src/ik_walk.cpp
  src/imu_position_control.cpp
  src/kick_module.cpp
  src/pid_control_float.cpp
  src/solve_kinematics.cpp
  src/walk_pattern.cpp
  src/zmp_position_control.cpp
)
add_executable(ik_walk ${sources}) #${headers}

ament_target_dependencies(ik_walk
  rclcpp
  rclcpp_lifecycle
  std_msgs
  humanoid_interfaces
  dynamixel_hardware_msgs
)

install(TARGETS
  ik_walk
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  config  
  DESTINATION share/${PROJECT_NAME}
)

option(BUILD_PLACO_PREVIEW "Build the motor-free ROBIT preview" OFF)
if(BUILD_PLACO_PREVIEW)
  find_package(Eigen3 REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(rclpy REQUIRED)
  get_filename_component(description "${CMAKE_CURRENT_SOURCE_DIR}/../humanoid_upper_body_export_description" ABSOLUTE)
  set(ROBIT_DESCRIPTION "${description}" CACHE PATH "ROBIT description source directory")
  set(PLACO_SOURCE "" CACHE PATH "Placo v0.12.0 source tree")
  set(PLACO_VENV "${ROBIT_DESCRIPTION}/.venv-placo" CACHE PATH "Placo 0.12.0 wheel environment")
  execute_process(
    COMMAND ${CMAKE_COMMAND} -E env --unset=LD_LIBRARY_PATH --unset=PYTHONPATH
      "${PLACO_VENV}/bin/python" -c
      "from importlib.metadata import version; from pathlib import Path; import placo; assert version('placo') == '0.12.0'; print(Path(placo.__file__).resolve().parents[2] / 'liblibplaco.so')"
    OUTPUT_VARIABLE placo_library OUTPUT_STRIP_TRAILING_WHITESPACE RESULT_VARIABLE status)
  if(NOT status EQUAL 0 OR NOT EXISTS "${placo_library}" OR
     NOT EXISTS "${PLACO_SOURCE}/src/placo/humanoid/walk_tasks.h" OR
     NOT EXISTS "${ROBIT_DESCRIPTION}/urdf/humanoid_upper_body_export.urdf")
    message(FATAL_ERROR "Check PLACO_SOURCE (v0.12.0), PLACO_VENV and ROBIT_DESCRIPTION")
  endif()

  # Keep the wheel's tinyxml2 out of the Fast DDS process.
  add_executable(placo_compute preview/compute.cpp)
  target_compile_features(placo_compute PRIVATE cxx_std_17)
  target_compile_definitions(placo_compute PRIVATE NDEBUG)
  target_compile_options(placo_compute PRIVATE -O2)
  target_include_directories(placo_compute SYSTEM PRIVATE
    "${PLACO_SOURCE}/src" "${PLACO_SOURCE}/thirdparty/qpmad/include")
  target_link_libraries(placo_compute PRIVATE Eigen3::Eigen "${placo_library}")
  get_filename_component(placo_lib_dir "${placo_library}" DIRECTORY)
  set_target_properties(placo_compute PROPERTIES INSTALL_RPATH "${placo_lib_dir}")
  install(TARGETS placo_compute DESTINATION lib/${PROJECT_NAME}/internal)
  install(PROGRAMS preview/placo_ready_pose DESTINATION lib/${PROJECT_NAME})
  configure_file(preview/placo_preview.py.in placo_preview @ONLY)
  install(PROGRAMS "${CMAKE_CURRENT_BINARY_DIR}/placo_preview" DESTINATION lib/${PROJECT_NAME})
endif()

ament_package()
