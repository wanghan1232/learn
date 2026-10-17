cmake_minimum_required(VERSION 3.8)
project(rm_navigation)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if(CMAKE_EXPORT_COMPILE_COMMANDS)
  set(CMAKE_EXPORT_COMPILE_COMMANDS ${CMAKE_EXPORT_COMPILE_COMMANDS})
endif()

# 查找依赖项。
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_library(path_sampler_core
  src/path_sampler.cpp
)

ament_auto_add_executable(fixed_path_sampler
  src/fixed_path_sampler_node.cpp
)
target_link_libraries(fixed_path_sampler path_sampler_core)

ament_auto_add_executable(teb_path_sampler
  src/teb_path_sampler_node.cpp
)

ament_auto_add_executable(odom_axis_mapper
  src/odom_axis_mapper_node.cpp
)

ament_auto_add_executable(robot_body_cloud_filter
  src/robot_body_cloud_filter_node.cpp
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # 以下设置跳过版权声明检查。
  # 为所有源文件补充版权和许可证声明后，可移除此设置。
  set(ament_cmake_copyright_FOUND TRUE)
  # 以下设置跳过 cpplint 检查。
  # 将此软件包纳入 Git 仓库并补充版权和许可证声明后，可移除此设置。
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_path_sampler test/test_path_sampler.cpp)
  target_link_libraries(test_path_sampler path_sampler_core)
endif()

ament_auto_package(
  USE_SCOPED_HEADER_INSTALL_DIR
  INSTALL_TO_SHARE
    params
    rviz
    launch
)
