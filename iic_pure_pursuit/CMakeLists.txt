cmake_minimum_required(VERSION 3.8)
project(iic_pure_pursuit)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
  add_compile_options(-Wno-unused-parameter)
  add_compile_options(-Wno-sign-compare)
endif()

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)

find_package(nav2_common REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(tf2 REQUIRED)
find_package(var_predictor_interfaces REQUIRED)
find_package(nav2_iic_interfaces REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(casadi REQUIRED)

nav2_package()

set(CMAKE_MODULE_PATH "${CMAKE_MODULE_PATH};${CMAKE_CURRENT_SOURCE_DIR}/../casadi/cmake")

# Include "include" directory for header files
include_directories(include)

#include casadi
# message(${CMAKE_CURRENT_BINARY_DIR})
# #set(${BINARY_DIR} ${CMAKE_CURRENT_BINARY_DIR}/../casadi)
# add_subdirectory(${LIBNAME_DIR} ${CMAKE_CURRENT_BINARY_DIR}/casadi)
# list(APPEND ${lib_name}_INCLUDES ${LIBNAME_DIR}/include)

include_directories(${LIBNAME_DIR})

add_library(iic_pure_pursuit SHARED)
target_sources(iic_pure_pursuit PRIVATE
            src/pure_pursuit_iic.cpp)

# prevent pluginlib from using boost
target_compile_definitions(iic_pure_pursuit PUBLIC "PLUGINLIB__DISABLE_BOOST_FUNCTIONS")

set(dependencies
  rclcpp
  geometry_msgs
  nav2_costmap_2d
  pluginlib
  nav_msgs
  std_msgs
  nav2_util
  nav2_core
  tf2
  var_predictor_interfaces
  nav2_iic_interfaces
  rclcpp_action
  rclcpp_lifecycle
  casadi
)

ament_target_dependencies(iic_pure_pursuit
  ${dependencies}
)

target_link_libraries(iic_pure_pursuit 
                      casadi)

install(TARGETS iic_pure_pursuit
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include/
)

# Install required directories (e.g. launch, config)
install(DIRECTORY 
  config
  launch
  casadi
  DESTINATION share/${PROJECT_NAME}
)

# # Install Cpp executables
# install(TARGETS
#   cpp_publisher
#   DESTINATION lib/${PROJECT_NAME}
# )

# Install Python modules
ament_python_install_package(${PROJECT_NAME})

# Install Python executables
install(PROGRAMS
  iic_pure_pursuit/mpc_calculation_node.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_include_directories(include)
ament_export_libraries(iic_pure_pursuit)
ament_export_dependencies(${dependencies})

pluginlib_export_plugin_description_file(nav2_core iic_pure_pursuit.xml)

ament_package()
