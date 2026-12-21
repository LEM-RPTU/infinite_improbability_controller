cmake_minimum_required(VERSION 3.8)
project(iic_pure_pursuit)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
  add_compile_options(-Wno-unused-parameter)
  add_compile_options(-Wno-sign-compare)
endif()

# find dependencies
find_package(rclcpp REQUIRED)
find_package(nav2_common REQUIRED) #needed for nav2_package()
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(tf2 REQUIRED)
find_package(nav2_iic_interfaces REQUIRED) 
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(costmap_converter REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(casadi REQUIRED)
find_package(nlohmann_json REQUIRED)

nav2_package()


include_directories(include)


add_library(iic_pure_pursuit SHARED)
target_sources(iic_pure_pursuit PRIVATE
            src/infinite_improbability_controller.cpp
            src/references_to_mpc.cpp
            src/mpc_problem.cpp
            src/kinematic_info.cpp
            src/polygon_obstacles.cpp
            src/pure_pursuit_iic.cpp
            src/parameter_handler.cpp
            )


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
  nav2_iic_interfaces
  rclcpp_action
  rclcpp_lifecycle
  costmap_converter
  visualization_msgs
  nlohmann_json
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

# Install the Python scripts that define the MPC problem (called at runtime by the C++ plugin)
install(DIRECTORY 
  python_casadi
  DESTINATION share/${PROJECT_NAME}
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
