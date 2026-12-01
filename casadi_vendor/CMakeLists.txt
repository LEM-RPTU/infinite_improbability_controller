cmake_minimum_required(VERSION 3.10)
project(casadi_vendor)

find_package(ament_cmake REQUIRED)
include(ExternalProject)

if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/casadi/CMakeLists.txt")
  message(FATAL_ERROR
    "The CasADi submodule is missing. Run: git submodule update --init --recursive")
endif()

# CasADi is configured here so that the solver required by the controllers is
# always built, without anyone having to pass extra arguments to colcon.
ExternalProject_Add(casadi_external
  SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/casadi"
  CMAKE_ARGS
    "-DCMAKE_INSTALL_PREFIX=${CMAKE_INSTALL_PREFIX}"
    "-DCMAKE_BUILD_TYPE=${CMAKE_BUILD_TYPE}"
    -DWITH_IPOPT=ON
    -DWITH_OPENMP=ON
    -DWITH_THREAD=ON
)

ament_package()
