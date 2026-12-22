cmake_minimum_required(VERSION 3.16)
project(static_catenary_fixture)

find_package(gz-sim7 REQUIRED)
find_package(gz-transport12 REQUIRED)

add_library(StaticUpperConstraint SHARED StaticUpperConstraint.cc)
target_compile_features(StaticUpperConstraint PRIVATE cxx_std_17)
target_link_libraries(StaticUpperConstraint
  gz-sim7::gz-sim7
  gz-transport12::gz-transport12
)

set_target_properties(StaticUpperConstraint PROPERTIES
  LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib"
)

