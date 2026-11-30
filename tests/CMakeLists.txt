# Standalone build of the propagation models + cross-check tool (needs ignition-math6 only).
#   cmake -S tests -B build_tests && cmake --build build_tests
#   python3 tests/crosscheck.py --bin build_tests/propagation_crosscheck
cmake_minimum_required(VERSION 3.10)
project(heatmap_models_crosscheck CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ignition-math6 REQUIRED)
add_executable(propagation_crosscheck
  propagation_crosscheck.cc
  ${CMAKE_CURRENT_SOURCE_DIR}/../src/PropagationModels.cc)
target_include_directories(propagation_crosscheck PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../include)
target_link_libraries(propagation_crosscheck ignition-math6::ignition-math6)
