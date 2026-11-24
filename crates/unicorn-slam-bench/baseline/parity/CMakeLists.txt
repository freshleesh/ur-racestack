cmake_minimum_required(VERSION 3.16)
project(unicorn_slam_parity CXX)
set(CMAKE_CXX_STANDARD 17)
find_package(cartographer REQUIRED)
add_executable(parity parity.cc)
# Internal (non-installed) headers come from the vendored source copied into the image.
target_include_directories(parity BEFORE PRIVATE /ws/src/cartographer)
target_compile_options(parity PRIVATE -include /ws/src/cartographer/abseil_compat.h)
target_link_libraries(parity cartographer)
