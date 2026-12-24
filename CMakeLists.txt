cmake_minimum_required(VERSION 3.16)
project(two_wheel_balancer C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# シミュレーション（sim/）が Python から呼ぶ共有ライブラリ
add_library(ctrl SHARED control/control.cpp sim/ctrl_api.cpp)
target_include_directories(ctrl PRIVATE control)
set_target_properties(ctrl PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/sim/out SUFFIX .so)

# 単体テスト
include(FetchContent)
FetchContent_Declare(unity URL https://github.com/ThrowTheSwitch/Unity/archive/refs/tags/v2.6.0.tar.gz)
FetchContent_MakeAvailable(unity)
enable_testing()
add_executable(test_control test/test_control.cpp control/control.cpp)
target_include_directories(test_control PRIVATE control)
target_link_libraries(test_control PRIVATE unity)
add_test(NAME control COMMAND test_control)
