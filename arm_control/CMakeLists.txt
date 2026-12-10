cmake_minimum_required(VERSION 3.16)

project(arm_control VERSION 0.1.0 LANGUAGES CXX)

# ---------- 全局设置 ----------
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_compile_options(-Wall -Wextra)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Debug CACHE STRING "" FORCE)
endif()

# ---------- 1. 静态库 ----------
add_library(arm_control STATIC
    src/pid.cpp
    src/lowpass.cpp
    src/kinematics.cpp
    src/ik.cpp
)

target_include_directories(arm_control PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

find_package(Eigen3 REQUIRED)
target_link_libraries(arm_control PUBLIC Eigen3::Eigen)

# ---------- 2. 可执行程序 ----------
add_executable(demo apps/demo.cpp)
target_link_libraries(demo PRIVATE arm_control)

set_target_properties(demo PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/apps
)

# ---------- 3. 单元测试 ----------
enable_testing()

add_executable(test_pid tests/test_pid.cpp)
target_link_libraries(test_pid PRIVATE arm_control)
set_target_properties(test_pid PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/tests
)
add_test(NAME test_pid COMMAND test_pid)

add_executable(test_lowpass tests/test_lowpass.cpp)
target_link_libraries(test_lowpass PRIVATE arm_control)
set_target_properties(test_lowpass PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/tests
)
add_test(NAME test_lowpass COMMAND test_lowpass)

# 新增的测试程序
add_executable(test_kinematics tests/test_kinematics.cpp)
target_link_libraries(test_kinematics PRIVATE arm_control)
set_target_properties(test_kinematics PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/tests
)
# 注册到 CTest
add_test(NAME test_kinematics COMMAND test_kinematics)
add_executable(test_ik tests/test_ik.cpp)
target_link_libraries(test_ik PRIVATE arm_control)
set_target_properties(test_ik PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/tests
)
add_test(NAME test_ik COMMAND test_ik)


# Day 4：lambda 扫描（收敛率 / 迭代次数 / 窄洞）
add_executable(test_ik_lambda tests/test_ik_lambda.cpp)
target_link_libraries(test_ik_lambda PRIVATE arm_control)
set_target_properties(test_ik_lambda PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/tests
)
add_test(NAME test_ik_lambda COMMAND test_ik_lambda)

# 新增的 demo 程序
add_executable(eigen_demo apps/eigen_demo.cpp)
target_link_libraries(eigen_demo PRIVATE arm_control)
set_target_properties(eigen_demo PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/apps
)