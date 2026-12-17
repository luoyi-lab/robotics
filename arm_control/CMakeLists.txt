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
    src/wbc.cpp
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

# ---------- 4. WBC（OSQP 装在 ~/.local，不是 /usr/local）----------
list(APPEND CMAKE_PREFIX_PATH "$ENV{HOME}/.local")
find_package(osqp REQUIRED)
target_link_libraries(arm_control PUBLIC Eigen3::Eigen osqp::osqp)

add_executable(test_wbc tests/test_wbc.cpp)
target_link_libraries(test_wbc PRIVATE arm_control)
set_target_properties(test_wbc PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/tests
)
add_test(NAME test_wbc COMMAND test_wbc)

# ---------- 5. pybind11（用 uv 装在 venv 里）----------
# 问 venv 的 python：pybind11 的 cmake 配置在哪
execute_process(COMMAND $ENV{HOME}/pybullet-env/bin/python -m pybind11 --cmakedir
                OUTPUT_VARIABLE PYBIND11_CMAKE_DIR
                OUTPUT_STRIP_TRAILING_WHITESPACE)
list(APPEND CMAKE_PREFIX_PATH "${PYBIND11_CMAKE_DIR}")

# 必须让 pybind11 用 venv 的 python 3.11，否则它会找到 /usr/bin/python3 (3.14)
set(PYBIND11_FINDPYTHON ON)
set(Python_EXECUTABLE $ENV{HOME}/pybullet-env/bin/python)
find_package(pybind11 REQUIRED)
pybind11_add_module(arm_wbc python_bindings.cpp)
target_link_libraries(arm_wbc PRIVATE arm_control)