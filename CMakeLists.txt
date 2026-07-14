# 文件：CMakeLists.txt
# 功能：配置 NexusCalib 核心静态库、命令行程序、单元测试、可选本地样例测试与严格编译选项。

cmake_minimum_required(VERSION 3.16)
project(NexusCalib VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(CTest)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Threads REQUIRED)

find_library(APRILTAG_LIBRARY NAMES apriltag REQUIRED)
find_path(APRILTAG_INCLUDE_DIR NAMES apriltag.h PATH_SUFFIXES apriltag REQUIRED)

set(NEXUS_CALIB_CORE_SOURCES
    src/board_loader.cpp
    src/calibration.cpp
    src/config_loader.cpp
    src/file_utils.cpp
    src/image_algo.cpp
    src/lidar_algo.cpp
    src/lidar_algo_model_guided.cpp
    src/logger.cpp
    src/pcd_io.cpp
    src/pipeline.cpp
)

add_library(nexus_calib_core STATIC ${NEXUS_CALIB_CORE_SOURCES})
target_include_directories(nexus_calib_core
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_include_directories(nexus_calib_core SYSTEM PRIVATE ${APRILTAG_INCLUDE_DIR})
target_link_libraries(nexus_calib_core
    PUBLIC
        Eigen3::Eigen
        yaml-cpp
    PRIVATE
        ${APRILTAG_LIBRARY}
        Threads::Threads
)

add_executable(nexus_calib src/main.cpp)
target_link_libraries(nexus_calib PRIVATE nexus_calib_core)
target_compile_definitions(nexus_calib PRIVATE NEXUS_CALIB_VERSION="${PROJECT_VERSION}")

function(nexus_enable_warnings target_name)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${target_name} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
        # Eigen 3.4 的 SSE 内联路径在 GCC 高优化级别下会触发已知的误报。
        target_compile_options(${target_name} PRIVATE -Wno-array-bounds)
    endif()
endfunction()

nexus_enable_warnings(nexus_calib_core)
nexus_enable_warnings(nexus_calib)

if(BUILD_TESTING)
    find_package(Python3 REQUIRED COMPONENTS Interpreter)

    add_executable(nexus_calib_tests tests/nexus_calib_tests.cpp)
    target_link_libraries(nexus_calib_tests PRIVATE nexus_calib_core)
    target_compile_definitions(nexus_calib_tests PRIVATE NEXUS_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
    nexus_enable_warnings(nexus_calib_tests)

    add_test(NAME unit_nexus_calib COMMAND nexus_calib_tests)
    set_tests_properties(unit_nexus_calib PROPERTIES LABELS "unit")

    add_test(NAME cli_help COMMAND nexus_calib --help)
    add_test(NAME cli_version COMMAND nexus_calib --version)
    set_tests_properties(cli_help cli_version PROPERTIES LABELS "unit")

    # 传感器数据只保存在本地；仅在两套样例目录都存在时注册数据相关测试。
    if(IS_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/examples/data/VEHICLE_ALPHA/SESSION_001/images AND
       IS_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/examples/data/VEHICLE_ALPHA/SESSION_001/pcd AND
       IS_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/examples/data/VEHICLE_BETA/SESSION_001/images AND
       IS_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/examples/data/VEHICLE_BETA/SESSION_001/pcd)
        add_test(NAME smoke_vehicle_alpha
                 COMMAND nexus_calib --config ${CMAKE_CURRENT_SOURCE_DIR}/examples/config/vehicle_alpha.yaml)
        add_test(NAME smoke_vehicle_beta
                 COMMAND nexus_calib --config ${CMAKE_CURRENT_SOURCE_DIR}/examples/config/vehicle_beta.yaml)
        set_tests_properties(smoke_vehicle_alpha smoke_vehicle_beta PROPERTIES
            WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
            ENVIRONMENT "NEXUS_LOG_COLOR=0;NEXUS_LOG_TIMESTAMP=0"
            LABELS "smoke"
            TIMEOUT 120
        )

        add_test(NAME baseline_vehicle_alpha
                 COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/verify_baseline.py
                         --baseline ${CMAKE_CURRENT_SOURCE_DIR}/examples/baselines.yaml
                         --vehicle VEHICLE_ALPHA
                         --output ${CMAKE_CURRENT_SOURCE_DIR}/output/VEHICLE_ALPHA/SESSION_001/extrinsics)
        add_test(NAME baseline_vehicle_beta
                 COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/verify_baseline.py
                         --baseline ${CMAKE_CURRENT_SOURCE_DIR}/examples/baselines.yaml
                         --vehicle VEHICLE_BETA
                         --output ${CMAKE_CURRENT_SOURCE_DIR}/output/VEHICLE_BETA/SESSION_001/extrinsics)
        set_tests_properties(baseline_vehicle_alpha PROPERTIES DEPENDS smoke_vehicle_alpha LABELS "smoke")
        set_tests_properties(baseline_vehicle_beta PROPERTIES DEPENDS smoke_vehicle_beta LABELS "smoke")
    else()
        message(STATUS "未检测到完整本地样例数据，跳过 smoke 与 baseline 测试注册")
    endif()
endif()
