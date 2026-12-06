cmake_minimum_required(VERSION 3.22)
project(rm_kf_sim LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if (NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "" FORCE)
endif()

# 把工程根目录编进程序：相对路径统一相对工程根解析，CLion / 命令行行为一致
add_compile_definitions(SIM_PROJECT_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
if (WIN32)
    add_compile_definitions(_USE_MATH_DEFINES)
endif()

find_package(Eigen3 REQUIRED NO_MODULE)
find_package(yaml-cpp REQUIRED)
find_package(OpenCV REQUIRED)

if (TARGET yaml-cpp::yaml-cpp)
    set(YAML_CPP_TARGET yaml-cpp::yaml-cpp)
else()
    set(YAML_CPP_TARGET yaml-cpp)
endif()

add_library(kf_core INTERFACE)
target_include_directories(kf_core INTERFACE include)
target_link_libraries(kf_core INTERFACE Eigen3::Eigen)

add_library(sim_core STATIC
    src/config.cpp
    src/simulator.cpp
    src/motion/preset.cpp
    src/motion/waypoint.cpp
    src/sensing/sensor.cpp
)
target_include_directories(sim_core PUBLIC include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(sim_core PUBLIC Eigen3::Eigen ${OpenCV_LIBS} PRIVATE ${YAML_CPP_TARGET})
target_compile_options(sim_core PRIVATE -Wall -Wextra -Wpedantic)

add_executable(kf_future apps/kf_future.cpp)
target_link_libraries(kf_future PRIVATE sim_core kf_core ${YAML_CPP_TARGET} ${OpenCV_LIBS})
target_include_directories(kf_future PRIVATE ${OpenCV_INCLUDE_DIRS})
target_compile_options(kf_future PRIVATE -Wall -Wextra -Wpedantic)

add_executable(kf_ypd_compare apps/kf_ypd_compare.cpp)
target_link_libraries(kf_ypd_compare PRIVATE sim_core kf_core)

add_executable(kf_pnp_cov apps/kf_pnp_cov.cpp)
target_link_libraries(kf_pnp_cov PRIVATE sim_core kf_core ${YAML_CPP_TARGET})
target_compile_options(kf_pnp_cov PRIVATE -Wall -Wextra -Wpedantic)

add_executable(kf_param_robust apps/kf_param_robust.cpp)
target_link_libraries(kf_param_robust PRIVATE sim_core kf_core)

add_executable(kf_robust apps/kf_robust.cpp)
target_link_libraries(kf_robust PRIVATE sim_core kf_core ${YAML_CPP_TARGET} ${OpenCV_LIBS})
target_include_directories(kf_robust PRIVATE ${OpenCV_INCLUDE_DIRS})
target_compile_options(kf_robust PRIVATE -Wall -Wextra -Wpedantic)

add_executable(sim_demo apps/sim_demo.cpp)
target_link_libraries(sim_demo PRIVATE sim_core ${OpenCV_LIBS})
target_include_directories(sim_demo PRIVATE ${OpenCV_INCLUDE_DIRS})
target_compile_options(sim_demo PRIVATE -Wall -Wextra -Wpedantic)

add_executable(kf_compare apps/kf_compare.cpp)
target_link_libraries(kf_compare PRIVATE sim_core kf_core ${YAML_CPP_TARGET} ${OpenCV_LIBS})
target_include_directories(kf_compare PRIVATE ${OpenCV_INCLUDE_DIRS})
target_compile_options(kf_compare PRIVATE -Wall -Wextra -Wpedantic)

add_executable(rts_compare apps/rts_compare.cpp)
target_link_libraries(rts_compare PRIVATE sim_core kf_core ${YAML_CPP_TARGET})
target_compile_options(rts_compare PRIVATE -Wall -Wextra -Wpedantic)

add_executable(rts_params apps/rts_params.cpp)
target_link_libraries(rts_params PRIVATE sim_core kf_core ${YAML_CPP_TARGET})
target_compile_options(rts_params PRIVATE -Wall -Wextra -Wpedantic)

add_executable(rts_geom apps/rts_geom.cpp)
target_link_libraries(rts_geom PRIVATE sim_core kf_core ${YAML_CPP_TARGET})
target_compile_options(rts_geom PRIVATE -Wall -Wextra -Wpedantic)

add_executable(sim_contract_test tests/sim_contract_test.cpp)
target_link_libraries(sim_contract_test PRIVATE sim_core)
target_compile_options(sim_contract_test PRIVATE -Wall -Wextra -Wpedantic)

set(AUTO_AIM_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../auto_aim_" CACHE PATH "Path to auto_aim_ repository")
if (EXISTS "${AUTO_AIM_DIR}/tasks/auto_aim/imm_filter.hpp")
    add_executable(imm_sim_runner
        apps/imm_sim_runner.cpp
        "${AUTO_AIM_DIR}/tools/extended_kalman_filter.cpp"
        "${AUTO_AIM_DIR}/tools/math_tools.cpp"
    )
    target_include_directories(imm_sim_runner PRIVATE
        "${AUTO_AIM_DIR}"
        ${OpenCV_INCLUDE_DIRS}
    )
    target_link_libraries(imm_sim_runner PRIVATE sim_core ${YAML_CPP_TARGET} ${OpenCV_LIBS})
    target_compile_options(imm_sim_runner PRIVATE -Wall -Wextra)
else()
    message(WARNING "auto_aim_ not found at ${AUTO_AIM_DIR}; skipping imm_sim_runner target")
endif()

enable_testing()
add_test(NAME sim_contract COMMAND sim_contract_test)
add_test(NAME compare_offset COMMAND kf_compare -c=configs/kf/offset_circle_spin.yaml)
add_test(NAME compare_ellipse_ring COMMAND kf_compare -c=configs/kf/ellipse_ring_spin.yaml)
