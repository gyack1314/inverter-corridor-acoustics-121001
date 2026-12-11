cmake_minimum_required(VERSION 3.20)
project(inverter_corridor_acoustics LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_library(corridor_core STATIC
  src/acoustics.cpp
  src/json.cpp
  src/station_model.cpp
  src/scene.cpp
  src/planning.cpp
  src/control.cpp
  src/evidence.cpp
)
target_include_directories(corridor_core PUBLIC src)
target_compile_options(corridor_core PRIVATE -Wall -Wextra -Wpedantic)

add_executable(inspect_curve tools/inspect_curve.cpp)
target_compile_features(inspect_curve PRIVATE cxx_std_20)
target_compile_options(inspect_curve PRIVATE -Wall -Wextra -Wpedantic)

add_executable(inverter_selector tools/inverter_selector.cpp)
target_compile_features(inverter_selector PRIVATE cxx_std_20)
target_compile_options(inverter_selector PRIVATE -Wall -Wextra -Wpedantic)

add_executable(field_cursor tools/field_cursor.cpp)
target_compile_features(field_cursor PRIVATE cxx_std_20)
target_compile_options(field_cursor PRIVATE -Wall -Wextra -Wpedantic)

add_executable(inverter_corridor tools/inverter_corridor.cpp)
target_link_libraries(inverter_corridor PRIVATE corridor_core)
target_compile_options(inverter_corridor PRIVATE -Wall -Wextra -Wpedantic)

add_executable(bench_check tools/bench_check.cpp)
target_link_libraries(bench_check PRIVATE corridor_core)
target_compile_options(bench_check PRIVATE -Wall -Wextra -Wpedantic)

add_executable(pulse_check tools/pulse_check.cpp)
target_compile_options(pulse_check PRIVATE -Wall -Wextra -Wpedantic)

enable_testing()

set(DATA ${CMAKE_CURRENT_SOURCE_DIR}/data)

add_test(NAME curve_1 COMMAND inspect_curve "${DATA}/reference.csv" overlap 0.6)
add_test(NAME curve_2 COMMAND inspect_curve "${DATA}/reference.csv" near-null 0.6)

add_test(NAME selector_restart_baseline
         COMMAND inverter_selector "${CMAKE_CURRENT_BINARY_DIR}/selector-baseline-empty.state" read)
set_tests_properties(selector_restart_baseline PROPERTIES PASS_REGULAR_EXPRESSION "current_revision=71")

add_test(NAME field_recorder_sample COMMAND field_cursor "${DATA}/field-rise.csv" 4 3.7)

# 规划与柜端全流程：计划可执行、耗时可查、同一令牌不叠加。
add_test(NAME corridor_sequence
         COMMAND inverter_corridor sequence
                 --station "${DATA}/station.json"
                 --shift "${DATA}/shift.json"
                 --state "${CMAKE_CURRENT_BINARY_DIR}/state/selector")
set_tests_properties(corridor_sequence PROPERTIES
  PASS_REGULAR_EXPRESSION "重试: 同一令牌重试")
set_tests_properties(corridor_sequence PROPERTIES TIMEOUT 120)

# 独立校核：二阶收敛、峰值 4% / 剂量 6%。
add_test(NAME corridor_calibrate
         COMMAND inverter_corridor calibrate
                 --station "${DATA}/station.json"
                 --calibration "${DATA}/calibration.json")
set_tests_properties(corridor_calibrate PROPERTIES TIMEOUT 300)

# 台架：封严与漏风的接收器比例可区分。
add_test(NAME corridor_bench
         COMMAND bench_check 96 64 0.88)
set_tests_properties(corridor_bench PROPERTIES TIMEOUT 120)

# 一维回波样件读取。
add_test(NAME corridor_pulse
         COMMAND pulse_check "${DATA}/interface-pulse.csv")
set_tests_properties(corridor_pulse PROPERTIES PASS_REGULAR_EXPRESSION "6.20")

# 故障路径：未完成巡检与换档失败都经同一入口检查。
add_test(NAME corridor_apply_lost_before
         COMMAND inverter_corridor apply
                 --station "${DATA}/station.json" --shift "${DATA}/shift.json"
                 --state "${CMAKE_CURRENT_BINARY_DIR}/state/lost-before.state"
                 --delivery lost-before)
set_tests_properties(corridor_apply_lost_before PROPERTIES
  PASS_REGULAR_EXPRESSION "柜端未提交" TIMEOUT 120)
set_tests_properties(corridor_apply_lost_before PROPERTIES WILL_FAIL FALSE)

# 小网格下的全流程（ASan 等慢速构建可直接运行）。
add_test(NAME corridor_sequence_small
         COMMAND inverter_corridor sequence
                 --station "${DATA}/station.json" --shift "${DATA}/shift.json"
                 --state "${CMAKE_CURRENT_BINARY_DIR}/state/small.state"
                 --cells-x 24 --cells-y 16 --stride 0.002)
set_tests_properties(corridor_sequence_small PROPERTIES
  PASS_REGULAR_EXPRESSION "唯一配置" TIMEOUT 300)

# 小网格下的故障对照，可直接在 ASan 构建中执行。
add_test(NAME corridor_faults_small
         COMMAND inverter_corridor faults
                 --station "${DATA}/station.json" --shift "${DATA}/shift.json"
                 --state "${CMAKE_CURRENT_BINARY_DIR}/state/faults-small"
                 --cells-x 24 --cells-y 16 --stride 0.002)
set_tests_properties(corridor_faults_small PROPERTIES
  PASS_REGULAR_EXPRESSION "不叠加切档（正确）" TIMEOUT 300)

# 同一入口下的故障对照：未完成巡检与三种换档失败。
add_test(NAME corridor_faults
         COMMAND inverter_corridor faults
                 --station "${DATA}/station.json" --shift "${DATA}/shift.json"
                 --state "${CMAKE_CURRENT_BINARY_DIR}/state/faults")
set_tests_properties(corridor_faults PROPERTIES
  PASS_REGULAR_EXPRESSION "不叠加切档（正确）" TIMEOUT 120)

# 接口脉冲与场快照读取（已有工具）。
add_test(NAME field_recorder_fall COMMAND field_cursor "${DATA}/field-fall.csv" 4 3.7)

# 接替快照：同压力不同质点运动给出不同后续声压。
add_test(NAME corridor_transfer
         COMMAND inverter_corridor transfer
                 --station "${DATA}/station.json" --shift "${DATA}/shift.json")
set_tests_properties(corridor_transfer PROPERTIES
  PASS_REGULAR_EXPRESSION "同一压力读数、不同质点运动" TIMEOUT 180)
