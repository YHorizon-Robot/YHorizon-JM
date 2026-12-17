cmake_minimum_required(VERSION 3.22)
project(yfoc_host_tests C)

enable_testing()

# 协议常量由 sdk/protocol/yfoc_protocol.toml 生成；生成物过期即失败。
find_package(Python3 3.11 COMPONENTS Interpreter)
if(Python3_Interpreter_FOUND)
    add_test(NAME protocol_generated
             COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../tools/gen_protocol.py --check)
endif()

# Exercise the same servo/FOC implementation with each motor's compiled configuration.
function(add_servo_test name board source)
    add_executable(${name}_test ${source} ${ARGN}
        ../firmware/App/servo.c ../firmware/App/protect.c ../firmware/App/cali.c
        ../firmware/Foc/foc_encoder.c ../firmware/Foc/foc_vernier.c ../firmware/Foc/foc_current.c
        ../firmware/Foc/foc_math.c ../firmware/Foc/foc_svpwm.c)
    target_compile_features(${name}_test PRIVATE c_std_11)
    target_include_directories(${name}_test PRIVATE ../firmware/App ../firmware/Foc ../firmware/Hw/include ../firmware/Boards/${board})
    if(NOT MSVC)
        target_compile_options(${name}_test PRIVATE -Wall -Wextra -Wpedantic)
        target_link_libraries(${name}_test PRIVATE m)
    endif()
    add_test(NAME ${name} COMMAND ${name}_test)
endfunction()

add_servo_test(servo_single_encoder_6006 YH-JM-6006 servo_single_encoder_test.c)
add_servo_test(servo_single_encoder_6012 YH-JM-6012 servo_single_encoder_test.c)
add_servo_test(servo_single_encoder_4310 YH-JM-4310 servo_single_encoder_test.c)

# Protection thresholds derive from each board's rated current.
foreach(board IN ITEMS YH_JM YH-JM-6012)
    set(target protect_${board})
    add_executable(${target} protect_test.c ../firmware/App/protect.c)
    target_compile_features(${target} PRIVATE c_std_11)
    target_include_directories(${target} PRIVATE ../firmware/App ../firmware/Foc ../firmware/Hw/include ../firmware/Boards/${board})
    if(NOT MSVC)
        target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
        target_link_libraries(${target} PRIVATE m)
    endif()
    add_test(NAME ${target} COMMAND ${target})
endforeach()
target_compile_definitions(protect_YH_JM PRIVATE TEST_YH_JM=1)

add_executable(foc_encoder_velocity_test foc_encoder_velocity_test.c
    ../firmware/Foc/foc_encoder.c ../firmware/Foc/foc_math.c)
target_compile_features(foc_encoder_velocity_test PRIVATE c_std_11)
target_include_directories(foc_encoder_velocity_test PRIVATE ../firmware/Foc)
if(NOT MSVC)
    target_compile_options(foc_encoder_velocity_test PRIVATE -Wall -Wextra -Wpedantic)
    target_link_libraries(foc_encoder_velocity_test PRIVATE m)
endif()
add_test(NAME foc_encoder_velocity COMMAND foc_encoder_velocity_test)

function(add_current_loop_test name board)
    add_executable(${name}_test current_loop_test.c
        ../firmware/Foc/foc_current.c ../firmware/Foc/foc_math.c ../firmware/Foc/foc_svpwm.c)
    target_compile_features(${name}_test PRIVATE c_std_11)
    target_include_directories(${name}_test PRIVATE ../firmware/App ../firmware/Foc ../firmware/Boards/${board})
    if(NOT MSVC)
        target_compile_options(${name}_test PRIVATE -Wall -Wextra -Wpedantic)
        target_link_libraries(${name}_test PRIVATE m)
    endif()
    add_test(NAME ${name} COMMAND ${name}_test)
endfunction()
add_current_loop_test(current_loop YH_JM)
target_compile_definitions(current_loop_test PRIVATE TEST_YH_JM=1)
add_current_loop_test(current_loop_jm2 YH_JM2)

add_executable(current_zero_test current_zero_test.c)
target_compile_features(current_zero_test PRIVATE c_std_11)
target_include_directories(current_zero_test PRIVATE ../firmware/Hw/include)
if(NOT MSVC)
    target_compile_options(current_zero_test PRIVATE -Wall -Wextra -Wpedantic)
    target_link_libraries(current_zero_test PRIVATE m)
endif()
add_test(NAME current_zero COMMAND current_zero_test)

add_executable(gd32_current_zero_test gd32_current_zero_test.c)
target_compile_features(gd32_current_zero_test PRIVATE c_std_11)
target_include_directories(gd32_current_zero_test PRIVATE gd32_adc_stubs ../firmware/Hw/include)
if(NOT MSVC)
    target_compile_options(gd32_current_zero_test PRIVATE -Wall -Wextra -Wpedantic)
    target_link_libraries(gd32_current_zero_test PRIVATE m)
endif()
add_test(NAME gd32_current_zero COMMAND gd32_current_zero_test)

add_executable(current_integration_test current_integration_test.c
    ../firmware/App/servo.c ../firmware/App/protect.c ../firmware/App/comm.c ../firmware/App/multi_axis.c ../firmware/App/cali_nv.c
    ../firmware/Foc/foc_encoder.c ../firmware/Foc/foc_vernier.c ../firmware/Foc/foc_current.c ../firmware/Foc/foc_math.c
    ../firmware/Foc/foc_svpwm.c)
target_compile_features(current_integration_test PRIVATE c_std_11)
target_compile_definitions(current_integration_test PRIVATE CFG_CURRENT_EARLY_PWM=1 CFG_MULTIAXIS=1)
target_include_directories(current_integration_test PRIVATE
    ../firmware/App ../firmware/Foc ../firmware/Hw/include ../firmware/Boards/YH-JM-6006)
if(NOT MSVC)
    target_compile_options(current_integration_test PRIVATE -Wall -Wextra -Wpedantic)
    target_link_libraries(current_integration_test PRIVATE m)
endif()
add_test(NAME current_integration COMMAND current_integration_test)

# current_calibration_test.c includes pipeline.c to enter the joint identification stage directly.
set(commission_sources current_calibration_test.c ../firmware/App/comm.c ../firmware/App/cali_nv.c ../firmware/App/commission.c ../firmware/App/profile_image.c)
add_servo_test(current_calibration_jm YH_JM ${commission_sources})
add_servo_test(current_calibration_6006 YH-JM-6006 ${commission_sources})
add_servo_test(current_calibration_6012 YH-JM-6012 ${commission_sources})
add_servo_test(current_calibration_4310 YH-JM-4310 ${commission_sources})
add_servo_test(pipeline_dyn_jm2 YH_JM2 ${commission_sources})
target_compile_definitions(pipeline_dyn_jm2_test PRIVATE CFG_COMMISSION=1)
target_compile_definitions(current_calibration_jm_test PRIVATE CFG_COMMISSION=1 TEST_YH_JM=1)
target_compile_definitions(current_calibration_6006_test PRIVATE CFG_COMMISSION=1)
target_compile_definitions(current_calibration_6012_test PRIVATE CFG_COMMISSION=1)
target_compile_definitions(current_calibration_4310_test PRIVATE CFG_COMMISSION=1)

add_servo_test(vernier YH_JM vernier_test.c ../firmware/App/comm.c ../firmware/App/cali_nv.c)
add_servo_test(vernier_jm2 YH_JM2 vernier_test.c ../firmware/App/comm.c ../firmware/App/cali_nv.c)

foreach(board IN ITEMS YH_JM YH-JM-6006)
    set(target model_nv_${board})
    add_executable(${target} model_nv_test.c ../firmware/App/cali_nv.c)
    target_compile_features(${target} PRIVATE c_std_11)
    target_include_directories(${target} PRIVATE ../firmware/App ../firmware/Hw/include ../firmware/Boards/${board})
    add_test(NAME ${target} COMMAND ${target})
endforeach()
target_compile_definitions(protect_YH_JM PRIVATE TEST_YH_JM=1)
