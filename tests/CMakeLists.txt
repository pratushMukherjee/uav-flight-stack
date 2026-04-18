# Tests — all tests linked against gtest_main and project targets.
# Strict warnings only applied to our test sources, not gtest itself.

include(GoogleTest)

function(fcs_add_test name source)
    add_executable(${name} ${source})
    target_link_libraries(${name} PRIVATE fcs_core fcs_mavlink fcs_strict_warnings gtest_main gmock)
    target_include_directories(${name} PRIVATE ${CMAKE_SOURCE_DIR}/include)
    gtest_discover_tests(${name}
        PROPERTIES
            TIMEOUT 60
            LABELS "cpp"
    )
endfunction()

function(fcs_add_net_test name source)
    add_executable(${name} ${source})
    target_link_libraries(${name} PRIVATE fcs_core fcs_mavlink fcs_strict_warnings gtest_main gmock)
    target_include_directories(${name} PRIVATE ${CMAKE_SOURCE_DIR}/include)
    if(WIN32)
        target_link_libraries(${name} PRIVATE ws2_32)
    endif()
    gtest_discover_tests(${name}
        PROPERTIES
            TIMEOUT 30
            LABELS "net"
    )
endfunction()

fcs_add_test(test_pid                    test_pid.cpp)
fcs_add_test(test_complementary_filter   test_complementary_filter.cpp)
fcs_add_test(test_ekf                    test_ekf.cpp)
fcs_add_test(test_ekf_gps_loss           test_ekf_gps_loss.cpp)
fcs_add_test(test_mixer                  test_mixer.cpp)
fcs_add_test(test_mavlink_parse          test_mavlink_parse.cpp)
fcs_add_test(test_dynamics               test_dynamics.cpp)
fcs_add_test(test_sensor_sim             test_sensor_sim.cpp)
fcs_add_test(test_hover_sitl             test_hover_sitl.cpp)
fcs_add_test(test_square_sitl            test_square_sitl.cpp)
fcs_add_test(test_util_math              test_util_math.cpp)
fcs_add_test(test_cascaded               test_cascaded.cpp)
fcs_add_test(test_aero                   test_aero.cpp)
fcs_add_test(test_motor_model            test_motor_model.cpp)
