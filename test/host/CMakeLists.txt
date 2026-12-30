# Host tests of components/rs_core. No ESP-IDF needed.
#   cmake -S test/host -B build/host-tests && cmake --build build/host-tests
#   ctest --test-dir build/host-tests --output-on-failure
cmake_minimum_required(VERSION 3.16)
project(rs_host_tests C)
enable_testing()

option(RS_SANITIZE "Build with ASan and UBSan; any report fails the test" OFF)
if(RS_SANITIZE)
  add_compile_options(-g -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
endif()

set(RS_CORE "${CMAKE_CURRENT_SOURCE_DIR}/../../components/rs_core")

add_library(unity STATIC unity/unity.c)
target_include_directories(unity PUBLIC unity)

file(GLOB RS_CORE_SRCS CONFIGURE_DEPENDS "${RS_CORE}/src/*.c")
add_library(rs_core STATIC ${RS_CORE_SRCS} "${RS_CORE}/../rs_sim/src/rs_sim.c" "${RS_CORE}/../rs_sim/src/rs_sim_tc.c"
  "${RS_CORE}/../rs_sim/src/rs_sim_flight.c")
target_include_directories(rs_core PUBLIC "${RS_CORE}/include" "${RS_CORE}/../rs_sim/include")
target_compile_options(rs_core PRIVATE -std=gnu17 -Wall -Wextra -Werror)
target_link_libraries(rs_core PUBLIC m)

add_library(helpers STATIC sim/fake_mag_bus.c sim/fixture_lines.c)
target_include_directories(helpers PUBLIC sim)
target_link_libraries(helpers PUBLIC rs_core)

foreach(name test_nmea test_protocol test_gps test_ms4525do test_drivers test_madgwick test_ahrs test_compass test_node test_ems test_knob test_sim_flight)
  add_executable(${name} ${name}.c)
  target_compile_options(${name} PRIVATE -std=gnu17 -Wall -Wextra -Werror)
  target_compile_definitions(${name} PRIVATE RB_TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  target_link_libraries(${name} PRIVATE unity helpers)
  add_test(NAME ${name} COMMAND ${name})
endforeach()

# The same drivers with the aerobatic ranges
add_library(rs_core_aerobatic STATIC ${RS_CORE_SRCS})
target_include_directories(rs_core_aerobatic PUBLIC "${RS_CORE}/include")
target_compile_options(rs_core_aerobatic PRIVATE -std=gnu17 -Wall -Wextra -Werror)
target_compile_definitions(rs_core_aerobatic PUBLIC RS_AEROBATIC=1)
target_link_libraries(rs_core_aerobatic PUBLIC m)
add_executable(test_drivers_aerobatic test_drivers.c)
target_compile_options(test_drivers_aerobatic PRIVATE -std=gnu17 -Wall -Wextra -Werror)
target_link_libraries(test_drivers_aerobatic PRIVATE unity rs_core_aerobatic)
add_test(NAME test_drivers_aerobatic COMMAND test_drivers_aerobatic)

# The whole node without the magnetic field before a calibration
add_library(rs_core_nomag STATIC ${RS_CORE_SRCS} "${RS_CORE}/../rs_sim/src/rs_sim.c")
target_include_directories(rs_core_nomag PUBLIC "${RS_CORE}/include" "${RS_CORE}/../rs_sim/include")
target_compile_options(rs_core_nomag PRIVATE -std=gnu17 -Wall -Wextra -Werror)
target_compile_definitions(rs_core_nomag PUBLIC RS_MAG_BEFORE_CAL=0)
target_link_libraries(rs_core_nomag PUBLIC m)
add_executable(test_node_nomag test_node.c sim/fixture_lines.c)
target_include_directories(test_node_nomag PRIVATE sim)
target_compile_options(test_node_nomag PRIVATE -std=gnu17 -Wall -Wextra -Werror)
target_link_libraries(test_node_nomag PRIVATE unity rs_core_nomag)
target_compile_definitions(test_node_nomag PRIVATE RB_TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
add_test(NAME test_node_nomag COMMAND test_node_nomag)

# A build with the drivers of a GY-85 only
add_library(rs_core_gy85 STATIC ${RS_CORE_SRCS})
target_include_directories(rs_core_gy85 PUBLIC "${RS_CORE}/include")
target_compile_options(rs_core_gy85 PRIVATE -std=gnu17 -Wall -Wextra -Werror)
foreach(driver MPU9250 ICM42688 QMI8658 BMI088 BMP280 BMP388 MS5611 MS4525DO MMC5883MA QMC5883P QMC5883L AK8963
        MAX31855 MAX31856)
  target_compile_definitions(rs_core_gy85 PUBLIC RS_DRIVER_${driver}=0)
endforeach()
target_link_libraries(rs_core_gy85 PUBLIC m)
add_executable(test_config test_config.c)
target_compile_options(test_config PRIVATE -std=gnu17 -Wall -Wextra -Werror)
target_link_libraries(test_config PRIVATE unity rs_core_gy85)
add_test(NAME test_config COMMAND test_config)

# Not a test: an RB-11 on the PC, on a pseudo terminal
add_executable(rb11_sim rb11_sim.c)
target_compile_options(rb11_sim PRIVATE -std=gnu17 -Wall -Wextra -Werror)
target_link_libraries(rb11_sim PRIVATE rs_core)

# rs_core must stay free of ESP-IDF and FreeRTOS
add_test(NAME core_is_pure COMMAND grep -rnE
  "#include *[<\"](esp_|freertos/|driver/|nvs|sdkconfig|BuildMachine)" "${RS_CORE}/include" "${RS_CORE}/src")
set_tests_properties(core_is_pure PROPERTIES WILL_FAIL TRUE)

# Each requirement has its source and its tests
find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_test(NAME requirements_trace COMMAND Python3::Interpreter "${CMAKE_CURRENT_SOURCE_DIR}/../../tools/trace.py")
# The release versions and the package of BuildMachine.sh, without ESP-IDF
add_test(NAME test_release COMMAND Python3::Interpreter "${CMAKE_CURRENT_SOURCE_DIR}/test_release.py")
