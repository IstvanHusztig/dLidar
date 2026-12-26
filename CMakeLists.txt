cmake_minimum_required(VERSION 3.0)
project(dLidar)

set(CMAKE_BUILD_TYPE "Debug")
# No fused multiply-add: results must not depend on -O level or how code is
# split (bin/dLidar is -O0, the replay tools -O2; tools/golden_replay.sh).
set(CMAKE_CXX_FLAGS "-std=c++17 -ffp-contract=off")
set(CMAKE_CXX_FLAGS_DEBUG "$ENV{CXXFLAGS} -O0 -Wall -g2 -ggdb")
set(CMAKE_CXX_FLAGS_RELEASE "$ENV{CXXFLAGS} -O3 -Wall -DNDEBUG") 

add_subdirectory(3rd)

link_directories(${PROJECT_SOURCE_DIR}/lib/${CMAKE_SYSTEM_PROCESSOR})

SET(EXECUTABLE_OUTPUT_PATH ${PROJECT_SOURCE_DIR}/bin)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/lib/${CMAKE_SYSTEM_PROCESSOR})

set(UNITREE_SDK_LIB ${PROJECT_SOURCE_DIR}/lib/${CMAKE_SYSTEM_PROCESSOR}/libunitree_lidar_sdk.a)

# Layers (docs/architecture.md). dlidar_core = src/domain + src/application:
# include path src/ only, no vendor SDK, no LASzip. Which
# headers each layer may include is checked by ctest architecture.
# The core is headers only, except the blind-passage reading: the one heavy
# computation during a recording, optimised in every build (at -O0 it takes
# longer than the 1 s window it computes).
add_library(dlidar_passage STATIC src/domain/passage/blind_passage.cpp src/domain/passage/eigen3.cpp)
set_target_properties(dlidar_passage PROPERTIES ARCHIVE_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/lib)
target_include_directories(dlidar_passage PRIVATE ${PROJECT_SOURCE_DIR}/src)
target_compile_options(dlidar_passage PRIVATE -O2)
add_library(dlidar_core INTERFACE)
target_include_directories(dlidar_core INTERFACE ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(dlidar_core INTERFACE dlidar_passage pthread)

# Unitree L2 adapter (src/adapters/unitree_l2): the only code that sees the vendor SDK.
add_library(dlidar_l2 STATIC
    src/adapters/unitree_l2/l2_conversion.cpp
    src/adapters/unitree_l2/live_l2_source.cpp
    src/adapters/unitree_l2/synthetic_l2_source.cpp
    src/adapters/unitree_l2/unitree_l2_sensor.cpp)
set_target_properties(dlidar_l2 PROPERTIES ARCHIVE_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/lib)
target_link_libraries(dlidar_l2 PUBLIC dlidar_core ${UNITREE_SDK_LIB})

# Livox Mid-360S adapter (src/adapters/livox_mid360s): the only code that sees
# Livox-SDK2 (git submodule external/Livox-SDK2).
set(LIVOX_SDK_DIR ${PROJECT_SOURCE_DIR}/external/Livox-SDK2)
# Only the SDK's static library (sdk_core), not its samples or shared library;
# its own warnings are not ours.
add_subdirectory(${LIVOX_SDK_DIR}/sdk_core ${PROJECT_BINARY_DIR}/livox_sdk EXCLUDE_FROM_ALL)
set_target_properties(livox_lidar_sdk_static PROPERTIES ARCHIVE_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/lib)
target_compile_options(livox_lidar_sdk_static PRIVATE -w)
add_library(dlidar_livox STATIC
    src/adapters/livox_mid360s/livox_conversion.cpp
    src/adapters/livox_mid360s/livox_health.cpp
    src/adapters/livox_mid360s/livox_mid360s_sensor.cpp
    src/adapters/livox_mid360s/live_livox_source.cpp
    src/adapters/livox_mid360s/synthetic_livox_source.cpp)
set_target_properties(dlidar_livox PROPERTIES ARCHIVE_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/lib)
target_include_directories(dlidar_livox PUBLIC ${LIVOX_SDK_DIR}/include)
target_link_libraries(dlidar_livox PUBLIC dlidar_core PRIVATE livox_lidar_sdk_static)

# GIO/GLib for the phone adapter (D-Bus to BlueZ, its loop).
find_package(PkgConfig REQUIRED)
pkg_check_modules(GIO REQUIRED IMPORTED_TARGET gio-2.0 gio-unix-2.0)

# nlohmann/json (submodule external/json, v3.11.3), headers only.
add_library(nlohmann_json INTERFACE)
target_include_directories(nlohmann_json SYSTEM INTERFACE ${PROJECT_SOURCE_DIR}/external/json/single_include)

# Phone link adapter (src/adapters/phone, openspec phone-link-core): the
# protocol, its GLib loop, the socket and BLE (BlueZ over D-Bus) transports.
# Only it sees nlohmann/json and GIO.
add_library(dlidar_phone STATIC src/adapters/phone/protocol_codec.cpp src/adapters/phone/phone_server.cpp
    src/adapters/phone/phone_loop.cpp src/adapters/phone/socket_transport.cpp src/adapters/phone/phone_link.cpp
    src/adapters/phone/ble_link.cpp src/adapters/phone/bluez_peripheral.cpp)
set_target_properties(dlidar_phone PROPERTIES ARCHIVE_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/lib)
target_link_libraries(dlidar_phone PUBLIC dlidar_core PRIVATE nlohmann_json PkgConfig::GIO)

# build/generated/dlidar_version.h (git describe), refreshed on every build;
# only src/app/main.cpp includes it.
add_custom_target(dlidar_version
    COMMAND ${CMAKE_COMMAND} -DSRC=${PROJECT_SOURCE_DIR} -DOUT=${PROJECT_BINARY_DIR}/generated/dlidar_version.h
            -P ${PROJECT_SOURCE_DIR}/cmake/dlidar_version.cmake
    BYPRODUCTS ${PROJECT_BINARY_DIR}/generated/dlidar_version.h)

# GPIO adapter (src/adapters/gpio): the pairing button on the Pi's header;
# the only code that sees <linux/gpio.h>.
add_library(dlidar_gpio STATIC src/adapters/gpio/gpio_line.cpp src/adapters/gpio/button_input.cpp)
set_target_properties(dlidar_gpio PROPERTIES ARCHIVE_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/lib)
target_link_libraries(dlidar_gpio PUBLIC dlidar_core)

# NetworkManager adapter (src/adapters/networkmanager): Wi-Fi setup from the
# phone through nmcli; the only code that runs other programs.
add_library(dlidar_network STATIC src/adapters/networkmanager/command_runner.cpp
    src/adapters/networkmanager/nmcli_helpers.cpp src/adapters/networkmanager/nmcli_wifi.cpp)
set_target_properties(dlidar_network PROPERTIES ARCHIVE_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/lib)
target_link_libraries(dlidar_network PUBLIC dlidar_core)

# Journal adapter (src/adapters/journal): the scanner's log for the phone
# (log.get) through libsystemd's sd-journal; the only code that sees it.
pkg_check_modules(SYSTEMD REQUIRED IMPORTED_TARGET libsystemd)
add_library(dlidar_journal STATIC src/adapters/journal/journal_text.cpp src/adapters/journal/journal_reader.cpp)
set_target_properties(dlidar_journal PROPERTIES ARCHIVE_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/lib)
target_link_libraries(dlidar_journal PUBLIC dlidar_core PRIVATE PkgConfig::SYSTEMD)

# System adapter (src/adapters/system): the Pi 5's CPU temperature and fan
# from sysfs (openspec system-health); the only code that reads them.
add_library(dlidar_system STATIC src/adapters/system/sysfs_system_sensors.cpp)
set_target_properties(dlidar_system PROPERTIES ARCHIVE_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/lib)
target_link_libraries(dlidar_system PUBLIC dlidar_core)

# Storage adapter (src/adapters/storage): recording files; the only code that sees LASzip.
add_library(dlidar_storage STATIC
    src/adapters/storage/file_scan_store.cpp
    src/adapters/storage/scan_summary_reader.cpp
    src/adapters/storage/summary_file.cpp
    src/adapters/storage/laz_encoder.cpp
    src/adapters/storage/recovery.cpp)
set_target_properties(dlidar_storage PROPERTIES ARCHIVE_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/lib)
target_include_directories(dlidar_storage PUBLIC ${PROJECT_SOURCE_DIR}/3rd/include ${PROJECT_SOURCE_DIR}/3rd)
target_link_libraries(dlidar_storage PUBLIC dlidar_core laszip)

# Console output channel (src/adapters/console).
add_library(dlidar_console STATIC src/adapters/console/console_events.cpp)
set_target_properties(dlidar_console PROPERTIES ARCHIVE_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/lib)
target_link_libraries(dlidar_console PUBLIC dlidar_core)

# The device application: composition root in src/app. dlidar_app holds its
# parts besides main() (settings file), so tests can link them.
add_library(dlidar_app STATIC src/app/settings.cpp src/app/power.cpp)
set_target_properties(dlidar_app PROPERTIES ARCHIVE_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/lib)
target_link_libraries(dlidar_app PUBLIC dlidar_core)

add_executable(dLidar src/app/main.cpp src/app/sensor_factory.cpp)
target_link_libraries(dLidar dlidar_app dlidar_l2 dlidar_livox dlidar_gpio dlidar_phone dlidar_network dlidar_journal dlidar_system dlidar_storage dlidar_console)
add_dependencies(dLidar dlidar_version)
target_include_directories(dLidar PRIVATE ${PROJECT_BINARY_DIR}/generated)

# Every build writes the service executable to bin/, including builds under
# /tmp. Keep its LASzip dependency beside it so deleting a build directory
# cannot leave the boot service unable to load its shared library.
set_property(TARGET dLidar APPEND PROPERTY BUILD_RPATH "$ORIGIN/lib")
add_custom_command(TARGET dLidar POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory "$<TARGET_FILE_DIR:dLidar>/lib"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different "$<TARGET_FILE:laszip>"
            "$<TARGET_FILE_DIR:dLidar>/lib/$<TARGET_SONAME_FILE_NAME:laszip>"
    VERBATIM)

# Tests (no sensor needed): ctest --test-dir build
enable_testing()

add_executable(test_imu_timestamper tests/test_imu_timestamper.cpp)
set_target_properties(test_imu_timestamper PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/tests)
target_compile_options(test_imu_timestamper PRIVATE -O2)
target_link_libraries(test_imu_timestamper dlidar_core)
add_test(NAME imu_timestamper COMMAND test_imu_timestamper)

add_executable(test_datawriter tests/adapters/storage/test_datawriter.cpp)
set_target_properties(test_datawriter PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/tests)
target_link_libraries(test_datawriter dlidar_l2 dlidar_storage)
add_test(NAME datawriter COMMAND test_datawriter)

add_executable(test_file_scan_store tests/adapters/storage/test_file_scan_store.cpp)
set_target_properties(test_file_scan_store PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/tests)
target_link_libraries(test_file_scan_store dlidar_storage)
add_test(NAME file_scan_store COMMAND test_file_scan_store)

add_executable(test_time_alignment tests/adapters/unitree_l2/test_l2_time_alignment.cpp)
set_target_properties(test_time_alignment PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/tests)
target_compile_options(test_time_alignment PRIVATE -O2)
target_link_libraries(test_time_alignment dlidar_l2)
add_test(NAME time_alignment COMMAND test_time_alignment)

# dLidar's points vs the vendor SDK's own conversion (loopback UDP, ports 16101/16201).
add_executable(test_sdk_conversion tests/adapters/unitree_l2/test_sdk_conversion.cpp)
set_target_properties(test_sdk_conversion PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/tests)
target_link_libraries(test_sdk_conversion dlidar_l2)
add_test(NAME sdk_conversion COMMAND test_sdk_conversion)

# The blind-passage detector over a recorded LAZ (openspec blind-passage-warning):
# dMapper reference comparison and the cost on the Pi.
add_executable(blind_passage_replay tools/blind_passage_replay.cpp)
target_compile_options(blind_passage_replay PRIVATE -O2)
target_link_libraries(blind_passage_replay dlidar_app dlidar_storage)

# Replays a recording's packetsNNNN.bin through the IMU timestamping.
add_executable(replay_packets tools/replay_packets.cpp)
target_compile_options(replay_packets PRIVATE -O2)
target_link_libraries(replay_packets dlidar_core)

# Replays a recording's packetsNNNN.bin with synthetic packet contents into a
# new recording (tools/compare_recording_formats.sh compares formats with it).
add_executable(replay_capture tools/replay_capture.cpp)
target_compile_options(replay_capture PRIVATE -O2)
target_link_libraries(replay_capture dlidar_l2 dlidar_livox dlidar_storage dlidar_console)

add_executable(test_capture_timing tests/application/test_capture_timing.cpp)
set_target_properties(test_capture_timing PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/tests)
target_link_libraries(test_capture_timing dlidar_core)
add_test(NAME capture_timing COMMAND test_capture_timing)

foreach(t record_session device_control device_api wifi_setup scans passage_monitor system_monitor)
add_executable(test_${t} tests/application/test_${t}.cpp)
set_target_properties(test_${t} PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/tests)
target_link_libraries(test_${t} dlidar_core)
add_test(NAME ${t} COMMAND test_${t})
endforeach()

add_executable(test_l2_conversion tests/adapters/unitree_l2/test_l2_conversion.cpp)
set_target_properties(test_l2_conversion PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/tests)
target_link_libraries(test_l2_conversion dlidar_l2)
add_test(NAME l2_conversion COMMAND test_l2_conversion)

add_executable(test_power_down tests/app/test_power_down.cpp)
set_target_properties(test_power_down PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/tests)
target_link_libraries(test_power_down dlidar_app)
add_test(NAME power_down COMMAND test_power_down)

add_executable(test_instance_lock tests/app/test_instance_lock.cpp)
set_target_properties(test_instance_lock PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/tests)
target_link_libraries(test_instance_lock dlidar_app)
add_test(NAME instance_lock COMMAND test_instance_lock)

add_executable(test_pairing_button_commands tests/app/test_pairing_button_commands.cpp)
set_target_properties(test_pairing_button_commands PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/tests)
target_link_libraries(test_pairing_button_commands dlidar_app)
add_test(NAME pairing_button_commands COMMAND test_pairing_button_commands)

add_executable(test_deferred_sensor tests/app/test_deferred_sensor.cpp)
set_target_properties(test_deferred_sensor PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/tests)
target_link_libraries(test_deferred_sensor dlidar_app)
add_test(NAME deferred_sensor COMMAND test_deferred_sensor)

add_executable(test_settings tests/app/test_settings.cpp)
set_target_properties(test_settings PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/tests)
target_link_libraries(test_settings dlidar_app)
target_compile_definitions(test_settings PRIVATE DLIDAR_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
add_test(NAME settings COMMAND test_settings)

foreach(t livox_conversion livox_sensor livox_time_alignment livox_packet_pool livox_health)
add_executable(test_${t} tests/adapters/livox_mid360s/test_${t}.cpp)
set_target_properties(test_${t} PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/tests)
target_link_libraries(test_${t} dlidar_livox)
add_test(NAME ${t} COMMAND test_${t})
endforeach()
target_compile_options(test_livox_time_alignment PRIVATE -O2)

foreach(t press_detector button_input)
add_executable(test_${t} tests/adapters/gpio/test_${t}.cpp)
set_target_properties(test_${t} PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/tests)
target_link_libraries(test_${t} dlidar_gpio)
add_test(NAME ${t} COMMAND test_${t})
endforeach()

add_executable(test_nmcli_wifi tests/adapters/networkmanager/test_nmcli_wifi.cpp)
set_target_properties(test_nmcli_wifi PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/tests)
target_link_libraries(test_nmcli_wifi dlidar_network)
add_test(NAME nmcli_wifi COMMAND test_nmcli_wifi)

add_executable(test_journal_reader tests/adapters/journal/test_journal_reader.cpp)
set_target_properties(test_journal_reader PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/tests)
target_link_libraries(test_journal_reader dlidar_journal PkgConfig::SYSTEMD)
add_test(NAME journal_reader COMMAND test_journal_reader)

add_executable(test_sysfs_system_sensors tests/adapters/system/test_sysfs_system_sensors.cpp)
set_target_properties(test_sysfs_system_sensors PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/tests)
target_link_libraries(test_sysfs_system_sensors dlidar_system)
add_test(NAME sysfs_system_sensors COMMAND test_sysfs_system_sensors)

foreach(t line_framer protocol_codec phone_server phone_socket ble_link)
add_executable(test_${t} tests/adapters/phone/test_${t}.cpp)
set_target_properties(test_${t} PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/tests)
target_link_libraries(test_${t} dlidar_phone nlohmann_json)
add_test(NAME ${t} COMMAND test_${t})
endforeach()
target_compile_definitions(test_protocol_codec PRIVATE DLIDAR_SOURCE_DIR="${PROJECT_SOURCE_DIR}")

# Domain unit tests (src/domain only, dlidar_core).
foreach(t axis_map point_filter passage)
add_executable(test_${t} tests/domain/test_${t}.cpp)
set_target_properties(test_${t} PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR}/tests)
target_link_libraries(test_${t} dlidar_core)
add_test(NAME ${t} COMMAND test_${t})
endforeach()

# Layer dependency rule (docs/architecture.md); --self-test checks the checker.
find_package(Python3 COMPONENTS Interpreter)
if(Python3_Interpreter_FOUND)
add_test(NAME architecture COMMAND ${Python3_EXECUTABLE} -I ${PROJECT_SOURCE_DIR}/tools/check_architecture.py --strict ${PROJECT_SOURCE_DIR}/src)
add_test(NAME architecture_selftest COMMAND ${Python3_EXECUTABLE} -I ${PROJECT_SOURCE_DIR}/tools/check_architecture.py --self-test)
# The scanner's installer (installer/) in a temporary folder, no system change.
add_test(NAME install_script COMMAND ${Python3_EXECUTABLE} ${PROJECT_SOURCE_DIR}/tests/installer/test_install_script.py)
set_tests_properties(install_script PROPERTIES PROCESSORS 3)
endif()
