cmake_minimum_required(VERSION 3.13)

# Set board type to pico_w BEFORE including SDK
set(PICO_BOARD pico_w)

# Standalone build only; when added from the repo root the SDK is imported/initialised once there.
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_LIST_DIR)
    include(${CMAKE_CURRENT_LIST_DIR}/../../pico_sdk_import.cmake)
    project(mecanum_robot C CXX ASM)
    set(CMAKE_C_STANDARD 11)
    set(CMAKE_CXX_STANDARD 17)
    pico_sdk_init()
endif()

# Reuse the ESP32 encoder's contract/CRC without changing its UART format.
set(CAMERA_RECEIVER_SOURCES
    src/camera_protocol.c
    src/camera_uart.c
    ../esp32_s3_vision/main/vision_frame.c
)

add_executable(mecanum_robot
    src/main.c
    src/motor_driver.c
    src/motor_manual.c
    src/motor_auto.c
    src/motor_heading.c
    src/motor_safety.c
    src/motor_arm_claw.c
    src/motor_control.c          # Subsystem 6 Motion Control logic
    src/motor_hw.c               # Subsystem 6 L298N / arm / claw pins
    src/wifi_mqtt.c
    src/mqtt_publish_policy.c
    src/uart_protocol.c
    src/safety_interlock.c
    src/mission_control.c
    src/travel_leg.c
    src/target_selector.c
    src/onboard_drive.c
    src/onboard_dfs.c
    src/route_planner.c          # Subsystem 4 shortest route (NAVIGATE_TO)
    src/speed_calibration.c      # CAL_SPEED: leg speed from front ToF
    src/camera_telemetry.c
    src/camera_map.c
    src/rover_map.c
    src/mqtt_binary.c
    ${CAMERA_RECEIVER_SOURCES}
)

target_include_directories(mecanum_robot PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/include
    ${CMAKE_CURRENT_LIST_DIR}/../esp32_s3_vision/main
)

# Subsystem 6: allow manual moves while the Sensor Pico heading is missing or
# late (heading hold then pauses). Set to 0 once heading arrives every 50 ms.
target_compile_definitions(mecanum_robot PRIVATE MC_ALLOW_MANUAL_WITHOUT_HEADING=1)
# The Sensor Pico currently sends about 4 packets/s (not 20), so a heading is
# up to ~250 ms old between packets. Allow 600 ms before "heading too old"
# stops an auto move. Back to 150 once the Sensor Pico sends at 20 Hz.
target_compile_definitions(mecanum_robot PRIVATE MC_HEADING_STALE_MS=600u)

# Opt in for a separate USB-serial diagnostic build; normal firmware is unchanged.
option(ROVER_MQTT_DIAGNOSTICS "Report network timing and MQTT publication counters over USB" OFF)
target_compile_definitions(mecanum_robot PRIVATE ROVER_MQTT_DIAGNOSTICS=$<BOOL:${ROVER_MQTT_DIAGNOSTICS}>)

target_link_libraries(mecanum_robot
    pico_stdlib
    pico_rand
    pico_cyw43_arch_lwip_poll    # WiFi + lwIP for Pico W
    hardware_pwm
    hardware_gpio
    hardware_uart
    pico_lwip_mqtt               # MQTT support
)

# Enable USB output, disable UART output
pico_enable_stdio_usb(mecanum_robot 1)
pico_enable_stdio_uart(mecanum_robot 0)

pico_add_extra_outputs(mecanum_robot)

# Flash this image for a receive/print test without Wi-Fi, MQTT or motor setup.
add_executable(camera_uart_monitor camera_monitor/main.c ${CAMERA_RECEIVER_SOURCES})
target_include_directories(camera_uart_monitor PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/include
    ${CMAKE_CURRENT_LIST_DIR}/../esp32_s3_vision/main
)
target_link_libraries(camera_uart_monitor pico_stdlib hardware_uart)
pico_enable_stdio_usb(camera_uart_monitor 1)
pico_enable_stdio_uart(camera_uart_monitor 0)
pico_add_extra_outputs(camera_uart_monitor)

include(${CMAKE_CURRENT_LIST_DIR}/../barr_c.cmake)
barr_c_target(mecanum_robot)
barr_c_target(camera_uart_monitor)
