add_library(usermod_openmbot_core INTERFACE)
target_sources(usermod_openmbot_core INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}/native_core.c
    ${CMAKE_CURRENT_LIST_DIR}/debug_gates.c
    ${CMAKE_CURRENT_LIST_DIR}/drivers/mbuild.c
    ${CMAKE_CURRENT_LIST_DIR}/drivers/mbuild_frames.c
    ${CMAKE_CURRENT_LIST_DIR}/drivers/mbuild_engine.c
    ${CMAKE_CURRENT_LIST_DIR}/drivers/drivers.c
    ${CMAKE_CURRENT_LIST_DIR}/drivers/ultrasonic.c
    ${CMAKE_CURRENT_LIST_DIR}/drivers/quad_color.c
    ${CMAKE_CURRENT_LIST_DIR}/drivers/shield_motor.c
    ${CMAKE_CURRENT_LIST_DIR}/native_link.c
    ${CMAKE_CURRENT_LIST_DIR}/uart0_pm.c
    ${CMAKE_CURRENT_LIST_DIR}/uart0_pm_logic.c
    ${CMAKE_CURRENT_LIST_DIR}/presentation.c
    ${CMAKE_CURRENT_LIST_DIR}/events.c
    ${CMAKE_CURRENT_LIST_DIR}/event_ring.c
)
target_compile_definitions(usermod_openmbot_core INTERFACE
    OPENMBOT_NATIVE_LINK=1
    MICROPY_ESP_IDF_ENTRY=openmbot_micropython_main
    OPENMBOT_CORE_UART2=1
)
target_include_directories(usermod_openmbot_core INTERFACE ${CMAKE_CURRENT_LIST_DIR} ${CMAKE_CURRENT_LIST_DIR}/drivers $ENV{IDF_PATH}/components/esp_pm/include)
target_link_libraries(usermod INTERFACE usermod_openmbot_core)

foreach(calibration IN ITEMS OPENMBOT_ODOMETRY_TRACK_MM OPENMBOT_GYRO_YAW_SCALE)
    if(NOT "$ENV{${calibration}}" STREQUAL "")
        set(value "$ENV{${calibration}}")
        if(NOT value MATCHES "^[0-9]+([.][0-9]+)?$")
            message(FATAL_ERROR "${calibration} must be a positive decimal number")
        endif()
        if((calibration STREQUAL "OPENMBOT_ODOMETRY_TRACK_MM" AND (value LESS 90 OR value GREATER 145))
            OR (calibration STREQUAL "OPENMBOT_GYRO_YAW_SCALE" AND (value LESS 0.85 OR value GREATER 1.15)))
            message(FATAL_ERROR "${calibration} is outside the mBot2 calibration range")
        endif()
        target_compile_definitions(usermod_openmbot_core INTERFACE "${calibration}=${value}")
    endif()
endforeach()

if(NOT "$ENV{OPENMBOT_IMU_ACCEL_FS_G}" STREQUAL "")
    set(value "$ENV{OPENMBOT_IMU_ACCEL_FS_G}")
    if(NOT value MATCHES "^(2|4|8|16)$")
        message(FATAL_ERROR "OPENMBOT_IMU_ACCEL_FS_G must be one of 2, 4, 8, or 16")
    endif()
    target_compile_definitions(usermod_openmbot_core INTERFACE "OPENMBOT_IMU_ACCEL_FS_G=${value}")
endif()

if(NOT "$ENV{OPENMBOT_IMU_ODR_HZ}" STREQUAL "")
    set(value "$ENV{OPENMBOT_IMU_ODR_HZ}")
    if(NOT value MATCHES "^(200|250|333|500|1000)$")
        message(FATAL_ERROR "OPENMBOT_IMU_ODR_HZ must be one of 200, 250, 333, 500, or 1000")
    endif()
    target_compile_definitions(usermod_openmbot_core INTERFACE "OPENMBOT_IMU_ODR_HZ=${value}")
endif()

if("$ENV{OPENMBOT_SIM_ODOMETRY}" STREQUAL "1")
    if(NOT "$ENV{OPENMBOT_SIM_MOTION}" STREQUAL "1")
        message(FATAL_ERROR "OPENMBOT_SIM_ODOMETRY requires simulated motion")
    endif()
    target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_SIM_ODOMETRY=1)
    list(APPEND MICROPY_CPP_DEF_EXTRA OPENMBOT_SIM_ODOMETRY=1)
    set(openmbot_ekf_dir ${CMAKE_CURRENT_LIST_DIR}/../feasibility/planar_ekf)
    target_sources(usermod_openmbot_core INTERFACE
        ${CMAKE_CURRENT_LIST_DIR}/odometry.c
        ${openmbot_ekf_dir}/planar_ekf.c
    )
    target_include_directories(usermod_openmbot_core INTERFACE ${openmbot_ekf_dir})
    set_source_files_properties(${openmbot_ekf_dir}/planar_ekf.c PROPERTIES COMPILE_OPTIONS "-ffp-contract=off")
endif()

if("$ENV{OPENMBOT_MOTION}" STREQUAL "1" AND "$ENV{OPENMBOT_SIM_MOTION}" STREQUAL "1")
    message(FATAL_ERROR "OPENMBOT_MOTION and OPENMBOT_SIM_MOTION are mutually exclusive")
endif()

if("$ENV{OPENMBOT_TURN_CONTROL}" STREQUAL "1")
    if(NOT "$ENV{OPENMBOT_MOTION}" STREQUAL "1"
        OR "$ENV{OPENMBOT_ESTIMATION}" STREQUAL "0" OR "$ENV{OPENMBOT_BOARD_IO}" STREQUAL "0")
        message(FATAL_ERROR "OPENMBOT_TURN_CONTROL requires physical motion and the onboard pose and IMU")
    endif()
    target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_TURN_CONTROL=1)
    target_sources(usermod_openmbot_core INTERFACE ${CMAKE_CURRENT_LIST_DIR}/turn_logic.c)
endif()

# Physical profile: motion.c drives the shield through the UART2 acquisition task.
if("$ENV{OPENMBOT_MOTION}" STREQUAL "1")
    target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_MOTION=1)
    list(APPEND MICROPY_CPP_DEF_EXTRA OPENMBOT_MOTION=1)  # qstr scan must see native_core.status()
    target_sources(usermod_openmbot_core INTERFACE ${CMAKE_CURRENT_LIST_DIR}/motion.c)
    # Continuous wheel-only odometry, estimate history and RAM sensor recorder (docs/MAVLINK.md).
    if(NOT "$ENV{OPENMBOT_ESTIMATION}" STREQUAL "0")
        target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_ESTIMATION=1)
        list(APPEND MICROPY_CPP_DEF_EXTRA OPENMBOT_ESTIMATION=1)
        target_sources(usermod_openmbot_core INTERFACE
            ${CMAKE_CURRENT_LIST_DIR}/estimation.c
            ${CMAKE_CURRENT_LIST_DIR}/attitude_logic.c
            ${CMAKE_CURRENT_LIST_DIR}/history.c
            ${CMAKE_CURRENT_LIST_DIR}/recording.c)
        target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_HISTORY=1)
        list(APPEND MICROPY_CPP_DEF_EXTRA OPENMBOT_HISTORY=1)
        # Edge / cliff guard (docs/EDGE.md): colour sensor, 6D pose and free fall stop the motion authority.
        if(NOT "$ENV{OPENMBOT_EDGE}" STREQUAL "0")
            target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_EDGE=1)
            list(APPEND MICROPY_CPP_DEF_EXTRA OPENMBOT_EDGE=1)
            target_sources(usermod_openmbot_core INTERFACE
                ${CMAKE_CURRENT_LIST_DIR}/edge.c
                ${CMAKE_CURRENT_LIST_DIR}/edge_logic.c)
        endif()
    endif()
    # CyberPi I2C bus owner and LED PWM task (docs/LED.md); on by default for hardware.
    if(NOT "$ENV{OPENMBOT_BOARD_IO}" STREQUAL "0")
        target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_BOARD_IO=1)
        list(APPEND MICROPY_CPP_DEF_EXTRA OPENMBOT_BOARD_IO=1)
        target_sources(usermod_openmbot_core INTERFACE ${CMAKE_CURRENT_LIST_DIR}/drivers/board_io.c)
    endif()
    # Speaker, microphone, tone synthesizer and speech stream (docs/AUDIO.md); on by default for hardware.
    if(NOT "$ENV{OPENMBOT_AUDIO}" STREQUAL "0")
        target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_AUDIO=1)
        list(APPEND MICROPY_CPP_DEF_EXTRA OPENMBOT_AUDIO=1)
        target_sources(usermod_openmbot_core INTERFACE
            ${CMAKE_CURRENT_LIST_DIR}/drivers/audio.c
            ${CMAKE_CURRENT_LIST_DIR}/drivers/audio_synth.c)
        if("$ENV{OPENMBOT_LINK_TCP}" STREQUAL "1")
            target_sources(usermod_openmbot_core INTERFACE ${CMAKE_CURRENT_LIST_DIR}/audio_stream.c)
        endif()
    endif()
    # Onboard IMU gyro/accel on the board_io bus; feeds gyro-only and fused odometry.
    if(NOT "$ENV{OPENMBOT_ESTIMATION}" STREQUAL "0" AND NOT "$ENV{OPENMBOT_BOARD_IO}" STREQUAL "0")
        target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_IMU=1)
        list(APPEND MICROPY_CPP_DEF_EXTRA OPENMBOT_IMU=1)
        target_sources(usermod_openmbot_core INTERFACE ${CMAKE_CURRENT_LIST_DIR}/drivers/imu.c
            ${CMAKE_CURRENT_LIST_DIR}/stuck.c ${CMAKE_CURRENT_LIST_DIR}/stuck_logic.c)
    endif()
    # Power manager (docs/POWER.md): 100 ms policy loop applying ACTIVE/IDLE/STANDBY/DEEP.
    # On by default for the hardware profile; OPENMBOT_POWER=0 disables it.
    if(NOT "$ENV{OPENMBOT_POWER}" STREQUAL "0")
        target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_POWER=1)
        list(APPEND MICROPY_CPP_DEF_EXTRA OPENMBOT_POWER=1)
        target_sources(usermod_openmbot_core INTERFACE
            ${CMAKE_CURRENT_LIST_DIR}/power.c
            ${CMAKE_CURRENT_LIST_DIR}/power_policy.c)
    endif()
    # Full system reset, shield recovery and per-peripheral power control (docs/POWER.md); on by default for
    # the hardware profile, OPENMBOT_HW=0 disables.
    if(NOT "$ENV{OPENMBOT_HW}" STREQUAL "0")
        target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_HW=1)
        list(APPEND MICROPY_CPP_DEF_EXTRA OPENMBOT_HW=1)
        target_sources(usermod_openmbot_core INTERFACE
            ${CMAKE_CURRENT_LIST_DIR}/hw_logic.c
            ${CMAKE_CURRENT_LIST_DIR}/hw_command.c
            ${CMAKE_CURRENT_LIST_DIR}/hw_reset.c
            ${CMAKE_CURRENT_LIST_DIR}/selftest_logic.c
            ${CMAKE_CURRENT_LIST_DIR}/selftest.c
            ${CMAKE_CURRENT_LIST_DIR}/peripherals.c
            ${CMAKE_CURRENT_LIST_DIR}/shield_supervisor.c
            ${CMAKE_CURRENT_LIST_DIR}/power_state.c
            ${CMAKE_CURRENT_LIST_DIR}/power_state_logic.c
            ${CMAKE_CURRENT_LIST_DIR}/chassis_sense.c)
    endif()
endif()

# This profile only exports a memory setpoint for the QEMU witness.
if("$ENV{OPENMBOT_SIM_MOTION}" STREQUAL "1")
    target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_SIM_MOTION=1)
    list(APPEND MICROPY_CPP_DEF_EXTRA OPENMBOT_SIM_MOTION=1)  # qstr scan must see native_core.status()
    target_sources(usermod_openmbot_core INTERFACE ${CMAKE_CURRENT_LIST_DIR}/motion.c)
endif()

# Link over TCP (docs/LINK-TCP.md) drives the same motion authority as the USB Link.
if("$ENV{OPENMBOT_LINK_TCP}" STREQUAL "1")
    if(NOT "$ENV{OPENMBOT_MOTION}" STREQUAL "1" AND NOT "$ENV{OPENMBOT_SIM_MOTION}" STREQUAL "1")
        message(FATAL_ERROR "OPENMBOT_LINK_TCP requires OPENMBOT_MOTION or OPENMBOT_SIM_MOTION")
    endif()
    target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_LINK_TCP=1)
    list(APPEND MICROPY_CPP_DEF_EXTRA OPENMBOT_LINK_TCP=1)
    target_sources(usermod_openmbot_core INTERFACE ${CMAKE_CURRENT_LIST_DIR}/native_link_tcp.c
        ${CMAKE_CURRENT_LIST_DIR}/native_ota.c)

    # MAVLink 2 M1 telemetry over UDP (docs/MAVLINK.md); on with Link TCP, OPENMBOT_MAVLINK=0 disables.
    if(NOT "$ENV{OPENMBOT_MAVLINK}" STREQUAL "0")
        target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_MAVLINK=1)
        list(APPEND MICROPY_CPP_DEF_EXTRA OPENMBOT_MAVLINK=1)
        target_sources(usermod_openmbot_core INTERFACE ${CMAKE_CURRENT_LIST_DIR}/native_mavlink.c
            ${CMAKE_CURRENT_LIST_DIR}/checkin.c
            ${CMAKE_CURRENT_LIST_DIR}/native_mavlink_cmd.c)
    endif()
endif()

if("$ENV{OPENMBOT_SIM_RECORDING}" STREQUAL "1")
    target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_SIM_RECORDING=1)
    target_sources(usermod_openmbot_core INTERFACE ${CMAKE_CURRENT_LIST_DIR}/recording.c
        ${CMAKE_CURRENT_LIST_DIR}/history.c)
    target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_HISTORY=1)
    list(APPEND MICROPY_CPP_DEF_EXTRA OPENMBOT_HISTORY=1)
    if("$ENV{OPENMBOT_SIM_RECORDING_ALLOC_FAIL}" STREQUAL "1")
        target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_SIM_RECORDING_ALLOC_FAIL=1)
    endif()
    if("$ENV{OPENMBOT_SIM_RECORDING_TEST_DELAY}" STREQUAL "1")
        target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_SIM_RECORDING_TEST_DELAY=1)
    endif()
endif()

# DualShock 4 teleoperation over Bluetooth Classic (docs/GAMEPAD.md). Needs the Bluepad32/BTstack
# IDF components wired by micropython-v1.29.0-gamepad.patch (OPENMBOT_BLUEPAD32_DIR).
if("$ENV{OPENMBOT_GAMEPAD}" STREQUAL "1")
    if(NOT "$ENV{OPENMBOT_MOTION}" STREQUAL "1" OR NOT "$ENV{OPENMBOT_LINK_TCP}" STREQUAL "1")
        message(FATAL_ERROR "OPENMBOT_GAMEPAD requires the physical OPENMBOT_MOTION profile")
    endif()
    target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_GAMEPAD=1)
    list(APPEND MICROPY_CPP_DEF_EXTRA OPENMBOT_GAMEPAD=1)
    target_sources(usermod_openmbot_core INTERFACE ${CMAKE_CURRENT_LIST_DIR}/drivers/gamepad.c)
    # esp_coexist.h (Wi-Fi/Bluetooth airtime preference); the component is linked, only the include path is missing.
    target_include_directories(usermod_openmbot_core INTERFACE $ENV{IDF_PATH}/components/esp_coex/include)
endif()

# Opt-in passive SLAM test release (docs/SLAM.md, "Firmware test release"): OPENMBOT_SLAM=1 in the environment. Off by default; the default
# source list, definitions and objects are unchanged (tests/test_slam_firmware.py). Runtime-disabled at boot, enabled by a signed command.
# The state sits in PSRAM (slam/slam.h SLAM_BSS, needs the sdkconfig.slam fragment, see scripts/build_firmware.sh).
if("$ENV{OPENMBOT_SLAM}" STREQUAL "1")
    if(NOT "$ENV{OPENMBOT_MOTION}" STREQUAL "1" OR NOT "$ENV{OPENMBOT_LINK_TCP}" STREQUAL "1" OR "$ENV{OPENMBOT_MAVLINK}" STREQUAL "0"
        OR "$ENV{OPENMBOT_ESTIMATION}" STREQUAL "0")
        message(FATAL_ERROR "OPENMBOT_SLAM needs the connected profile: physical motion, the estimator and MAVLink over Link TCP")
    endif()
    target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_SLAM=1 SLAM_STATE_IN_PSRAM=1)
    list(APPEND MICROPY_CPP_DEF_EXTRA OPENMBOT_SLAM=1)
    target_sources(usermod_openmbot_core INTERFACE
        ${CMAKE_CURRENT_LIST_DIR}/slam/slam_core.c
        ${CMAKE_CURRENT_LIST_DIR}/slam/slam_pipeline.c
        ${CMAKE_CURRENT_LIST_DIR}/slam/slam_feed.c
        ${CMAKE_CURRENT_LIST_DIR}/slam/slam_svc.c
        ${CMAKE_CURRENT_LIST_DIR}/slam/slam_task.c)
    target_include_directories(usermod_openmbot_core INTERFACE ${CMAKE_CURRENT_LIST_DIR}/slam)
endif()

# Opt-in C99 FP32 H0/H0.4 6D impact estimator kernel & virtual bumper service (off by default; default build unchanged).
if("$ENV{OPENMBOT_IMPACT_H0}" STREQUAL "1")
    target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_IMPACT_H0=1)
    list(APPEND MICROPY_CPP_DEF_EXTRA OPENMBOT_IMPACT_H0=1)
    target_sources(usermod_openmbot_core INTERFACE
        ${CMAKE_CURRENT_LIST_DIR}/impact_h0_fp32.c
        ${CMAKE_CURRENT_LIST_DIR}/virtual_bumper.c)
endif()

# Opt-in C99 FP32 ball-balance student inference kernel (off by default; default build unchanged).
if("$ENV{OPENMBOT_BALL_POLICY}" STREQUAL "1")
    target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_BALL_POLICY=1)
    list(APPEND MICROPY_CPP_DEF_EXTRA OPENMBOT_BALL_POLICY=1)
    target_sources(usermod_openmbot_core INTERFACE ${CMAKE_CURRENT_LIST_DIR}/ball_policy_fp32.c)
endif()
