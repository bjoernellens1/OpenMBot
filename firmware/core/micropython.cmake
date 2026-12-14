add_library(usermod_openmbot_core INTERFACE)
target_sources(usermod_openmbot_core INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}/native_core.c
    ${CMAKE_CURRENT_LIST_DIR}/mbuild.c
    ${CMAKE_CURRENT_LIST_DIR}/native_link.c
)
target_compile_definitions(usermod_openmbot_core INTERFACE
    OPENMBOT_NATIVE_LINK=1
    MICROPY_ESP_IDF_ENTRY=openmbot_micropython_main
    OPENMBOT_CORE_UART2=1
)
target_include_directories(usermod_openmbot_core INTERFACE ${CMAKE_CURRENT_LIST_DIR})
target_link_libraries(usermod INTERFACE usermod_openmbot_core)

if(CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS AND NOT CONFIG_FREERTOS_USE_TICKLESS_IDLE)
    target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_SLEEP_PROFILE=1)
    list(APPEND MICROPY_CPP_DEF_EXTRA OPENMBOT_SLEEP_PROFILE=1)
    target_link_options(usermod_openmbot_core INTERFACE "LINKER:--wrap=esp_light_sleep_start")
endif()

if("$ENV{OPENMBOT_SIM_IMU}" STREQUAL "1")
    target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_SIM_IMU=1)
    list(APPEND MICROPY_CPP_DEF_EXTRA OPENMBOT_SIM_IMU=1)
    target_sources(usermod_openmbot_core INTERFACE ${CMAKE_CURRENT_LIST_DIR}/imu.c)
endif()

set(openmbot_placement "$ENV{OPENMBOT_SIM_PLACEMENT}")
if(NOT openmbot_placement STREQUAL "")
    if(NOT openmbot_placement MATCHES "^S[123]$" OR
            NOT "$ENV{OPENMBOT_SIM_MOTION}" STREQUAL "1" OR
            NOT "$ENV{OPENMBOT_SIM_RECORDING}" STREQUAL "1")
        message(FATAL_ERROR "OPENMBOT_SIM_PLACEMENT requires S1, S2 or S3 with simulated motion and recording")
    endif()
    target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_SIM_PLACEMENT=1)
    list(APPEND MICROPY_CPP_DEF_EXTRA OPENMBOT_SIM_PLACEMENT=1)
    set(openmbot_ekf_dir ${CMAKE_CURRENT_LIST_DIR}/../feasibility/planar_ekf)
    target_sources(usermod_openmbot_core INTERFACE
        ${CMAKE_CURRENT_LIST_DIR}/odometry.c
        ${openmbot_ekf_dir}/planar_ekf.c
    )
    target_include_directories(usermod_openmbot_core INTERFACE ${openmbot_ekf_dir})
    set_source_files_properties(${openmbot_ekf_dir}/planar_ekf.c PROPERTIES COMPILE_OPTIONS "-ffp-contract=off")
    if(openmbot_placement STREQUAL "S1")
        target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_CONTROL_CORE=0)
    else()
        target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_CONTROL_CORE=1)
    endif()
    if(openmbot_placement STREQUAL "S3")
        target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_RECORDER_CORE=tskNO_AFFINITY)
    endif()
endif()

# This profile only exports a memory setpoint for the QEMU witness.
if("$ENV{OPENMBOT_SIM_MOTION}" STREQUAL "1")
    target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_SIM_MOTION=1)
    list(APPEND MICROPY_CPP_DEF_EXTRA OPENMBOT_SIM_MOTION=1)
    target_sources(usermod_openmbot_core INTERFACE ${CMAKE_CURRENT_LIST_DIR}/motion.c)
endif()

if("$ENV{OPENMBOT_SIM_STANDBY}" STREQUAL "1")
    if(NOT "$ENV{OPENMBOT_SIM_MOTION}" STREQUAL "1")
        message(FATAL_ERROR "OPENMBOT_SIM_STANDBY requires the emulated motion authority")
    endif()
    target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_SIM_STANDBY=1)
    list(APPEND MICROPY_CPP_DEF_EXTRA OPENMBOT_SIM_STANDBY=1)
endif()

if("$ENV{OPENMBOT_SIM_RTC_WDT}" STREQUAL "1")
    if(NOT "$ENV{OPENMBOT_SIM_MOTION}" STREQUAL "1")
        message(FATAL_ERROR "OPENMBOT_SIM_RTC_WDT requires the emulated motion authority")
    endif()
    target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_SIM_RTC_WDT=1)
    list(APPEND MICROPY_CPP_DEF_EXTRA OPENMBOT_SIM_RTC_WDT=1)
endif()

if("$ENV{OPENMBOT_SIM_RECORDING}" STREQUAL "1")
    target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_SIM_RECORDING=1)
    list(APPEND MICROPY_CPP_DEF_EXTRA OPENMBOT_SIM_RECORDING=1)
    target_sources(usermod_openmbot_core INTERFACE ${CMAKE_CURRENT_LIST_DIR}/recording.c)
    if("$ENV{OPENMBOT_SIM_RECORDING_ALLOC_FAIL}" STREQUAL "1")
        target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_SIM_RECORDING_ALLOC_FAIL=1)
    endif()
    if("$ENV{OPENMBOT_SIM_RECORDING_TEST_DELAY}" STREQUAL "1")
        target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_SIM_RECORDING_TEST_DELAY=1)
    endif()
endif()
