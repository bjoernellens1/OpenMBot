add_library(usermod_openmbot_core INTERFACE)
target_sources(usermod_openmbot_core INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}/native_core.c
    ${CMAKE_CURRENT_LIST_DIR}/drivers/mbuild.c
    ${CMAKE_CURRENT_LIST_DIR}/native_link.c
)
target_compile_definitions(usermod_openmbot_core INTERFACE
    OPENMBOT_NATIVE_LINK=1
    MICROPY_ESP_IDF_ENTRY=openmbot_micropython_main
    OPENMBOT_CORE_UART2=1
)
target_include_directories(usermod_openmbot_core INTERFACE ${CMAKE_CURRENT_LIST_DIR} ${CMAKE_CURRENT_LIST_DIR}/drivers)
target_link_libraries(usermod INTERFACE usermod_openmbot_core)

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

# This profile only exports a memory setpoint for the QEMU witness.
if("$ENV{OPENMBOT_SIM_MOTION}" STREQUAL "1")
    target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_SIM_MOTION=1)
    target_sources(usermod_openmbot_core INTERFACE ${CMAKE_CURRENT_LIST_DIR}/motion.c)
endif()

# Connected can expose read-only Link and OTA without enabling any motor service.
if("$ENV{OPENMBOT_LINK_TCP}" STREQUAL "1")
    if(NOT "$ENV{OPENMBOT_CONNECTED}" STREQUAL "1")
        message(FATAL_ERROR "OPENMBOT_LINK_TCP requires OPENMBOT_CONNECTED")
    endif()
    target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_LINK_TCP=1)
    list(APPEND MICROPY_CPP_DEF_EXTRA OPENMBOT_LINK_TCP=1)
    target_sources(usermod_openmbot_core INTERFACE
        ${CMAKE_CURRENT_LIST_DIR}/native_link_tcp.c
        ${CMAKE_CURRENT_LIST_DIR}/native_ota.c)
endif()

if("$ENV{OPENMBOT_SIM_RECORDING}" STREQUAL "1")
    target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_SIM_RECORDING=1)
    target_sources(usermod_openmbot_core INTERFACE ${CMAKE_CURRENT_LIST_DIR}/recording.c)
    if("$ENV{OPENMBOT_SIM_RECORDING_ALLOC_FAIL}" STREQUAL "1")
        target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_SIM_RECORDING_ALLOC_FAIL=1)
    endif()
    if("$ENV{OPENMBOT_SIM_RECORDING_TEST_DELAY}" STREQUAL "1")
        target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_SIM_RECORDING_TEST_DELAY=1)
    endif()
endif()
