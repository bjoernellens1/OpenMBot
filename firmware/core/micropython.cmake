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

# This profile only exports a memory setpoint for the QEMU witness.
if("$ENV{OPENMBOT_SIM_MOTION}" STREQUAL "1")
    target_compile_definitions(usermod_openmbot_core INTERFACE OPENMBOT_SIM_MOTION=1)
    target_sources(usermod_openmbot_core INTERFACE ${CMAKE_CURRENT_LIST_DIR}/motion.c)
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
