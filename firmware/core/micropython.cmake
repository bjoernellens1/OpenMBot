add_library(usermod_openmbot_core INTERFACE)
target_sources(usermod_openmbot_core INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}/native_core.c
    ${CMAKE_CURRENT_LIST_DIR}/mbuild.c
)
target_compile_definitions(usermod_openmbot_core INTERFACE
    MICROPY_ESP_IDF_ENTRY=openmbot_micropython_main
    OPENMBOT_CORE_UART2=1
)
target_link_libraries(usermod INTERFACE usermod_openmbot_core)
