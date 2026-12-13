add_library(usermod_rust_probe INTERFACE)
target_sources(usermod_rust_probe INTERFACE
    "${CMAKE_CURRENT_LIST_DIR}/mod_rust_probe.c"
)
target_link_libraries(usermod_rust_probe INTERFACE
    "${CMAKE_CURRENT_LIST_DIR}/libopenmbot_rust_probe.a"
)
target_link_libraries(usermod INTERFACE usermod_rust_probe)
