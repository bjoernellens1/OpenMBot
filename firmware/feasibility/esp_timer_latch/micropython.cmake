add_library(usermod_native_timer_latch INTERFACE)
target_sources(usermod_native_timer_latch INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}/native_timer_latch.c
)
target_link_libraries(usermod INTERFACE usermod_native_timer_latch)
