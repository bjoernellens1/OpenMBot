# Replaces the btstack_config component shipped with the BTstack ESP32 port (same name, listed later
# in EXTRA_COMPONENT_DIRS, so it wins): Classic + LE HID host only, small HCI buffers.
idf_component_register(INCLUDE_DIRS "include")
