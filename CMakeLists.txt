# Out-of-tree drivers and display code for this keyboard (built when zmk-config is passed as a Zephyr module)
add_subdirectory(drivers)
add_subdirectory_ifdef(CONFIG_ZMK_DISPLAY display)
