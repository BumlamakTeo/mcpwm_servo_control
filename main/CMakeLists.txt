idf_component_register(SRCS "mcpwm_servo_control_example_main.c"
                       PRIV_REQUIRES esp_driver_mcpwm esp_driver_usb_serial_jtag
                       INCLUDE_DIRS ".")
