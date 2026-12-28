idf_component_register(SRCS "src/hal_init.c" "src/hal_i2c.c"
                       INCLUDE_DIRS "." "inc"
                       REQUIRES esp_driver_i2c esp_driver_gpio log 00_common)
