file(GLOB bsp_srcs "src/*.c" "src/chip/*.c" "src/board/*.c")

idf_component_register(SRCS ${bsp_srcs}
                       INCLUDE_DIRS "." "inc" "inc/chip" "inc/board"
                       REQUIRES 05_hal 00_common
                                esp_driver_gpio esp_driver_ledc esp_driver_rmt esp_driver_i2c esp_adc driver
                                esp_rom)
