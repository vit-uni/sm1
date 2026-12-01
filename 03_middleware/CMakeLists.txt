file(GLOB mw_srcs "src/*.c")

idf_component_register(SRCS ${mw_srcs}
                       INCLUDE_DIRS "." "inc"
                       REQUIRES 04_bsp 02_service 06_test 00_common
                                bt nvs_flash esp_timer esp_hw_support)
