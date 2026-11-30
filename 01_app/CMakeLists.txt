idf_component_register(SRCS "app_init.c" "app_tasks.c" "app_key.c" "app_ws2812.c"
                       INCLUDE_DIRS "."
                       REQUIRES 02_service 03_middleware 04_bsp 05_hal 00_common)
