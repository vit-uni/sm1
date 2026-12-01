idf_component_register(SRCS "src/app_init.c" "src/app_tasks.c" "src/app_key.c" "src/app_ws2812.c"
                       INCLUDE_DIRS "." "inc"
                       REQUIRES 02_service 03_middleware 04_bsp 05_hal 00_common)
