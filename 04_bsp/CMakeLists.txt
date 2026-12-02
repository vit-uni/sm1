file(GLOB bsp_srcs "src/*.c" "src/chip/*.c" "src/board/*.c")

idf_component_register(SRCS ${bsp_srcs}
                       INCLUDE_DIRS "." "inc" "inc/chip" "inc/board"
                       REQUIRES 05_hal 00_common
                                esp_driver_gpio esp_driver_ledc esp_driver_rmt esp_driver_i2c esp_adc driver
                                esp_rom)

# sm0 的 driver/bsp_motor.c、driver/bsp_ir_safety.c、driver/bsp_motor.h 直接引用 02_service 的
# service_motion_mode.h，与 02_service 形成互相引用。ESP-IDF 不允许组件 REQUIRES 成环，
# 因此这里只补 include 路径，不改动 sm0 源码。
target_include_directories(${COMPONENT_LIB} PUBLIC "${CMAKE_CURRENT_LIST_DIR}/../02_service/inc"
                                                  "${CMAKE_CURRENT_LIST_DIR}/../02_service/inc/motion")
