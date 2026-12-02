file(GLOB service_srcs "src/*.c" "src/bat/*.c" "src/motion/*.c")

idf_component_register(SRCS ${service_srcs}
                       INCLUDE_DIRS "." "inc" "inc/bat" "inc/motion"
                       REQUIRES 04_bsp 00_common)

# sm0 的 control/service_motion_mode.c 直接引用 03_middleware 的 middleware_gatt_svc.h（上报运动状态），
# 与 03_middleware 形成互相引用。ESP-IDF 不允许组件 REQUIRES 成环，
# 因此这里只补 include 路径，不改动 sm0 源码。
target_include_directories(${COMPONENT_LIB} PUBLIC "${CMAKE_CURRENT_LIST_DIR}/../03_middleware/inc")
