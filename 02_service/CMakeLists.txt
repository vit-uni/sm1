# 显式列出源文件：不用 file(GLOB)，避免新增 .c 后 CMake 不重新配置
# 导致 "undefined reference"（ESP-IDF 的 component 脚本模式不支持 CONFIGURE_DEPENDS）
set(service_srcs
    "src/service_init.c"
    "src/bat/service_bat_mgr.c"
    "src/bat/service_bat_soc.c"
    "src/motion/axis_ef.c"
    "src/motion/jog.c"
    "src/motion/service_motion_mode.c"
    "src/motion/service_motor_boost.c"
    "src/temp/fan_ntc.c"
    "src/hall/hall_report.c"
    "src/speed/speed_report.c")

idf_component_register(SRCS ${service_srcs}
                       INCLUDE_DIRS "." "inc" "inc/bat" "inc/motion" "inc/temp" "inc/hall" "inc/speed"
                       REQUIRES 04_bsp 00_common nvs_flash esp_timer esp_adc)

# sm0 的 control/service_motion_mode.c 直接引用 03_middleware 的 middleware_gatt_svc.h（上报运动状态），
# 与 03_middleware 形成互相引用。ESP-IDF 不允许组件 REQUIRES 成环，
# 因此这里只补 include 路径，不改动 sm0 源码。
target_include_directories(${COMPONENT_LIB} PUBLIC "${CMAKE_CURRENT_LIST_DIR}/../03_middleware/inc")
