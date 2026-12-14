# 测试专用组件（原 sm0 main/src/test），产品路径不应引用。
# 注意：当前 03_middleware/ble/middleware_gatt_svc.c 仍直接调用 test_ab_*（sm0 遗留耦合），
# 因此本组件暂时必须参与编译；待 BLE 层剥离测试命令后才可关闭。
idf_component_register(SRCS "test_ab.c"
                       INCLUDE_DIRS "."
                       REQUIRES 04_bsp 00_common)
