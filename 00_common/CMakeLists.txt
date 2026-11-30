# 共享公共头文件组件（原 sm0 main/include/common.h），只有头文件，无源文件。
idf_component_register(INCLUDE_DIRS "."
                       REQUIRES bt nvs_flash esp_timer)
