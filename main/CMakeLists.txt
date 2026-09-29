file(GLOB_RECURSE srcs "src/*.c")

idf_component_register(SRCS "${srcs}"
                       PRIV_REQUIRES bt nvs_flash esp_driver_gpio  esp_driver_ledc esp_adc driver
                       INCLUDE_DIRS "./include"
                       "./include/app"
                       "./include/driver"
                       "./include/control"
                       "./include/ble"
                       "./include/test")
                       
