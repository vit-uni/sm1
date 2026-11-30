cmake_minimum_required(VERSION 3.16)

set(EXTRA_COMPONENT_DIRS
    00_common
    01_app
    01_app/main
    02_service
    03_middleware
    04_bsp
    05_hal
    06_test
)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(sm1)
