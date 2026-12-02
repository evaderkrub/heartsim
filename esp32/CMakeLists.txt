# heartsim, ESP32 half: a standard Bluetooth LE Heart Rate sensor.
# An ESP-IDF (6.0+) project of its own; it is NOT part of the wilibsp build.
#   idf.py -B build -D IDF_TARGET=esp32c5 build
# Never `idf.py flash`: the image reaches the board inside the app's UF2.
cmake_minimum_required(VERSION 3.16)

set(OW_ESP32_DIR "${CMAKE_CURRENT_LIST_DIR}/../../../libs/onewili/esp32")
set(EXTRA_COMPONENT_DIRS "${OW_ESP32_DIR}/components")
set(SDKCONFIG_DEFAULTS "${OW_ESP32_DIR}/sdkconfig.defaults;${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults")

set(PROJECT_VER "2")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(heartsim_esp32)
