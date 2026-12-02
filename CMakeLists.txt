add_executable(heartsim main.c)
target_link_libraries(heartsim freewili2_bsp onewili_fwgui)
# RGB_LEDS (zone 10) powers the ESP32's RGB LED, flashed on each beat.
# The ESP32's own rail (zone 5) has no POWER_ZONES name and is requested in
# main.c. The ESP32 half (esp32/, an ESP-IDF project) is bundled into the UF2
# when FW2_ESP32_APP_heartsim names its build folder:
#   cmake -B build -DFW2_ESP32_APP_heartsim=<abs path>/apps/heartsim/esp32/build
fw2_display_app(heartsim
    POWER_ZONES DISPLAY RGB_LEDS
    VERSION 002
    DESCRIPTION "BLE heart rate monitor simulator: standard Heart Rate Service on the ESP32, ECG and controls on the display")
