# ESP-IDF project: C5 Corvette J1850 VPW -> CAN bridge, ESP32-WROOM-32E side.
cmake_minimum_required(VERSION 3.22)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# Build only the components main/ needs: much faster than all of ESP-IDF
idf_build_set_property(MINIMAL_BUILD ON)
project(j1850_can_bridge_esp32)
