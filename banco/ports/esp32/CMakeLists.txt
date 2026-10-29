# Banco de pruebas en el ESP32 (ESP-IDF). Un build por PG_N:
#   idf.py -B build/N21 -DPG_N=21 -DRUNS=10 -DSDKCONFIG=build/N21/sdkconfig build
# (lo hace tools/run_board.sh esp32).
cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
project(banco)
