# Host (Linux) unit tests for the hardware-independent AirMouse logic.
#   idf.py --preview set-target linux   (first time)
#   idf.py build && ./build/airmouse_host_test.elf
cmake_minimum_required(VERSION 3.22)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
set(COMPONENTS main)
list(APPEND EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../components")
project(airmouse_host_test)
