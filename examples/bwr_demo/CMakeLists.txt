cmake_minimum_required(VERSION 3.22)

# The driver is the root folder of this repository
list(APPEND EXTRA_COMPONENT_DIRS "../..")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

project(bwr_demo)
