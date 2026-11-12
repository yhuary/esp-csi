
# The following lines of boilerplate have to be in this exact order for CMake.
cmake_minimum_required(VERSION 3.16)
add_compile_options(-fdiagnostics-color=always)

# (Not part of the boilerplate)
# This example uses an extra component for common functions such as Wi-Fi and Ethernet connection.
set(EXTRA_COMPONENT_DIRS $ENV{IDF_PATH}/examples/common_components/protocol_examples_common)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

message("EXTRA_COMPONENT_DIRS: " ${EXTRA_COMPONENT_DIRS})

get_filename_component(CURDIR "${CMAKE_CURRENT_SOURCE_DIR}" NAME)
project(${CURDIR})

git_describe(PROJECT_VERSION ${COMPONENT_DIR})
message("Project commit: " ${PROJECT_VERSION})
