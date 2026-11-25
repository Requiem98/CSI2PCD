cmake_minimum_required(VERSION 3.16)

if(NOT DEFINED SAT_ID)
    set(SAT_ID 1 CACHE STRING "Satellite Node ID (1, 2, or 3)")
    message(STATUS "SAT_ID not specified; defaulting to SAT_ID=${SAT_ID}")
endif()

if(NOT (SAT_ID STREQUAL "1" OR SAT_ID STREQUAL "2" OR SAT_ID STREQUAL "3"))
    message(FATAL_ERROR "SAT_ID must be 1, 2, or 3 (got '${SAT_ID}')")
endif()

set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../components")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(sat_node)
