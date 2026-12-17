cmake_minimum_required(VERSION 3.20)
project(flow_navigation VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)
include(cmake/Sources.cmake)
add_library(flow_navigation::flow_navigation ALIAS flow_navigation)
target_compile_features(flow_navigation PUBLIC cxx_std_20)
target_include_directories(flow_navigation PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
# The installed static archive may be linked into a host's shared plugin/module.
# Request PIC here rather than depending on a development toolchain's defaults.
set_target_properties(flow_navigation PROPERTIES CXX_EXTENSIONS OFF POSITION_INDEPENDENT_CODE ON)

if(MSVC)
    target_compile_options(flow_navigation PRIVATE /W4 /permissive-)
else()
    target_compile_options(flow_navigation PRIVATE -Wall -Wextra -Wpedantic -Wconversion -Wshadow)
endif()
