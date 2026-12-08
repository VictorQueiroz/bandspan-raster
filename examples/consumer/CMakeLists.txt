cmake_minimum_required(VERSION 3.25)
project(ContourExample LANGUAGES C CXX)

set(CONTOUR_SCAN_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/vendor/bandspan-raster"
    CACHE PATH "Path to the Bandspan Raster checkout")
add_subdirectory("${CONTOUR_SCAN_SOURCE_DIR}" contour-scan EXCLUDE_FROM_ALL)

add_executable(draw_outline main.cpp)
target_compile_features(draw_outline PRIVATE cxx_std_23)
target_link_libraries(draw_outline PRIVATE contour_scan)
