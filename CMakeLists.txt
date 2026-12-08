cmake_minimum_required(VERSION 3.25)
project(BandspanRaster VERSION 0.1.0 LANGUAGES C CXX)

include(FetchContent)
find_package(Git REQUIRED)
FetchContent_Declare(polygon_source
  URL https://codeload.github.com/AngusJohnson/Clipper2/tar.gz/21ebba05db8894f0c7217ad35ea518080f324946
  URL_HASH SHA256=897b7ed793b6a0565f7b1d34367f2301e08d541d82aa238b5f4042b701c811dc
  PATCH_COMMAND ${GIT_EXECUTABLE} apply ${CMAKE_CURRENT_SOURCE_DIR}/renderer/intersections.patch
    ${CMAKE_CURRENT_SOURCE_DIR}/renderer/sweep-nodes.patch
  COMMAND ${GIT_EXECUTABLE} apply ${CMAKE_CURRENT_SOURCE_DIR}/renderer/band-sweep.patch
  COMMAND ${GIT_EXECUTABLE} apply ${CMAKE_CURRENT_SOURCE_DIR}/renderer/band-storage.patch
  COMMAND ${GIT_EXECUTABLE} apply ${CMAKE_CURRENT_SOURCE_DIR}/renderer/scan-events.patch
  COMMAND ${GIT_EXECUTABLE} apply ${CMAKE_CURRENT_SOURCE_DIR}/renderer/union-scanlines.patch
  COMMAND ${GIT_EXECUTABLE} apply ${CMAKE_CURRENT_SOURCE_DIR}/renderer/ring-intersections.patch
  COMMAND ${GIT_EXECUTABLE} apply ${CMAKE_CURRENT_SOURCE_DIR}/renderer/active-joins.patch
  COMMAND ${GIT_EXECUTABLE} apply ${CMAKE_CURRENT_SOURCE_DIR}/renderer/projected-scanbeam.patch
  SOURCE_SUBDIR CPP/Clipper2Lib)
FetchContent_MakeAvailable(polygon_source)
set(polygon_dir ${polygon_source_SOURCE_DIR}/CPP/Clipper2Lib)
add_library(contour_polygon STATIC
  ${polygon_dir}/src/clipper.engine.cpp
  ${polygon_dir}/src/clipper.rectclip.cpp)
target_include_directories(contour_polygon SYSTEM PUBLIC ${polygon_dir}/include)
target_compile_features(contour_polygon PRIVATE cxx_std_23)

add_library(contour_scan STATIC renderer/rasterizer.cpp)
target_include_directories(contour_scan PUBLIC renderer)
target_compile_features(contour_scan PUBLIC cxx_std_23)
target_link_libraries(contour_scan PRIVATE contour_polygon)
set_target_properties(contour_scan PROPERTIES CXX_EXTENSIONS OFF)

if(CMAKE_SYSTEM_NAME STREQUAL "WASI")
  target_compile_options(contour_polygon PRIVATE -fno-exceptions -fno-rtti)
  target_compile_options(contour_scan PRIVATE -fno-exceptions -fno-rtti)
endif()

if(PROJECT_IS_TOP_LEVEL AND NOT CMAKE_SYSTEM_NAME STREQUAL "WASI")
  include(CTest)
  if(BUILD_TESTING)
    add_executable(contour_outline_test tests/outline.cpp)
    target_link_libraries(contour_outline_test PRIVATE contour_scan contour_polygon)
    add_test(NAME contour_outline_test COMMAND contour_outline_test)

    add_executable(contour_bounded_coverage_test tests/bounded-coverage.cpp)
    target_link_libraries(contour_bounded_coverage_test PRIVATE contour_scan contour_polygon)
    add_test(NAME contour_bounded_coverage_test COMMAND contour_bounded_coverage_test)

    add_executable(contour_intersection_test tests/intersection.cpp)
    target_link_libraries(contour_intersection_test PRIVATE contour_polygon)
    target_compile_features(contour_intersection_test PRIVATE cxx_std_23)
    if(CMAKE_CXX_COMPILER_ID MATCHES "(Clang|GNU)$")
      target_compile_options(contour_intersection_test PRIVATE -ffp-contract=off)
    endif()
    add_test(NAME contour_intersection_test COMMAND contour_intersection_test)
  endif()
endif()

option(CONTOUR_SCAN_BUILD_FONT_ADAPTER "Build the font catalog and font adapter" OFF)
if(NOT CONTOUR_SCAN_BUILD_FONT_ADAPTER)
  return()
endif()

set(FT_DISABLE_ZLIB ON)
set(FT_DISABLE_BZIP2 ON)
set(FT_DISABLE_PNG ON)
set(FT_DISABLE_HARFBUZZ ON)
set(FT_DISABLE_BROTLI ON)
set(FT_DISABLE_HVF ON)
set(BUILD_SHARED_LIBS OFF)
FetchContent_Declare(freetype_upstream
  URL https://download.savannah.gnu.org/releases/freetype/freetype-2.15.0.tar.xz
  URL_HASH SHA256=93cd47eb719c325107f2d3cf087d06299e944c3b48a40b55537302304dea1dd5)
FetchContent_MakeAvailable(freetype_upstream)

FetchContent_Declare(svg_source
  URL https://codeload.github.com/memononen/nanosvg/tar.gz/239e102ec2c691f2902e20ace2ed36ee4a35cfe6
  URL_HASH SHA256=2bc68bdb518d7800252042e5cad50a0ab321596f0cbf49ef2a752926329063d2
  SOURCE_SUBDIR src)
FetchContent_MakeAvailable(svg_source)

set(contour_font_sources renderer/font.cpp renderer/cff2-outline.cpp renderer/true-type-outline.cpp renderer/color-coverage.cpp renderer/svg-coverage.cpp)
add_library(contour_font_adapter STATIC ${contour_font_sources})
target_include_directories(contour_font_adapter SYSTEM PRIVATE "${svg_source_SOURCE_DIR}/src")
target_link_libraries(contour_font_adapter PUBLIC contour_scan PRIVATE freetype contour_polygon)
set_target_properties(contour_font_adapter PROPERTIES CXX_EXTENSIONS OFF)

if(PROJECT_IS_TOP_LEVEL AND NOT CMAKE_SYSTEM_NAME STREQUAL "WASI" AND BUILD_TESTING)
  add_executable(contour_named_outline_test tests/named-outline.cpp)
  target_link_libraries(contour_named_outline_test PRIVATE contour_font_adapter)
  add_test(NAME contour_named_outline_test
    COMMAND contour_named_outline_test "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/named-outline.ttf")
  add_executable(contour_path_metadata_test tests/path-metadata.cpp)
  target_link_libraries(contour_path_metadata_test PRIVATE contour_font_adapter)
  add_test(NAME contour_path_metadata_test
    COMMAND contour_path_metadata_test "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/band-alignment.ttc")
endif()

if(CMAKE_SYSTEM_NAME STREQUAL "WASI")
  option(CONTOUR_SCAN_BUILD_COMPARISONS "Build the documentation comparison module" ${PROJECT_IS_TOP_LEVEL})
  target_compile_options(freetype PRIVATE -mllvm -wasm-enable-sjlj)
  target_compile_definitions(freetype PRIVATE FT_CONFIG_OPTION_DISABLE_STREAM_SUPPORT)
  target_compile_options(contour_font_adapter PRIVATE -mllvm -wasm-enable-sjlj -fno-exceptions -fno-rtti)
  add_executable(contour renderer/reactor.cpp renderer/wasm-allocator.cpp)
  target_link_libraries(contour PRIVATE contour_font_adapter setjmp)
  target_compile_options(contour PRIVATE -mllvm -wasm-enable-sjlj -fno-exceptions -fno-rtti)
  target_link_options(contour PRIVATE -mexec-model=reactor -Wl,--export-memory
    -Wl,--max-memory=100663296 -Wl,--strip-all)
  set_target_properties(contour PROPERTIES SUFFIX ".wasm")

  if(CONTOUR_SCAN_BUILD_COMPARISONS)
    set(MSDFGEN_CORE_ONLY ON)
    set(MSDFGEN_BUILD_STANDALONE OFF)
    set(MSDFGEN_USE_VCPKG OFF)
    FetchContent_Declare(msdfgen
      URL https://codeload.github.com/Chlumsky/msdfgen/tar.gz/ec84cd53590bb114c5a7fa4fe7be5adafec6276a
      URL_HASH SHA256=9b79854ff33ac7cf588c98b1e938cf939c7730ef2ccabfe9c8c46c95b6ff75ec)
    FetchContent_Declare(stb_outline
      URL https://codeload.github.com/nothings/stb/tar.gz/6b5799bae8a1fe3792691ef4b72ae26434c3e799
      URL_HASH SHA256=87e9ecd2d2e0cb8fa35bf5a93ea6ca3999595ea4f0a4738ed1aac0a34cbd4da9)
    FetchContent_MakeAvailable(msdfgen stb_outline)
    target_compile_options(msdfgen-core PRIVATE -fno-exceptions -fno-rtti)

    add_executable(contour-comparisons renderer/reactor.cpp ${contour_font_sources} renderer/comparisons.cpp)
    target_compile_definitions(contour-comparisons PRIVATE CONTOUR_SCAN_COMPARISONS)
    target_compile_features(contour-comparisons PRIVATE cxx_std_23)
    target_include_directories(contour-comparisons SYSTEM PRIVATE "${stb_outline_SOURCE_DIR}" "${svg_source_SOURCE_DIR}/src")
    target_compile_options(contour-comparisons PRIVATE -mllvm -wasm-enable-sjlj -fno-exceptions -fno-rtti)
    target_link_libraries(contour-comparisons PRIVATE contour_scan freetype contour_polygon msdfgen::msdfgen-core setjmp)
    target_link_options(contour-comparisons PRIVATE -mexec-model=reactor -Wl,--export-memory
      -Wl,--max-memory=100663296 -Wl,--strip-all)
    set_target_properties(contour-comparisons PROPERTIES SUFFIX ".wasm" CXX_EXTENSIONS OFF)
  endif()
endif()
