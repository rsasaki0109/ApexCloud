# Browser demo: configure with emcmake (Emscripten), single-threaded so it runs
# on GitHub Pages without cross-origin isolation headers.
#   emcmake cmake -S web -B build-web -DCMAKE_BUILD_TYPE=Release
#   cmake --build build-web
# Produces apexcloud_web.js (ES module) and apexcloud_web.wasm next to the
# files in web/static/.
cmake_minimum_required(VERSION 3.20)
project(ApexCloudWeb LANGUAGES CXX)
if(NOT EMSCRIPTEN)
  message(FATAL_ERROR "web/ builds with Emscripten only (use emcmake cmake)")
endif()
find_package(Eigen3 REQUIRED NO_MODULE)
add_executable(apexcloud_web demo.cpp)
target_compile_features(apexcloud_web PRIVATE cxx_std_20)
target_include_directories(apexcloud_web PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../include)
target_link_libraries(apexcloud_web PRIVATE Eigen3::Eigen)
target_compile_options(apexcloud_web PRIVATE -fwasm-exceptions -Wall -Wextra -Werror)
target_link_options(apexcloud_web PRIVATE -fwasm-exceptions -lembind -sMODULARIZE -sEXPORT_ES6
  -sEXPORT_NAME=createApexCloud -sENVIRONMENT=web -sALLOW_MEMORY_GROWTH -sMAXIMUM_MEMORY=4GB
  -sSTACK_SIZE=4MB -sEXPORTED_RUNTIME_METHODS=FS)
