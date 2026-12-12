cmake_minimum_required(VERSION 3.20)
project(ApexCloudInstalledConsumer LANGUAGES CXX)
# Also checks the installed version file accepts a same-major request.
find_package(ApexCloud 0.1 CONFIG REQUIRED)
add_executable(apexcloud_installed_consumer ../../examples/pipeline.cpp)
target_link_libraries(apexcloud_installed_consumer PRIVATE apexcloud::apexcloud)
enable_testing()
add_test(NAME installed_pipeline COMMAND apexcloud_installed_consumer)
