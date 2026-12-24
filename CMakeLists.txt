cmake_minimum_required(VERSION 3.22)

project(embedded_hal_drivers LANGUAGES CXX)

if(PROJECT_IS_TOP_LEVEL)
    set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
endif()

# Header-only abstract bus interfaces
add_library(hal_interfaces INTERFACE)
add_library(hal::interfaces ALIAS hal_interfaces)

target_include_directories(hal_interfaces INTERFACE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_compile_features(hal_interfaces INTERFACE cxx_std_20)

# Chip driver targets will be added here as independent libraries:
# add_subdirectory(drivers/bmi270)
# add_subdirectory(drivers/lp5868)

# Only build host unit tests when this repo is configured directly (not via FetchContent)
option(HAL_DRIVERS_BUILD_TESTS "Build host unit tests" ${PROJECT_IS_TOP_LEVEL})
if(HAL_DRIVERS_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()