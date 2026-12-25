add_library(drivers_bmi270 STATIC
    bmi270.cpp
    bmi270_config.cpp
)
add_library(hal::bmi270 ALIAS drivers_bmi270)

target_include_directories(drivers_bmi270 PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_link_libraries(drivers_bmi270 PUBLIC
    hal::interfaces
)