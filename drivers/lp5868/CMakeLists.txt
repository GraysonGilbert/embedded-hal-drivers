add_library(drivers_lp5868 STATIC
    lp5868.cpp
)
add_library(hal::lp5868 ALIAS drivers_lp5868)

target_include_directories(drivers_lp5868 PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_link_libraries(drivers_lp5868 PUBLIC
    hal::interfaces
)