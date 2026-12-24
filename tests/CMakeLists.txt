add_executable(hal_interface_compile_test
    interface_compile_test.cpp
)

target_link_libraries(hal_interface_compile_test PRIVATE hal::interfaces)
target_compile_options(hal_interface_compile_test PRIVATE -Wall -Wextra -Wpedantic)

add_test(NAME hal_interface_compile_test COMMAND hal_interface_compile_test)