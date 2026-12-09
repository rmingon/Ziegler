if(ESP_PLATFORM)
    idf_component_register(SRCS src/pid.c src/tune.c INCLUDE_DIRS include)
    return()
endif()

cmake_minimum_required(VERSION 3.13)
project(ziegler C)

set(CMAKE_C_STANDARD 11)

add_library(ziegler src/pid.c src/tune.c)
target_include_directories(ziegler PUBLIC include)
if(NOT MSVC)
    target_compile_options(ziegler PRIVATE -Wall -Wextra -Wdouble-promotion)
    target_link_libraries(ziegler PUBLIC m)
endif()

if(CMAKE_SOURCE_DIR STREQUAL PROJECT_SOURCE_DIR)
    enable_testing()
    add_executable(ziegler_test tests/test.c)
    target_link_libraries(ziegler_test ziegler)
    add_test(NAME ziegler COMMAND ziegler_test)
endif()
