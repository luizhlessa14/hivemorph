cmake_minimum_required(VERSION 3.22)
project(hivemorph_core VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(hivemorph_core STATIC
    src/self_model.cpp
)

target_include_directories(hivemorph_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

if(MSVC)
    target_compile_options(hivemorph_core PRIVATE /W4)
else()
    target_compile_options(hivemorph_core PRIVATE -Wall -Wextra -Wpedantic)
endif()

include(CTest)
if(BUILD_TESTING)
    add_executable(hivemorph_core_tests tests/test_self_model.cpp)
    target_link_libraries(hivemorph_core_tests PRIVATE hivemorph_core)
    add_test(NAME hivemorph_core_tests COMMAND hivemorph_core_tests)
endif()
