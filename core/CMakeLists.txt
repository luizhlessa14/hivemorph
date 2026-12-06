cmake_minimum_required(VERSION 3.22)
project(hivemorph_core VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(hivemorph_core STATIC
    src/self_model.cpp
    src/spectral_filter.cpp
    src/rbf_field.cpp
    src/mixer_residual.cpp
    src/spatial_diagnostics.cpp
    src/spatial_rbf_filter.cpp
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
    add_executable(hivemorph_spectral_tests tests/test_spectral.cpp)
    target_link_libraries(hivemorph_spectral_tests PRIVATE hivemorph_core)
    add_test(NAME hivemorph_spectral_tests COMMAND hivemorph_spectral_tests)
    add_executable(hivemorph_hybrid_tests tests/test_spatial_rbf.cpp)
    target_link_libraries(hivemorph_hybrid_tests PRIVATE hivemorph_core)
    if(UNIX AND NOT APPLE AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_definitions(hivemorph_hybrid_tests PRIVATE HM_WRAP_ALLOC)
        target_link_options(hivemorph_hybrid_tests PRIVATE -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc)
    endif()
    add_test(NAME hivemorph_hybrid_tests COMMAND hivemorph_hybrid_tests)
    add_executable(hivemorph_spatial_tests tests/test_spatial.cpp)
    target_link_libraries(hivemorph_spatial_tests PRIVATE hivemorph_core)
    add_test(NAME hivemorph_spatial_tests COMMAND hivemorph_spatial_tests)
    add_executable(hivemorph_mixer_tests tests/test_mixer_residual.cpp)
    target_link_libraries(hivemorph_mixer_tests PRIVATE hivemorph_core)
    add_test(NAME hivemorph_mixer_tests COMMAND hivemorph_mixer_tests)
    add_executable(hivemorph_rbf_tests tests/test_rbf_field.cpp)
    target_link_libraries(hivemorph_rbf_tests PRIVATE hivemorph_core)
    add_test(NAME hivemorph_rbf_tests COMMAND hivemorph_rbf_tests)
endif()

set_target_properties(hivemorph_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
add_library(hivemorph_c_api SHARED src/c_api.cpp)
target_link_libraries(hivemorph_c_api PRIVATE hivemorph_core)
target_include_directories(hivemorph_c_api PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
if(BUILD_TESTING)
    add_executable(hivemorph_c_api_tests tests/test_c_api.cpp)
    target_link_libraries(hivemorph_c_api_tests PRIVATE hivemorph_c_api hivemorph_core)
    add_test(NAME hivemorph_c_api_tests COMMAND hivemorph_c_api_tests)
endif()
