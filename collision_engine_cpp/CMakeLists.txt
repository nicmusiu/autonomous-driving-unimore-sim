cmake_minimum_required(VERSION 3.14)
project(collision_engine_cpp VERSION 1.0.0 LANGUAGES CXX)

add_library(collision_engine STATIC src/pairwise.cpp src/scenario.cpp)
add_library(collision_engine::collision_engine ALIAS collision_engine)
target_include_directories(collision_engine PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_compile_features(collision_engine PUBLIC cxx_std_17)
set_target_properties(collision_engine PROPERTIES CXX_EXTENSIONS OFF POSITION_INDEPENDENT_CODE ON)

# Preserve separate multiply/add rounding at SAT ties, as in the Python reference.
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang" AND NOT MSVC)
    target_compile_options(collision_engine PRIVATE -ffp-contract=off)
elseif(MSVC)
    target_compile_options(collision_engine PRIVATE /fp:strict)
endif()

add_executable(collision_example examples/integration.cpp)
target_link_libraries(collision_example PRIVATE collision_engine)

option(COLLISION_BUILD_BENCHMARKS "Build the collision microbenchmarks" ON)
if(COLLISION_BUILD_BENCHMARKS)
    add_executable(collision_benchmark benchmarks/benchmark.cpp)
    target_link_libraries(collision_benchmark PRIVATE collision_engine)
endif()

include(CTest)
if(BUILD_TESTING)
    add_executable(collision_regression tests/regression.cpp)
    target_link_libraries(collision_regression PRIVATE collision_engine)
    add_test(NAME collision_reference
             COMMAND collision_regression "${CMAKE_CURRENT_SOURCE_DIR}/tests/reference_cases.txt")
    add_test(NAME collision_example_smoke COMMAND collision_example)
endif()
