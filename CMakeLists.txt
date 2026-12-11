cmake_minimum_required(VERSION 3.16)

project(SandboxEntityMechanicsPrototype VERSION 1.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(SANDBOX_BUILD_TESTS "Build the unit tests" ON)
option(SANDBOX_BUILD_BENCHMARKS "Build the broad-phase benchmark" OFF)

function(sandbox_enable_warnings target)
    if(MSVC)
        target_compile_options(${target} PRIVATE /W4)
    else()
        target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endfunction()

# Simulation core, shared by the executable and the tests.
add_library(sandbox_sim STATIC src/Simulation.cpp src/Pathfinding.cpp)
target_include_directories(sandbox_sim PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
sandbox_enable_warnings(sandbox_sim)

add_executable(sandbox_entity_mechanics src/main.cpp)
target_link_libraries(sandbox_entity_mechanics PRIVATE sandbox_sim)
sandbox_enable_warnings(sandbox_entity_mechanics)

if(SANDBOX_BUILD_BENCHMARKS)
    add_executable(sandbox_benchmark benchmarks/broad_phase.cpp)
    target_link_libraries(sandbox_benchmark PRIVATE sandbox_sim)
    sandbox_enable_warnings(sandbox_benchmark)

    add_executable(path_planning_benchmark benchmarks/path_planning.cpp)
    target_link_libraries(path_planning_benchmark PRIVATE sandbox_sim)
    sandbox_enable_warnings(path_planning_benchmark)
endif()

if(SANDBOX_BUILD_TESTS)
    enable_testing()
    add_executable(sandbox_tests tests/test_simulation.cpp)
    target_link_libraries(sandbox_tests PRIVATE sandbox_sim)
    sandbox_enable_warnings(sandbox_tests)
    add_test(NAME simulation COMMAND sandbox_tests)

    add_executable(pathfinding_tests tests/test_pathfinding.cpp)
    target_link_libraries(pathfinding_tests PRIVATE sandbox_sim)
    sandbox_enable_warnings(pathfinding_tests)
    add_test(NAME pathfinding COMMAND pathfinding_tests)
endif()