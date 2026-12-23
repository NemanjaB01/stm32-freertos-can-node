cmake_minimum_required(VERSION 3.16)
project(node_logic_tests C)

# Host unit tests for the HAL-free application modules in Core/Src.
#   cmake -S tests -B build/tests && cmake --build build/tests && ctest --test-dir build/tests

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

option(NODE_SANITIZE "Build tests with ASan/UBSan" ON)
option(NODE_COVERAGE "Build tests with gcov instrumentation" OFF)

include(FetchContent)
FetchContent_Declare(unity
  GIT_REPOSITORY https://github.com/ThrowTheSwitch/Unity.git
  GIT_TAG        v2.6.0)
FetchContent_MakeAvailable(unity)

set(CORE ${CMAKE_CURRENT_SOURCE_DIR}/../Core)

# The code under test is the same source that runs on the target.
add_library(node_logic STATIC
  ${CORE}/Src/crc8.c
  ${CORE}/Src/can_protocol.c
  ${CORE}/Src/task_monitor.c
  ${CORE}/Src/safety.c
  ${CORE}/Src/timing_stats.c
  ${CORE}/Src/fault_injection.c
  ${CORE}/Src/node_messages.c)
target_include_directories(node_logic PUBLIC ${CORE}/Inc)
target_compile_options(node_logic PRIVATE
  -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow -Werror)

set(SAN_FLAGS "")
if(NODE_SANITIZE)
  set(SAN_FLAGS -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
endif()
if(NODE_COVERAGE)
  list(APPEND SAN_FLAGS --coverage)
endif()
target_compile_options(node_logic PRIVATE ${SAN_FLAGS})
target_link_options(node_logic PUBLIC ${SAN_FLAGS})

enable_testing()

set(TESTS
  test_crc8
  test_can_protocol
  test_task_monitor
  test_safety
  test_timing_stats
  test_node_messages
  test_fault_injection)

foreach(t ${TESTS})
  add_executable(${t} ${t}.c)
  target_link_libraries(${t} PRIVATE node_logic unity)
  target_compile_options(${t} PRIVATE -Wall -Wextra -Werror ${SAN_FLAGS})
  add_test(NAME ${t} COMMAND ${t})
endforeach()
