# zv_supervisor: onboard FDIR supervisor (C99 port of core/zvezda/fdir/supervisor.py).
#
# ESP-IDF: registered as a component (src + include).
# Host:    cmake -S firmware/lib/zv_supervisor -B build/zv && cmake --build build/zv && ctest --test-dir build/zv
#   -DZV_CONFIG_DIR=<dir>   use <dir>/zv_config_gen.h instead of include/zv_config_gen.h
#   -DZV_BUILD_TESTS=OFF    only the libraries
#   -DZV_SANITIZE=OFF       skip the ASan/UBSan test build
if(ESP_PLATFORM)
  idf_component_register(SRCS "src/zv_supervisor.c" "src/zv_config.c" INCLUDE_DIRS "include")
  return()
endif()

cmake_minimum_required(VERSION 3.16)
project(zv_supervisor C)

option(ZV_BUILD_TESTS "Build unit tests" ON)
option(ZV_SANITIZE "Also build the unit tests with -fsanitize=address,undefined" ON)
set(ZV_CONFIG_DIR "" CACHE PATH "Directory holding an alternative zv_config_gen.h")

set(ZV_SRCS src/zv_supervisor.c src/zv_config.c)
set(ZV_WARN -std=c99 -Wall -Wextra -Werror -pedantic -Wshadow -Wconversion -Wno-sign-conversion
            -ffp-contract=off)
set(ZV_INC)
if(ZV_CONFIG_DIR)
  list(APPEND ZV_INC ${ZV_CONFIG_DIR})
endif()
list(APPEND ZV_INC ${CMAKE_CURRENT_SOURCE_DIR}/include)

function(zv_setup tgt)
  target_include_directories(${tgt} PUBLIC ${ZV_INC})
  target_compile_options(${tgt} PRIVATE ${ZV_WARN})
  set_target_properties(${tgt} PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF)
  find_library(ZV_LIBM m)
  if(ZV_LIBM)
    target_link_libraries(${tgt} PUBLIC ${ZV_LIBM})
  endif()
endfunction()

add_library(zv_supervisor_static STATIC ${ZV_SRCS})
set_target_properties(zv_supervisor_static PROPERTIES OUTPUT_NAME zv_supervisor)
zv_setup(zv_supervisor_static)

add_library(zv_supervisor_shared SHARED ${ZV_SRCS})
set_target_properties(zv_supervisor_shared PROPERTIES OUTPUT_NAME zv_supervisor)
zv_setup(zv_supervisor_shared)

if(ZV_BUILD_TESTS)
  enable_testing()
  add_executable(test_zv_supervisor test/test_zv_supervisor.c)
  zv_setup(test_zv_supervisor)
  target_link_libraries(test_zv_supervisor PRIVATE zv_supervisor_static)
  add_test(NAME zv_supervisor_unit COMMAND test_zv_supervisor)

  if(ZV_SANITIZE)
    add_executable(test_zv_supervisor_asan test/test_zv_supervisor.c ${ZV_SRCS})
    zv_setup(test_zv_supervisor_asan)
    target_compile_options(test_zv_supervisor_asan PRIVATE -O1 -g -fno-omit-frame-pointer
                           -fsanitize=address,undefined -fno-sanitize-recover=all)
    target_link_options(test_zv_supervisor_asan PRIVATE -fsanitize=address,undefined)
    add_test(NAME zv_supervisor_unit_asan COMMAND test_zv_supervisor_asan)
  endif()
endif()
