# Host build of the portable firmware code:
#   cmake -S firmware/host -B firmware/host/build && cmake --build firmware/host/build
#   ctest --test-dir firmware/host/build
cmake_minimum_required(VERSION 3.16)
project(zvezda_fw_host C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(LIB ${CMAKE_CURRENT_SOURCE_DIR}/../lib)

add_library(zv_ccsds STATIC ${LIB}/zv_ccsds/src/zv_ccsds.c)
target_include_directories(zv_ccsds PUBLIC ${LIB}/zv_ccsds/include)
target_compile_options(zv_ccsds PRIVATE -Wall -Wextra -Werror -pedantic)

add_executable(test_ccsds test_ccsds.c)
target_link_libraries(test_ccsds zv_ccsds)

file(GLOB SUP_SRCS ${LIB}/zv_supervisor/src/*.c)
add_executable(zv_node_cli zv_node_cli.c
    ${LIB}/zv_node/src/zv_app.c ${LIB}/zv_node/src/zv_sensors.c
    ${LIB}/zv_proto/src/zvezda.pb.c ${LIB}/zv_proto/src/google/protobuf/struct.pb.c
    ${LIB}/nanopb/pb_common.c ${LIB}/nanopb/pb_encode.c ${LIB}/nanopb/pb_decode.c
    ${SUP_SRCS})
target_include_directories(zv_node_cli PRIVATE ${LIB}/zv_node/include
    ${LIB}/zv_proto/src ${LIB}/nanopb ${LIB}/zv_supervisor/include)
target_link_libraries(zv_node_cli zv_ccsds m)

enable_testing()
add_test(NAME ccsds COMMAND test_ccsds)
