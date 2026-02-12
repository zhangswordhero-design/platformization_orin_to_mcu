cmake_minimum_required(VERSION 3.10)
project(cxzl_mcu_protocol VERSION 1.0.0 LANGUAGES CXX)

# C++ 标准和编译选项
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Wextra -O2")

# 设置编译输出目录
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)

# 库源文件
set(LIBRARY_SOURCES
    src/cxzl_dc200_protocol_mcu.cpp
    src/cxzl_log.cpp
    src/cxzl_build_message.cpp
)


# lib
add_library(cxzl_mcu_protocol_static STATIC ${LIBRARY_SOURCES})
set_target_properties(cxzl_mcu_protocol_static PROPERTIES
    OUTPUT_NAME cxzl_mcu_protocol
    PREFIX lib
)

target_include_directories(cxzl_mcu_protocol_static
    PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(cxzl_mcu_protocol_static PUBLIC pthread)


# .so
add_library(cxzl_mcu_protocol_shared SHARED ${LIBRARY_SOURCES})
set_target_properties(cxzl_mcu_protocol_shared PROPERTIES
    OUTPUT_NAME cxzl_mcu_protocol
    PREFIX lib
    SOVERSION 1
    VERSION 1.0.0
)

target_include_directories(cxzl_mcu_protocol_shared
    PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(cxzl_mcu_protocol_shared PUBLIC pthread)


# log
message(STATUS "========================================")
message(STATUS "  CXZL MCU Protocol Library")
message(STATUS "========================================")
message(STATUS "Build Type      : ${CMAKE_BUILD_TYPE}")
message(STATUS "C++ Standard    : ${CMAKE_CXX_STANDARD}")
message(STATUS "Output Dir      : ${CMAKE_BINARY_DIR}/lib/")
message(STATUS "Static Library  : libcxzl_mcu_protocol.a")
message(STATUS "Shared Library  : libcxzl_mcu_protocol.so")
message(STATUS "========================================")
