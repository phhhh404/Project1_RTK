cmake_minimum_required(VERSION 3.10)
project(RTKProcessor VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)


# 收集所有源文件
file(GLOB SOURCES "*.cpp")

# 创建可执行文件
add_executable(rtk_processor ${SOURCES})

# 设置目标属性
target_include_directories(rtk_processor PRIVATE .)

# 启用编译器警告
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(rtk_processor PRIVATE -Wall -Wextra -Wpedantic)
elseif(CMAKE_CXX_COMPILER_ID STREQUAL "MSVC")
    target_compile_options(rtk_processor PRIVATE /W4)
endif()

# 平台特定的库链接
if(WIN32)
    target_link_libraries(rtk_processor ws2_32)
else()
    target_link_libraries(rtk_processor pthread m)
endif()

# 安装目标（可选）
install(TARGETS rtk_processor DESTINATION bin)