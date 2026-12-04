cmake_minimum_required(VERSION 3.10)
project(rplidar_c1_front_cluster LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(RPLIDAR_SDK_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/rplidar_sdk/sdk")

set(RPLIDAR_SDK_SRCS
    "${RPLIDAR_SDK_ROOT}/src/sl_lidar_driver.cpp"
    "${RPLIDAR_SDK_ROOT}/src/hal/thread.cpp"
    "${RPLIDAR_SDK_ROOT}/src/sl_crc.cpp"
    "${RPLIDAR_SDK_ROOT}/src/sl_serial_channel.cpp"
    "${RPLIDAR_SDK_ROOT}/src/sl_lidarprotocol_codec.cpp"
    "${RPLIDAR_SDK_ROOT}/src/sl_async_transceiver.cpp"
    "${RPLIDAR_SDK_ROOT}/src/sl_tcp_channel.cpp"
    "${RPLIDAR_SDK_ROOT}/src/sl_udp_channel.cpp"
    "${RPLIDAR_SDK_ROOT}/src/dataunpacker/dataunpacker.cpp"
    "${RPLIDAR_SDK_ROOT}/src/dataunpacker/unpacker/handler_capsules.cpp"
    "${RPLIDAR_SDK_ROOT}/src/dataunpacker/unpacker/handler_hqnode.cpp"
    "${RPLIDAR_SDK_ROOT}/src/dataunpacker/unpacker/handler_normalnode.cpp"
)

if(WIN32)
    list(APPEND RPLIDAR_SDK_SRCS
        "${RPLIDAR_SDK_ROOT}/src/arch/win32/net_serial.cpp"
        "${RPLIDAR_SDK_ROOT}/src/arch/win32/net_socket.cpp"
        "${RPLIDAR_SDK_ROOT}/src/arch/win32/timer.cpp"
    )
elseif(APPLE)
    list(APPEND RPLIDAR_SDK_SRCS
        "${RPLIDAR_SDK_ROOT}/src/arch/macOS/net_serial.cpp"
        "${RPLIDAR_SDK_ROOT}/src/arch/macOS/net_socket.cpp"
        "${RPLIDAR_SDK_ROOT}/src/arch/macOS/timer.cpp"
    )
else()
    list(APPEND RPLIDAR_SDK_SRCS
        "${RPLIDAR_SDK_ROOT}/src/arch/linux/net_serial.cpp"
        "${RPLIDAR_SDK_ROOT}/src/arch/linux/net_socket.cpp"
        "${RPLIDAR_SDK_ROOT}/src/arch/linux/timer.cpp"
    )
endif()

add_library(sl_lidar_sdk STATIC ${RPLIDAR_SDK_SRCS})
target_include_directories(sl_lidar_sdk PUBLIC
    "${RPLIDAR_SDK_ROOT}/include"
)
target_include_directories(sl_lidar_sdk PRIVATE
    "${RPLIDAR_SDK_ROOT}/src"
    "${RPLIDAR_SDK_ROOT}/src/dataunpacker"
    "${RPLIDAR_SDK_ROOT}/src/dataunpacker/unpacker"
)
if(WIN32)
    target_link_libraries(sl_lidar_sdk PUBLIC ws2_32 winmm)
else()
    target_link_libraries(sl_lidar_sdk PUBLIC pthread)
endif()

# 可直接供主工程链接的雷达前方 180° 聚类库（无 main 函数）
add_library(lidar_c1_front_cluster STATIC
    src/lidar_c1_front_cluster.cpp
    src/lidar_c1_front_cluster.h
)
target_include_directories(lidar_c1_front_cluster PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
)
target_link_libraries(lidar_c1_front_cluster PUBLIC sl_lidar_sdk)

# 示例与离线仿真测试程序
add_executable(main_demo examples/main_demo.cpp)
target_link_libraries(main_demo PRIVATE lidar_c1_front_cluster)

add_executable(test_cluster_sim examples/test_cluster_sim.cpp)
target_link_libraries(test_cluster_sim PRIVATE lidar_c1_front_cluster)
