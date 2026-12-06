cmake_minimum_required(VERSION 3.20)
project(MotorControlLab LANGUAGES C)

# 两个算法模块只编译一次；保留原动态库名称供现有 Python 仿真加载。
add_library(speed_p_controller SHARED
    src/speed_controller.c src/speed_controller.h
    src/position_controller.c src/position_controller.h
)
target_include_directories(speed_p_controller PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src")
set_target_properties(speed_p_controller PROPERTIES
    WINDOWS_EXPORT_ALL_SYMBOLS YES
    PREFIX ""
)

# 应用层单独导出供 Python 调用，继续复用原算法共享库。
add_library(motion_app_host SHARED src/motion_app.c src/motion_app.h)
target_link_libraries(motion_app_host PRIVATE speed_p_controller)
set_target_properties(motion_app_host PROPERTIES WINDOWS_EXPORT_ALL_SYMBOLS YES PREFIX "")

# 保留已有运行目标，测试入口集中到 tests，统一链接算法库。
set(DEMO_TARGETS
    speed_p_demo
    voltage_limit_demo
    speed_i_demo
    speed_pi_demo
    speed_pi_aw_demo
    position_p_demo
    position_controller_demo
    motion_app_demo
)
foreach(demo IN LISTS DEMO_TARGETS)
    add_executable(${demo} tests/${demo}.c)
    target_link_libraries(${demo} PRIVATE speed_p_controller)
endforeach()

# 应用层独立编入自身测试，算法共享库继续只包含位置/速度模块。
target_sources(motion_app_demo PRIVATE src/motion_app.c src/motion_app.h)

# 协议练习独立于算法、应用和 HAL，解码函数由用户填写。
add_executable(uart_protocol_demo tests/uart_protocol_demo.c src/uart_protocol.c)
target_include_directories(uart_protocol_demo PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")

add_executable(uart_stream_demo tests/uart_stream_demo.c src/uart_protocol.c)
target_include_directories(uart_stream_demo PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")

add_executable(uart_command_demo tests/uart_command_demo.c src/uart_protocol.c)
target_include_directories(uart_command_demo PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")

add_executable(uart_position_demo tests/uart_position_demo.c src/uart_protocol.c)
target_include_directories(uart_position_demo PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")

add_executable(uart_dispatch_demo
    tests/uart_dispatch_demo.c src/uart_command.c src/uart_protocol.c src/motion_app.c)
target_link_libraries(uart_dispatch_demo PRIVATE speed_p_controller)

# ACK 对象构造与帧编码练习；入口显式区分 PENDING 与通过。
add_executable(uart_ack_demo
    tests/uart_ack_demo.c src/uart_command.c src/uart_protocol.c src/motion_app.c)
target_link_libraries(uart_ack_demo PRIVATE speed_p_controller)

# 状态快照完整练习；实现前显式 PENDING。
add_executable(motion_status_demo tests/motion_status_demo.c src/motion_app.c)
target_link_libraries(motion_status_demo PRIVATE speed_p_controller)

# GET_STATUS 状态帧及完整请求路由练习。
add_executable(uart_status_demo
    tests/uart_status_demo.c src/uart_command.c src/uart_protocol.c src/motion_app.c)
target_link_libraries(uart_status_demo PRIVATE speed_p_controller)

# 毫秒通信看门狗：纯时钟单元与主机协议/应用组合测试。
add_executable(comm_watchdog_demo
    tests/comm_watchdog_demo.c src/comm_watchdog.c
    src/uart_command.c src/uart_protocol.c src/motion_app.c)
target_link_libraries(comm_watchdog_demo PRIVATE speed_p_controller)

# 字节流、请求处理、应答编码与通信保活的完整服务练习。
add_executable(uart_service_demo
    tests/uart_service_demo.c src/uart_service.c src/comm_watchdog.c
    src/uart_command.c src/uart_protocol.c src/motion_app.c)
target_link_libraries(uart_service_demo PRIVATE speed_p_controller)

# CAN 软件协议（方案 B：1 字节位掩码 + 2 帧短报文）编解码练习。
add_executable(can_protocol_demo
    tests/can_protocol_demo.c src/can_protocol.c src/motion_app.c)
target_link_libraries(can_protocol_demo PRIVATE speed_p_controller)

# CAN 命令分发及 UART/CAN 同语义对照验收（V1-N01 收尾）。
add_executable(can_command_demo
    tests/can_command_demo.c src/can_command.c src/can_protocol.c
    src/uart_command.c src/uart_protocol.c src/motion_app.c)
target_link_libraries(can_command_demo PRIVATE speed_p_controller)

foreach(target IN ITEMS speed_p_controller motion_app_host ${DEMO_TARGETS} uart_protocol_demo uart_stream_demo uart_command_demo uart_position_demo uart_dispatch_demo uart_ack_demo motion_status_demo uart_status_demo comm_watchdog_demo uart_service_demo can_protocol_demo can_command_demo)
    set_target_properties(${target} PROPERTIES
        C_STANDARD 11
        C_STANDARD_REQUIRED YES
        C_EXTENSIONS NO
    )
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endforeach()
