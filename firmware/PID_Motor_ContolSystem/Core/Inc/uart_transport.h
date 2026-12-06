#ifndef MOTOR_UART_TRANSPORT_H
#define MOTOR_UART_TRANSPORT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define UART_TRANSPORT_RX_DMA_SIZE 256u
#define UART_TRANSPORT_RX_STREAM_SIZE 512u
#define UART_TRANSPORT_TX_TIMEOUT_MS 100u

/* ControlTask启动时调用一次：创建RX流缓冲和TX完成信号量，启动USART2循环DMA。
 * 须在外设、内核和应用TX队列初始化后调用；失败false，不开始解析命令。
 */
bool uart_transport_start(void);

/* 仅ControlTask读取，非阻塞；返回实际读到的字节数，空/参数错误为0。
 * RX溢出锁存后不再交付字节，防止把丢字节后的片段交给协议层。
 */
size_t uart_transport_read(uint8_t *data, size_t capacity);

/* 仅UartTxTask调用，数据在函数返回前保持有效且不修改。
 * 启动TX DMA并等待完成，成功返回true；超时必须先停止传输再归还缓冲区。
 * 不在ControlTask/ISR调用，不重试执行任何运动命令。
 */
bool uart_transport_send(const uint8_t *data, size_t length);

#endif
