#ifndef MOTORCONTROLLAB_COMM_WATCHDOG_H
#define MOTORCONTROLLAB_COMM_WATCHDOG_H

#include <stdbool.h>
#include <stdint.h>

#define COMM_WATCHDOG_MAX_TIMEOUT_MS UINT32_C(0x7FFFFFFF)

/* 纯毫秒时钟状态，每个通信会话独立持有；须成功init后顺序调用。
 * now_ms来自同一递增毫秒计数器，允许uint32回绕；不读取系统时钟。
 */
typedef struct {
    uint32_t timeout_ms;
    uint32_t last_valid_ms;
    bool has_valid_message;
} CommWatchdog;

/* timeout范围1..MAX（含端点）；成功无有效消息，失败保持旧对象。 */
bool comm_watchdog_init(CommWatchdog *watchdog, uint32_t timeout_ms);

/* 仅通过帧/命令/参数检查的请求才由调用方标记；不负责协议校验。
 * NULL返回false；成功保存now_ms、置有效标志，不改timeout。
 */
bool comm_watchdog_mark_valid(CommWatchdog *watchdog, uint32_t now_ms);

/* 未收到有效消息/NULL为false；elapsed<timeout为true，恰好超时为false。
 * 只读、不清故障。实际未观测间隔须小于2^32ms，无法识别整圈时钟丢失。
 */
bool comm_watchdog_is_healthy(const CommWatchdog *watchdog, uint32_t now_ms);

#endif
