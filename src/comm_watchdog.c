#include "comm_watchdog.h"
#include <stddef.h>

bool comm_watchdog_init(CommWatchdog *watchdog, uint32_t timeout_ms)
{
    if (watchdog == NULL || timeout_ms == 0 || timeout_ms > COMM_WATCHDOG_MAX_TIMEOUT_MS)
    {
        return false;
    }
    /* 局部初始化成功后提交，非法参数不会破坏旧状态。 */
    CommWatchdog next = {0};
    next.timeout_ms = timeout_ms;
    next.has_valid_message = false;
    next.last_valid_ms = 0;
    *watchdog = next;
    return true;
}

bool comm_watchdog_mark_valid(CommWatchdog *watchdog, uint32_t now_ms)
{
    if (watchdog == NULL)
    {
        return false;
    }
    /* 仅记录调用方确认有效的请求；超时间隔保持不变。 */
    watchdog->last_valid_ms = now_ms;
    watchdog->has_valid_message = true;
    return true;
}

bool comm_watchdog_is_healthy(const CommWatchdog *watchdog, uint32_t now_ms)
{
    if (watchdog == NULL || !watchdog->has_valid_message)
    {
        return false;
    }
    /* 无符号差值允许计数器回绕；恰好等于间隔即超时。 */
    uint32_t elapsed_ms = now_ms - watchdog->last_valid_ms;
    if (elapsed_ms < watchdog->timeout_ms)
    {
        return true;
    }
    return false;
}
