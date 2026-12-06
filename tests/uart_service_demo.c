#include "uart_service.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static const uint8_t query[] = {0xAA, 0x55, 0x01, 0x00, 0x2A, 0x06, 0x9F, 0x7B};
static const uint8_t start[] = {0xAA, 0x55, 0x01, 0x00, 0x01, 0x01, 0x64, 0xD1};
static const uint8_t heartbeat[] = {0xAA, 0x55, 0x01, 0x00, 0x03, 0x05, 0x82, 0xF7};
static const uint8_t unknown[] = {0xAA, 0x55, 0x01, 0x00, 0x2A, 0xFF, 0xA9, 0x05};
static const uint8_t bad_length[] = {0xAA, 0x55, 0x01, 0x01, 0x03, 0x05, 0x00, 0x4C, 0x6B};
static const uint8_t target[] = {0xAA, 0x55, 0x01, 0x04, 0x04, 0x03, 0xE8, 0x03, 0x00, 0x00, 0x21, 0x07};
static const uint8_t target_outside[] = {0xAA, 0x55, 0x01, 0x04, 0x04, 0x03, 0x11, 0x27, 0x00, 0x00, 0x1D, 0x31};
static const uint8_t clear[] = {0xAA, 0x55, 0x01, 0x00, 0x05, 0x04, 0x05, 0x4D};
static const uint8_t incoming_ack[] = {0xAA, 0x55, 0x01, 0x02, 0x01, 0x80, 0x01, 0x00, 0xEC, 0x71};
static const uint8_t status_initial[] = {0xAA, 0x55, 0x01, 0x17, 0x2A, 0x81, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xF0, 0xDB};
static const uint8_t ack_target_ok[] = {0xAA, 0x55, 0x01, 0x02, 0x04, 0x80, 0x03, 0x00, 0xCB, 0xAB};
static const uint8_t ack_start_ok[] = {0xAA, 0x55, 0x01, 0x02, 0x01, 0x80, 0x01, 0x00, 0xEC, 0x71};
static const uint8_t ack_start_rejected[] = {0xAA, 0x55, 0x01, 0x02, 0x01, 0x80, 0x01, 0x02, 0xAE, 0x51};
static const uint8_t ack_unknown_invalid[] = {0xAA, 0x55, 0x01, 0x02, 0x2A, 0x80, 0xFF, 0x01, 0x52, 0x78};
static const uint8_t ack_length_invalid[] = {0xAA, 0x55, 0x01, 0x02, 0x03, 0x80, 0x05, 0x01, 0x61, 0x40};
static const uint8_t ack_target_invalid[] = {0xAA, 0x55, 0x01, 0x02, 0x04, 0x80, 0x03, 0x01, 0xEA, 0xBB};

static unsigned checks, failures;
static void check(const char *name, bool ok)
{
    ++checks;
    failures += !ok;
    printf("[%s] %s\n", ok ? "PASS" : "FAIL", name);
}
static bool init_app(MotionApp *app)
{
    const PositionControllerConfig config = {
        .kp_position_per_s = .5f, .kp_speed = 2, .ki_speed = 8,
        .speeed_limit_rad_s = .8f, .voltage_limit_v = 6, .dt_s = .01f
    };
    return motion_app_init(app, &config);
}
/* 完整输入逐字节投递；每次调用仍必须检查返回结果。 */
static int deliver(UartService *service, MotionApp *app,
                   const UartCommandContext *context, const uint8_t *bytes,
                   size_t length, uint32_t now, uint8_t *tx, size_t *written)
{
    int replies = 0;
    for (size_t i = 0; i < length; ++i)
    {
        UartServiceResult result = uart_service_receive_byte(
            service, app, bytes[i], now, context, tx, UART_PROTOCOL_MAX_FRAME, written);
        if (result == UART_SERVICE_ERROR) return -1;
        if (result == UART_SERVICE_REPLY_READY) ++replies;
        else if (result != UART_SERVICE_NO_REPLY || *written != 0) return -1;
    }
    return replies;
}
static bool matches(const uint8_t *tx, size_t written, const uint8_t *expected, size_t length)
{
    return written == length && memcmp(tx, expected, length) == 0;
}
int main(void)
{
    MotionApp app = {0};
    UartService service = {0};
    UartCommandContext context = {
        .measured_position_rad = 0, .measured_speed_rad_s = 0,
        .communication_ok = false, .max_abs_position_mrad = 10000
    };
    uint8_t tx[UART_PROTOCOL_MAX_FRAME];
    size_t written = 777;
    if (!init_app(&app)) return 3;
    if (!uart_service_init(&service, 500) ||
        deliver(&service, &app, &context, query, sizeof query, 0, tx, &written) != 1)
    {
        puts("[PENDING] Implement uart_service_init and uart_service_receive_byte.");
        puts("27 checks prepared; 0 executed.");
        return 2;
    }

    bool ok = uart_service_init(&service, 500);
    check("init resets parser and communication history", ok && service.parser.used == 0 &&
          service.watchdog.timeout_ms == 500 && !service.watchdog.has_valid_message);
    unsigned char saved_service[sizeof service];
    memcpy(saved_service, &service, sizeof service);
    bool zero = uart_service_init(&service, 0);
    bool large = uart_service_init(&service, COMM_WATCHDOG_MAX_TIMEOUT_MS + 1u);
    check("invalid init preserves old object", !zero && !large &&
          memcmp(saved_service, &service, sizeof service) == 0 && !uart_service_init(NULL, 500));

    memset(tx, 0xA5, sizeof tx);
    uint8_t old_tx[sizeof tx];
    memcpy(old_tx, tx, sizeof tx);
    bool partial = true;
    for (size_t i = 0; i < sizeof query - 1; ++i)
    {
        written = 777;
        partial = partial && uart_service_receive_byte(&service, &app, query[i], 1000,
                    &context, tx, sizeof tx, &written) == UART_SERVICE_NO_REPLY && written == 0;
    }
    check("partial bytes neither reply nor keep alive", partial &&
          !service.watchdog.has_valid_message && memcmp(tx, old_tx, sizeof tx) == 0);
    UartServiceResult result = uart_service_receive_byte(&service, &app,
            query[sizeof query - 1], 1007, &context, tx, sizeof tx, &written);
    check("last byte returns golden STATUS and timestamps frame completion",
          result == UART_SERVICE_REPLY_READY && matches(tx, written, status_initial, sizeof status_initial) &&
          service.watchdog.last_valid_ms == 1007 && app.state == MOTION_STOPPED);
    check("encoded frame preserves buffer tail", tx[sizeof status_initial] == 0xA5 && tx[sizeof tx - 1] == 0xA5);

    unsigned char context_before[sizeof context];
    memcpy(context_before, &context, sizeof context);
    int replies = deliver(&service, &app, &context, target, sizeof target, 1010, tx, &written);
    check("SET_POSITION changes target with golden ACK", replies == 1 && app.target_position_rad == 1 &&
          matches(tx, written, ack_target_ok, sizeof ack_target_ok));
    replies = deliver(&service, &app, &context, start, sizeof start, 1011, tx, &written);
    check("watchdog health overrides caller false for START", replies == 1 && app.state == MOTION_RUNNING &&
          matches(tx, written, ack_start_ok, sizeof ack_start_ok) && app.voltage_applied_v == 0);
    if (!motion_app_step(&app, 0, 0, true)) return 3;
    unsigned char saved_app[sizeof app];
    memcpy(saved_app, &app, sizeof app);
    bool readonly = true;
    for (unsigned i = 0; i < 20; ++i)
    {
        replies = deliver(&service, &app, &context, query, sizeof query, 1012 + i, tx, &written);
        readonly = readonly && replies == 1 && memcmp(saved_app, &app, sizeof app) == 0;
    }
    check("twenty STATUS queries do not run control or alter app", readonly &&
          service.watchdog.last_valid_ms == 1031);
    check("context remains read only", memcmp(context_before, &context, sizeof context) == 0);
    replies = deliver(&service, &app, &context, start, sizeof start, 1070, tx, &written);
    check("REJECTED duplicate START still refreshes without resetting PI", replies == 1 &&
          matches(tx, written, ack_start_rejected, sizeof ack_start_rejected) &&
          service.watchdog.last_valid_ms == 1070 && memcmp(saved_app, &app, sizeof app) == 0);
    replies = deliver(&service, &app, &context, unknown, sizeof unknown, 1080, tx, &written);
    check("unknown command gets INVALID ACK without keepalive", replies == 1 &&
          matches(tx, written, ack_unknown_invalid, sizeof ack_unknown_invalid) &&
          service.watchdog.last_valid_ms == 1070);
    replies = deliver(&service, &app, &context, bad_length, sizeof bad_length, 1081, tx, &written);
    check("bad command length gets INVALID ACK without keepalive", replies == 1 &&
          matches(tx, written, ack_length_invalid, sizeof ack_length_invalid) &&
          service.watchdog.last_valid_ms == 1070);
    replies = deliver(&service, &app, &context, target_outside, sizeof target_outside, 1082, tx, &written);
    check("out of range position cannot change target or keepalive", replies == 1 &&
          matches(tx, written, ack_target_invalid, sizeof ack_target_invalid) &&
          service.watchdog.last_valid_ms == 1070 && app.target_position_rad == 1);

    uint8_t corrupt[sizeof query];
    memcpy(corrupt, query, sizeof corrupt);
    corrupt[sizeof corrupt - 1] ^= 1u;
    memcpy(old_tx, tx, sizeof tx);
    replies = deliver(&service, &app, &context, corrupt, sizeof corrupt, 1083, tx, &written);
    check("bad CRC is silent and cannot keep alive", replies == 0 && written == 0 &&
          memcmp(tx, old_tx, sizeof tx) == 0 && service.watchdog.last_valid_ms == 1070);
    const uint8_t noise[] = {0x00, 0x12, 0xAA, 0xAA};
    int noise_replies = deliver(&service, &app, &context, noise, sizeof noise, 1084, tx, &written);
    replies = deliver(&service, &app, &context, heartbeat, sizeof heartbeat, 1090, tx, &written);
    check("noise and bad frame followed by valid frame recover", noise_replies == 0 && replies == 1 &&
          service.watchdog.last_valid_ms == 1090);
    memcpy(old_tx, tx, sizeof tx);
    replies = deliver(&service, &app, &context, incoming_ack, sizeof incoming_ack, 1100, tx, &written);
    int status_replies = deliver(&service, &app, &context, status_initial, sizeof status_initial, 1101, tx, &written);
    check("ACK and STATUS inputs generate no replies or keepalive", replies == 0 && status_replies == 0 &&
          written == 0 && memcmp(tx, old_tx, sizeof tx) == 0 && service.watchdog.last_valid_ms == 1090);

    uint8_t combined[sizeof heartbeat + sizeof query];
    memcpy(combined, heartbeat, sizeof heartbeat);
    memcpy(combined + sizeof heartbeat, query, sizeof query);
    replies = deliver(&service, &app, &context, combined, sizeof combined, 1200, tx, &written);
    check("back to back frames yield two independent replies", replies == 2 && service.parser.used == 0 &&
          service.watchdog.last_valid_ms == 1200);
    bool healthy = comm_watchdog_is_healthy(&service.watchdog, 1700);
    ok = motion_app_step(&app, 0, 0, healthy);
    check("periodic caller turns exact timeout into latched fault", !healthy && !ok &&
          app.state == MOTION_FAULT && app.fault == MOTION_FAULT_COMM_TIMEOUT &&
          app.controller.speed_integrator.integral_v == 0 && app.voltage_applied_v == 0);
    replies = deliver(&service, &app, &context, heartbeat, sizeof heartbeat, 1750, tx, &written);
    check("late heartbeat restores health but preserves FAULT", replies == 1 &&
          comm_watchdog_is_healthy(&service.watchdog, 1750) && app.state == MOTION_FAULT);
    replies = deliver(&service, &app, &context, clear, sizeof clear, 1751, tx, &written);
    bool stopped = app.state == MOTION_STOPPED;
    int start_replies = deliver(&service, &app, &context, start, sizeof start, 1752, tx, &written);
    check("explicit clear then START restores motion state", replies == 1 && stopped &&
          start_replies == 1 && app.state == MOTION_RUNNING && app.voltage_applied_v == 0);

    UartService fresh = {0};
    MotionApp stopped_app = {0};
    if (!uart_service_init(&fresh, 500) || !init_app(&stopped_app)) return 3;
    UartCommandContext misleading = context;
    misleading.communication_ok = true;
    replies = deliver(&fresh, &stopped_app, &misleading, start, sizeof start, 2000, tx, &written);
    check("caller true cannot bypass missing initial valid message", replies == 1 &&
          matches(tx, written, ack_start_rejected, sizeof ack_start_rejected) &&
          stopped_app.state == MOTION_STOPPED && fresh.watchdog.last_valid_ms == 2000);

    memcpy(saved_service, &service, sizeof service);
    memcpy(saved_app, &app, sizeof app);
    memcpy(old_tx, tx, sizeof tx);
    written = 777;
    result = uart_service_receive_byte(&service, &app, 0xAA, 1800, &context, tx, sizeof tx - 1, &written);
    check("short capacity rejected before consuming or executing", result == UART_SERVICE_ERROR &&
          written == 777 && memcmp(old_tx, tx, sizeof tx) == 0 &&
          memcmp(saved_service, &service, sizeof service) == 0 && memcmp(saved_app, &app, sizeof app) == 0);
    bool nulls = uart_service_receive_byte(NULL, &app, 0, 1800, &context, tx, sizeof tx, &written) == UART_SERVICE_ERROR &&
        uart_service_receive_byte(&service, NULL, 0, 1800, &context, tx, sizeof tx, &written) == UART_SERVICE_ERROR &&
        uart_service_receive_byte(&service, &app, 0, 1800, NULL, tx, sizeof tx, &written) == UART_SERVICE_ERROR &&
        uart_service_receive_byte(&service, &app, 0, 1800, &context, NULL, sizeof tx, &written) == UART_SERVICE_ERROR &&
        uart_service_receive_byte(&service, &app, 0, 1800, &context, tx, sizeof tx, NULL) == UART_SERVICE_ERROR;
    check("NULL entry arguments leave objects and outputs unchanged", nulls && written == 777 &&
          memcmp(old_tx, tx, sizeof tx) == 0 && memcmp(saved_service, &service, sizeof service) == 0 &&
          memcmp(saved_app, &app, sizeof app) == 0);
    UartCommandContext invalid_context = context;
    invalid_context.max_abs_position_mrad = 0;
    result = uart_service_receive_byte(&service, &app, 0xAA, 1800, &invalid_context, tx, sizeof tx, &written);
    check("invalid context range is rejected without consuming", result == UART_SERVICE_ERROR && written == 777 &&
          memcmp(old_tx, tx, sizeof tx) == 0 && memcmp(saved_service, &service, sizeof service) == 0);

    /* 上下文必须使用调用方当前反馈，不能悄悄替换成app里的旧缓存。 */
    if (!uart_service_init(&fresh, 500) || !init_app(&stopped_app)) return 3;
    UartCommandContext fresh_context = context;
    fresh_context.measured_position_rad = .4f;
    fresh_context.measured_speed_rad_s = .2f;
    if (deliver(&fresh, &stopped_app, &fresh_context, heartbeat, sizeof heartbeat, 3000, tx, &written) != 1) return 3;
    replies = deliver(&fresh, &stopped_app, &fresh_context, start, sizeof start, 3001, tx, &written);
    check("START adopts caller current feedback instead of cached values", replies == 1 &&
          matches(tx, written, ack_start_ok, sizeof ack_start_ok) &&
          stopped_app.sample.measured_position_rad == .4f &&
          stopped_app.sample.measured_speed_rad_s == .2f && stopped_app.sample.feedback_valid);

    if (!uart_service_init(&fresh, 500) || !init_app(&stopped_app)) return 3;
    fresh_context.measured_position_rad = NAN;
    if (deliver(&fresh, &stopped_app, &fresh_context, heartbeat, sizeof heartbeat, 3100, tx, &written) != 1) return 3;
    replies = deliver(&fresh, &stopped_app, &fresh_context, start, sizeof start, 3101, tx, &written);
    check("invalid current feedback cannot be hidden by finite old cache", replies == 1 &&
          matches(tx, written, ack_start_rejected, sizeof ack_start_rejected) &&
          stopped_app.state == MOTION_STOPPED && !stopped_app.sample.feedback_valid &&
          isnan(fresh_context.measured_position_rad) && fresh.watchdog.last_valid_ms == 3101);

    /* 前七次不能启动；最后字节只执行一次，重复execute会得到REJECTED而非OK。 */
    if (!uart_service_init(&fresh, 500) || !init_app(&stopped_app)) return 3;
    fresh_context.measured_position_rad = .4f;
    if (deliver(&fresh, &stopped_app, &fresh_context, heartbeat, sizeof heartbeat, 4000, tx, &written) != 1) return 3;
    bool waits_for_frame = true;
    for (size_t i = 0; i < sizeof start - 1; ++i)
    {
        result = uart_service_receive_byte(&fresh, &stopped_app, start[i], 4001 + (uint32_t)i,
                                          &fresh_context, tx, sizeof tx, &written);
        waits_for_frame = waits_for_frame && result == UART_SERVICE_NO_REPLY && written == 0 &&
            stopped_app.state == MOTION_STOPPED && fresh.watchdog.last_valid_ms == 4000;
    }
    result = uart_service_receive_byte(&fresh, &stopped_app, start[sizeof start - 1], 4008,
                                      &fresh_context, tx, sizeof tx, &written);
    check("START waits for last byte and executes once for the complete frame", waits_for_frame &&
          result == UART_SERVICE_REPLY_READY && matches(tx, written, ack_start_ok, sizeof ack_start_ok) &&
          stopped_app.state == MOTION_RUNNING && fresh.parser.used == 0 && fresh.watchdog.last_valid_ms == 4008);

    printf("Checks: %u, failed: %u\n", checks, failures);
    return failures ? 1 : 0;
}
