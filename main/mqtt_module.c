#include "mqtt_module.h"
#include "hardware_config.h"
#include "mqtt_config.h"
#include "gnss_module.h"
#include "gpio_module.h"
#include "battery_module.h"
#include "motion_sensor.h"
#include "tracking_policy.h"
#include "device_id.h"
#include "ct_proto.h"
#include "gnss_diag.h"
#include "ct_config.h"
#include "fence_run.h"
#include "stim_run.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "driver/uart.h"
#include "driver/gpio.h"
#include "driver/adc.h"
#include "esp_log.h"
#include "esp_adc_cal.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_sleep.h"
#include "esp_attr.h"
#include "driver/rtc_io.h"

static const char *TAG = "MQTT";

/* 模组总线互斥：周期上报任务和手动上报任务都要独占 UART1 + 模组电源，
 * 不加锁的话两边会同时发 AT，响应互相串味。mqtt_init() 里创建。 */
static SemaphoreHandle_t s_modem_mutex = NULL;

static bool modem_bus_lock(uint32_t timeout_ms)
{
    if (s_modem_mutex == NULL) { return true; }   // 尚未初始化，退化为不加锁
    TickType_t t = (timeout_ms == portMAX_DELAY) ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
    return xSemaphoreTake(s_modem_mutex, t) == pdTRUE;
}

static void modem_bus_unlock(void)
{
    if (s_modem_mutex != NULL) { xSemaphoreGive(s_modem_mutex); }
}

// 全局状态变量
#if ENABLE_MQTT
static mqtt_state_t mqtt_state = MQTT_STATE_IDLE;
static uint16_t mqtt_msg_id = 1;
static bool mqtt_session_open = false;
#endif

// 简单的串口读互斥，避免URC轮询与同步等待抢读
static volatile bool uart_read_busy = false;

/* 调试保持模式：长按 IO0 进入之后，ESP32 不再对模组发任何 AT。
 * 定义在这里是因为 mqtt_poll_urc() 和 manual_publish_task() 都要看它。 */
static volatile bool s_modem_debug_hold = false;

// 外部依赖的ADC变量（需要从外部提供）
extern esp_adc_cal_characteristics_t *adc_chars;

/* ---------------- deviceId：绑定模组 IMEI ---------------- */
// 取不到 IMEI 时的回退值，便于在云端一眼看出是没读到而不是设备重名
static char s_device_id[24] = "CT-IMEI-UNKNOWN";
static bool s_device_id_valid = false;

const char* device_get_id(void)
{
    return s_device_id;
}

bool device_id_is_imei(void)
{
    return s_device_id_valid;
}

// 拼出 fleet/<deviceId>/<suffix>
void mqtt_build_topic(char *out, size_t out_sz, const char *suffix)
{
    snprintf(out, out_sz, "%s/%s/%s", MQTT_TOPIC_ROOT, device_get_id(), suffix);
}

bool device_fetch_imei(void)
{
    if (s_device_id_valid) {
        return true;   // 已经拿到过，不再重复问模组
    }

    send_at_command("AT+GSN");

    char resp[128];
    int len = uart_read_response(resp, sizeof(resp), 1000);
    if (len > 0) {
        char *p = resp;
        while (*p) {
            if (*p >= '0' && *p <= '9') {
                int digits = 0;
                char *start = p;
                while (p[digits] >= '0' && p[digits] <= '9') digits++;
                if (digits == 15) {          // IMEI 固定 15 位
                    memcpy(s_device_id, start, 15);
                    s_device_id[15] = '\0';
                    s_device_id_valid = true;
                    devid_set_imei(s_device_id);
                    ESP_LOGI(TAG, "IMEI: %s  -> 设备编号 %s", s_device_id, devid_get());
                    return true;
                }
                p += digits;
            } else {
                p++;
            }
        }
    }

    ESP_LOGW(TAG, "Failed to read IMEI, deviceId stays '%s'", s_device_id);
    return false;
}

// AT命令函数
void send_at_command(const char* command)
{
    // 清空接收缓冲区
    uart_flush_input(UART_EG800_NUM);
    char cmd_with_crlf[400];
    snprintf(cmd_with_crlf, sizeof(cmd_with_crlf), "%s\r\n", command);
    uart_write_bytes(UART_EG800_NUM, cmd_with_crlf, strlen(cmd_with_crlf));
    /* AT+QMTCONN 带 MQTT 用户名和密码，日志里只打到 Client ID 为止 */
    if (strncmp(command, "AT+QMTCONN=", 11) == 0) {
        const char *c1 = strchr(command + 11, ',');
        const char *c2 = c1 ? strchr(c1 + 1, ',') : NULL;
        ESP_LOGI("UART1", "Sent: %.*s,\"***\",\"***\"", c2 ? (int)(c2 - command) : 11, command);
    } else {
        ESP_LOGI("UART1", "Sent: %s", command);
    }
}

bool wait_for_ok(uint32_t timeout_ms)
{
    char response[256];
    uint32_t start_time = xTaskGetTickCount();
    uart_read_busy = true;
    while ((xTaskGetTickCount() - start_time) < (timeout_ms / portTICK_PERIOD_MS)) {
        int len = uart_read_response(response, sizeof(response), 500);
        if (len > 0) {
            ESP_LOGI("UART1", "Received: %s", response);
            if (strstr(response, "OK")) {
                uart_read_busy = false;
                return true;
            }
            if (strstr(response, "ERROR")) {
                uart_read_busy = false;
                return false;
            }
        }
        vTaskDelay(50 / portTICK_PERIOD_MS);
    }
    ESP_LOGW(TAG, "Timeout waiting for OK");
    uart_read_busy = false;
    return false;
}

int uart_read_response(char* buffer, int max_len, int timeout_ms)
{
    int total_len = 0;
    int bytes_available;
    TickType_t start_time = xTaskGetTickCount();
    
    while ((xTaskGetTickCount() - start_time) < (timeout_ms / portTICK_PERIOD_MS)) {
        ESP_ERROR_CHECK(uart_get_buffered_data_len(UART_EG800_NUM, (size_t*)&bytes_available));
        
        if (bytes_available > 0) {
            /* 只取"已经在缓冲区里"的字节，超时给 0。
             * 原来请求 max_len(≈500) 字节、超时 50ms —— 永远凑不满 500 字节，
             * 所以每次都实打实阻塞满 50ms。这是每条 AT 固定开销的一半来源。 */
            int want = bytes_available;
            if (want > max_len - total_len - 1) want = max_len - total_len - 1;
            int len = (want > 0) ? uart_read_bytes(UART_EG800_NUM,
                                                   (uint8_t*)buffer + total_len,
                                                   want, 0) : 0;
            if (len > 0) {
                total_len += len;
                buffer[total_len] = '\0';

                // 如果收到完整的响应（包含\r\n），提前返回
                if (strstr(buffer, "\r\n") || strstr(buffer, "OK") || strstr(buffer, "ERROR")) {
                    /* 收尾：把紧跟其后的内容（回显之后的 OK、OK 之后的 URC）一起收进来。
                     * 原来是硬等 100ms 再读一次 —— 另一半固定开销。
                     * 现在 10ms 一格地查，连续 TAIL_QUIET_MS 没有新字节就收尾，
                     * 上限仍是 TAIL_MAX_MS，语义不变，只是不等满。 */
                    const int TAIL_STEP_MS  = 10;
                    const int TAIL_MAX_MS   = 100;
                    const int TAIL_QUIET_MS = 20;
                    int waited = 0, quiet = 0;
                    while (waited < TAIL_MAX_MS && quiet < TAIL_QUIET_MS
                           && total_len < max_len - 1) {
                        vTaskDelay(TAIL_STEP_MS / portTICK_PERIOD_MS);
                        waited += TAIL_STEP_MS;
                        ESP_ERROR_CHECK(uart_get_buffered_data_len(UART_EG800_NUM,
                                                                   (size_t*)&bytes_available));
                        if (bytes_available > 0) {
                            int w2 = bytes_available;
                            if (w2 > max_len - total_len - 1) w2 = max_len - total_len - 1;
                            int len2 = (w2 > 0) ? uart_read_bytes(UART_EG800_NUM,
                                                                  (uint8_t*)buffer + total_len,
                                                                  w2, 0) : 0;
                            if (len2 > 0) {
                                total_len += len2;
                                buffer[total_len] = '\0';
                                quiet = 0;          // 还有话说，重新计静默
                                continue;
                            }
                        }
                        quiet += TAIL_STEP_MS;
                    }
                    break;
                }
            }
        }
        vTaskDelay(10 / portTICK_PERIOD_MS);
    }
    
    return total_len;
}

#if ENABLE_MQTT
static bool wait_for_contains(const char* expected, uint32_t timeout_ms)
{
    char response[512];
    uint32_t start_time = xTaskGetTickCount();
    uart_read_busy = true;
    while ((xTaskGetTickCount() - start_time) < (timeout_ms / portTICK_PERIOD_MS)) {
        int len = uart_read_response(response, sizeof(response), 500);
        if (len > 0) {
            ESP_LOGI("UART1", "Received: %s", response);
            if (strstr(response, expected)) return true;
            if (strstr(response, "ERROR")) return false;
            // 常见MQTT错误URC
            if (strstr(response, "+QMTOPEN: 0,1") || strstr(response, "+QMTOPEN: 0,2")) return false;
            if (strstr(response, "+QMTCONN: 0,1") || strstr(response, "+QMTCONN: 0,2") ||
                strstr(response, "+QMTCONN: 0,3") || strstr(response, "+QMTCONN: 0,4") ||
                strstr(response, "+QMTCONN: 0,5")) return false;
        }
        vTaskDelay(50 / portTICK_PERIOD_MS);
    }
    ESP_LOGW(TAG, "Timeout waiting for: %s", expected);
    uart_read_busy = false;
    return false;
}

static bool wait_for_ok_then_contains(const char* expected_urc, uint32_t timeout_ms)
{
    char response[512];
    uint32_t start_time = xTaskGetTickCount();
    bool got_ok = false;
    uart_read_busy = true;
    while ((xTaskGetTickCount() - start_time) < (timeout_ms / portTICK_PERIOD_MS)) {
        int len = uart_read_response(response, sizeof(response), 500);
        if (len > 0) {
            ESP_LOGI("UART1", "Received: %s", response);
            if (!got_ok && strstr(response, "OK")) {
                got_ok = true; // 已收到OK，继续等待URC
            }
            if (strstr(response, expected_urc)) return true;
            if (strstr(response, "ERROR")) return false;
            // 常见MQTT错误URC
            if (strstr(response, "+QMTOPEN: 0,1") || strstr(response, "+QMTOPEN: 0,2")) return false;
            if (strstr(response, "+QMTCONN: 0,1") || strstr(response, "+QMTCONN: 0,2") ||
                strstr(response, "+QMTCONN: 0,3") || strstr(response, "+QMTCONN: 0,4") ||
                strstr(response, "+QMTCONN: 0,5")) return false;
        }
        vTaskDelay(50 / portTICK_PERIOD_MS);
    }
    ESP_LOGW(TAG, "Timeout waiting for URC: %s", expected_urc);
    uart_read_busy = false;
    return false;
}

/* ============ 开机/联网时序：等事件，不盲等 ============
 * 这几个函数全部建立在现有的 send_at_command / wait_for_ok / uart_read_response
 * 之上，不改 AT 收发内核。
 * ====================================================== */

/* 等 UART 静默。模组开机会连着吐 RDY / Call Ready / PB Done 等 URC，
 * 与其死等固定秒数，不如等它自己说完：连续 quiet_ms 没新字节就返回。 */
static void drain_until_quiet(uint32_t quiet_ms, uint32_t max_ms)
{
    char buf[256];
    TickType_t t0 = xTaskGetTickCount();
    TickType_t last_rx = t0;
    while ((xTaskGetTickCount() - t0) < pdMS_TO_TICKS(max_ms)) {
        int len = uart_read_bytes(UART_EG800_NUM, (uint8_t*)buf, sizeof(buf) - 1,
                                  pdMS_TO_TICKS(20));
        if (len > 0) {
            buf[len] = '\0';
            last_rx = xTaskGetTickCount();
            if (strstr(buf, "RDY") || strstr(buf, "Call Ready") ||
                strstr(buf, "SMS Ready") || strstr(buf, "PB Done")) {
                ESP_LOGI(TAG, "  开机 URC: %s", buf);
            }
        } else if ((xTaskGetTickCount() - last_rx) >= pdMS_TO_TICKS(quiet_ms)) {
            break;
        }
    }
}

/* 等模组开机后吐出 RDY。取代"打完 PWRKEY 盲等 2 秒"。 */
static bool wait_boot_rdy(uint32_t timeout_ms)
{
    char buf[256];
    char acc[512];
    size_t acc_len = 0;
    acc[0] = '\0';
    TickType_t t0 = xTaskGetTickCount();
    while ((xTaskGetTickCount() - t0) < pdMS_TO_TICKS(timeout_ms)) {
        int len = uart_read_bytes(UART_EG800_NUM, (uint8_t*)buf, sizeof(buf) - 1,
                                  pdMS_TO_TICKS(20));
        if (len > 0) {
            buf[len] = '\0';
            if (acc_len + len < sizeof(acc) - 1) {
                memcpy(acc + acc_len, buf, len);
                acc_len += len;
                acc[acc_len] = '\0';
            } else {
                acc_len = 0; acc[0] = '\0';       // 溢出就重来，只关心是否出现 RDY
            }
            if (strstr(acc, "RDY")) { return true; }
        }
    }
    return false;
}

/* 反复发 AT 直到模组应答。比"盲等 N 秒让模组稳定"准确：
 * 模组什么时候能收命令，它自己说了算。 */
static bool wait_modem_responsive(uint32_t timeout_ms)
{
    TickType_t t0 = xTaskGetTickCount();
    int tries = 0;
    while ((xTaskGetTickCount() - t0) < pdMS_TO_TICKS(timeout_ms)) {
        tries++;
        send_at_command("AT");
        if (wait_for_ok(500)) {
            ESP_LOGI(TAG, "  模组已响应 AT（第 %d 次，用时 %lu ms）", tries,
                     (unsigned long)((xTaskGetTickCount() - t0) * portTICK_PERIOD_MS));
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    ESP_LOGW(TAG, "  模组 %lu ms 内没有响应 AT", (unsigned long)timeout_ms);
    return false;
}

/* 轮询一条查询命令，直到响应里出现 want（或 want2）。用于等 SIM 就绪、等注网。 */
static bool poll_until(const char *cmd, const char *want, const char *want2,
                       uint32_t timeout_ms, uint32_t interval_ms, const char *what)
{
    char resp[256];
    TickType_t t0 = xTaskGetTickCount();
    TickType_t last_note = t0;
    int polls = 0;

    while ((xTaskGetTickCount() - t0) < pdMS_TO_TICKS(timeout_ms)) {
        polls++;
        send_at_command(cmd);
        int n = uart_read_response(resp, sizeof(resp), 1500);
        if (n > 0 && (strstr(resp, want) || (want2 && strstr(resp, want2)))) {
            ESP_LOGI(TAG, "  %s 就绪，用时 %lu ms（查询 %d 次）", what,
                     (unsigned long)((xTaskGetTickCount() - t0) * portTICK_PERIOD_MS), polls);
            return true;
        }
        // 长步骤每 5 秒报一次进度，免得刷屏也免得看不到在干嘛
        if ((xTaskGetTickCount() - last_note) >= pdMS_TO_TICKS(5000)) {
            last_note = xTaskGetTickCount();
            for (int k = 0; k < n; ++k) {
                if (resp[k] == '\r' || resp[k] == '\n') { resp[k] = ' '; }
            }
            ESP_LOGI(TAG, "  等 %s ... 已 %lu 秒，最近响应: %.60s", what,
                     (unsigned long)((xTaskGetTickCount() - t0) * portTICK_PERIOD_MS / 1000),
                     n > 0 ? resp : "(无)");
        }
        vTaskDelay(pdMS_TO_TICKS(interval_ms));
    }
    ESP_LOGW(TAG, "  %s 等待超时（%lu ms，查询 %d 次）", what,
             (unsigned long)timeout_ms, polls);
    return false;
}

/* ---- 时序打点：每一步花多久，直接从串口读 ---- */
#define AT_SEQ_MAX_STEPS 16
static struct { const char *name; uint32_t ms; } s_steps[AT_SEQ_MAX_STEPS];
static int        s_step_n = 0;
static TickType_t s_step_t0, s_seq_t0;

static void seq_begin(void) { s_step_n = 0; s_seq_t0 = s_step_t0 = xTaskGetTickCount(); }
static void seq_step_reset(void) { s_step_t0 = xTaskGetTickCount(); }

static void step(const char *name)
{
    TickType_t now = xTaskGetTickCount();
    uint32_t ms = (uint32_t)((now - s_step_t0) * portTICK_PERIOD_MS);
    s_step_t0 = now;
    if (s_step_n < AT_SEQ_MAX_STEPS) {
        s_steps[s_step_n].name = name;
        s_steps[s_step_n].ms   = ms;
        s_step_n++;
    }
    ESP_LOGI("TIMING", "  %-26s %5lu ms", name, (unsigned long)ms);
}

static void seq_report(const char *title)
{
    uint32_t total = (uint32_t)((xTaskGetTickCount() - s_seq_t0) * portTICK_PERIOD_MS);
    ESP_LOGW("TIMING", "======== %s 耗时汇总 ========", title);
    for (int i = 0; i < s_step_n; ++i) {
        ESP_LOGW("TIMING", "  %-26s %6lu ms  %3d%%", s_steps[i].name,
                 (unsigned long)s_steps[i].ms,
                 total ? (int)(s_steps[i].ms * 100 / total) : 0);
    }
    ESP_LOGW("TIMING", "  %-26s %6lu ms", "总计", (unsigned long)total);
}

/* ---- 网络诊断：把模组当前的 APN / 运营商 / 制式 / 信号打出来 ----
 * 纯查询，不改任何配置。4 条 AT 约 120 ms，对上报耗时影响可忽略。
 * 放在注网成功之后：这时 COPS/QNWINFO 才有有效值。
 * 不想要的话把 MODEM_NET_DIAG 定义成 0。 */
#ifndef MODEM_NET_DIAG
#define MODEM_NET_DIAG 1
#endif

#if MODEM_NET_DIAG
static void net_diag_one(const char *cmd, const char *what)
{
    char resp[256];
    send_at_command(cmd);
    int n = uart_read_response(resp, sizeof(resp), 2000);
    if (n <= 0) { ESP_LOGW(TAG, "  [诊断] %-10s %s -> 无响应", what, cmd); return; }
    /* 换行压成空格，一行一条好看 */
    for (int k = 0; k < n; ++k) {
        if (resp[k] == '\r' || resp[k] == '\n') { resp[k] = ' '; }
    }
    ESP_LOGI(TAG, "  [诊断] %-10s %s", what, resp);
}

static void net_diag_dump(void)
{
    ESP_LOGI(TAG, "---- 网络诊断（只读，不改配置）----");
    net_diag_one("AT+CGDCONT?", "APN/PDP");   // context 1 实际用的 APN
    net_diag_one("AT+COPS?",    "运营商");     // 注册到谁、什么制式
    net_diag_one("AT+QNWINFO",  "频段");       // 制式/频段，为后面锁频做准备
    net_diag_one("AT+CSQ",      "信号");       // rssi,ber  (99,99 = 未知)
    ESP_LOGI(TAG, "-----------------------------------");
}
#else
static void net_diag_dump(void) { }
#endif
/* ---- APN 按 SIM 卡自动选（表在 mqtt_config.h 的 APN_TABLE）---- */
#ifndef APN_TABLE
#define APN_TABLE
#endif
#ifndef APN_FALLBACK_FAILS
#define APN_FALLBACK_FAILS 6
#endif
typedef struct { const char *iccid_prefix; const char *apn; } apn_entry_t;
static const apn_entry_t s_apn_table[] = { APN_TABLE };
#define APN_TABLE_N ((int)(sizeof(s_apn_table) / sizeof(s_apn_table[0])))

static RTC_DATA_ATTR uint8_t s_apn_fails;     /* 连续联网失败次数（深睡保留） */
static RTC_DATA_ATTR bool    s_apn_use_alt;   /* true = 兜底中：用空 APN */

static void apn_note_fail(const char *why)
{
    if (s_apn_fails < 255) s_apn_fails++;
    ESP_LOGW(TAG, "  联网失败（%s），连续 %d/%d 次", why, s_apn_fails, APN_FALLBACK_FAILS);
    if (s_apn_fails >= APN_FALLBACK_FAILS) {
        s_apn_fails = 0;
        s_apn_use_alt = !s_apn_use_alt;
        ESP_LOGW(TAG, "  APN 兜底：下次联网改用%s",
                 s_apn_use_alt ? "空 APN（网络按签约分配）" : "表里的 APN");
    }
}

static void apn_note_ok(void) { s_apn_fails = 0; }

/* 读 ICCID，读不到给空串 */
static void apn_read_iccid(char *out, size_t out_sz)
{
    char resp[96];
    out[0] = '\0';
    send_at_command("AT+QCCID");
    int n = uart_read_response(resp, sizeof(resp), 1000);
    if (n <= 0) return;
    const char *p = strstr(resp, "+QCCID: ");
    if (!p) return;
    p += 8;
    size_t i = 0;
    while (i < out_sz - 1 && ((p[i] >= '0' && p[i] <= '9') || p[i] == 'F' || p[i] == 'f')) {
        out[i] = p[i];
        i++;
    }
    out[i] = '\0';
}

/* 读模组里 context 1 的 APN。没定义 context 1 当作空串；没响应返回 false。 */
static bool apn_read_cid1(char *out, size_t out_sz)
{
    char resp[256];
    out[0] = '\0';
    send_at_command("AT+CGDCONT?");
    int n = uart_read_response(resp, sizeof(resp), 2000);
    if (n <= 0 || !strstr(resp, "OK")) return false;
    const char *p = strstr(resp, "+CGDCONT: 1,");
    if (!p) return true;
    /* +CGDCONT: 1,"IP","<apn>",...  → APN 在第 3 个和第 4 个引号之间 */
    for (int q = 0; q < 3 && p; ++q) {
        p = strchr(p, '"');
        if (p) p++;
    }
    if (!p) return true;
    const char *e = strchr(p, '"');
    if (!e) return false;
    size_t len = (size_t)(e - p);
    if (len >= out_sz) len = out_sz - 1;
    memcpy(out, p, len);
    out[len] = '\0';
    return true;
}

/* 按卡选 APN：返回要用的 APN；NULL = 表里没有，不动模组 */
static const char *apn_pick(const char *iccid)
{
    if (s_apn_use_alt) return "";
    for (int i = 0; i < APN_TABLE_N; ++i) {
        const char *pre = s_apn_table[i].iccid_prefix;
        if (iccid[0] && strncmp(iccid, pre, strlen(pre)) == 0) return s_apn_table[i].apn;
    }
    return NULL;
}

/* 核对并（必要时）改写模组里的 APN。要求 CFUN=1、SIM 已就绪。
 * 返回 false = CFUN 切换失败（本次联网判失败）；写 APN 失败不算，照常继续。 */
static bool apn_ensure(void)
{
    char iccid[24];
    apn_read_iccid(iccid, sizeof(iccid));
    const char *want = apn_pick(iccid);
    ESP_LOGI(TAG, "  APN：卡 %s → %s%s", iccid[0] ? iccid : "(读不到 ICCID)",
             want ? (want[0] ? want : "空（网络分配）") : "表里没有，不动模组",
             s_apn_use_alt ? "（兜底中）" : "");
    if (!want) return true;

    char cur[64];
    if (!apn_read_cid1(cur, sizeof(cur))) {
        ESP_LOGW(TAG, "  读不到模组里的 APN，这次不改");
        return true;
    }
    if (strcmp(cur, want) == 0) {
        ESP_LOGI(TAG, "  模组里已是 \"%s\"，不用改", cur);
        return true;
    }

    ESP_LOGW(TAG, "  模组里是 \"%s\"，改成 \"%s\"（CFUN=0 → CGDCONT → CFUN=1）", cur, want);
    send_at_command("AT+CFUN=0");
    if (!wait_for_ok(15000)) {
        ESP_LOGW(TAG, "  CFUN=0 失败");
        return false;
    }
    char cmd[128];
    snprintf(cmd, sizeof(cmd), "AT+CGDCONT=1,\"IP\",\"%s\"", want);
    send_at_command(cmd);
    bool set_ok = wait_for_ok(5000);
    if (!set_ok) ESP_LOGW(TAG, "  写 APN 失败，模组里仍是旧的，照常继续");
    send_at_command("AT+CFUN=1");
    if (!wait_for_ok(15000)) {
        ESP_LOGW(TAG, "  CFUN=1 失败");
        return false;
    }
    if (!poll_until("AT+CPIN?", "READY", NULL, MODEM_SIM_TIMEOUT_MS, 150, "SIM 卡（改 APN 后）")) {
        ESP_LOGW(TAG, "  改 APN 后 SIM 没就绪");
    }
    if (set_ok) ESP_LOGI(TAG, "  APN 已改成 \"%s\"（存在模组里，下次不用再改）", want);
    return true;
}

bool mqtt_init_network(void)
{
    ESP_LOGI(TAG, "Initializing 4G network...");
    seq_step_reset();   // 每次 attempt 重新计时

    /* 0. 等模组把开机 URC 说完。原来是死等 3 秒，现在静默 300 ms 就走。 */
    drain_until_quiet(MODEM_DRAIN_QUIET_MS, MODEM_DRAIN_MAX_MS);
    step("清开机 URC");

    /* 1. 等模组能收命令。
     * 原来是"AT 握手最多 5 次"+ 后面 CFUN 之后再盲等 3 秒"让模组稳定"，
     * 现在合并成一件事：一直发 AT 直到它回 OK —— 回了就说明真的稳定了。 */
    if (!wait_modem_responsive(MODEM_AT_READY_TIMEOUT_MS)) {
        ESP_LOGW(TAG, "Module not responding to AT command");
        return false;
    }
    step("等模组响应 AT");

    // 2. 关回显 + 读 IMEI
    send_at_command("ATE0");
    wait_for_ok(1000);
    device_fetch_imei();
    step("ATE0 + 读 IMEI");

    /* 3. 射频功能。先查再设 —— 刚上电通常本来就是 CFUN=1，
     * 无条件发 CFUN=1 会让模组重跑一遍射频初始化，白白多花几秒。 */
    send_at_command("AT+CFUN?");
    bool cfun_ok = wait_for_contains("+CFUN: 1", 2000);
    if (!cfun_ok) {
        ESP_LOGI(TAG, "  CFUN 不是 1，设置全功能模式...");
        send_at_command("AT+CFUN=1");
        if (!wait_for_ok(15000)) {
            ESP_LOGW(TAG, "Failed to set full functionality mode");
            return false;
        }
    } else {
        ESP_LOGI(TAG, "  CFUN 已经是 1，跳过设置");
    }
    step("CFUN 查/设");

    /* 4. 等 SIM 就绪。原来只发一次 CPIN? 就往下走，模组还没准备好也不管。 */
    if (!poll_until("AT+CPIN?", "READY", NULL,
                    MODEM_SIM_TIMEOUT_MS, 150, "SIM 卡")) {
        ESP_LOGW(TAG, "SIM card not ready");
    }
    step("等 SIM 就绪");

    /* 5. APN：按 SIM 卡自动选，模组里不一样才改（mqtt_config.h 的 APN_TABLE） */
    if (!apn_ensure()) {
        apn_note_fail("改 APN");
        return false;
    }
    step("APN 核对");

    /* 6. 等注册上网。
     * 原代码没有这一步，没注上网就直接发 CGACT，会一路卡到 CGACT 的 30 秒
     * 超时然后整轮判失败重来。先确认注册再激活，失败也能早点知道原因。
     * +CEREG: n,1 = 已注册本网，n,5 = 漫游注册。 */
    if (!poll_until("AT+CEREG?", ",1", ",5",
                    MODEM_REG_TIMEOUT_MS, 400, "网络注册")) {
        ESP_LOGW(TAG, "未能在超时内注册到网络（信号 / SIM / 天线 / APN？）");
        apn_note_fail("注网超时");
        return false;
    }
    step("等注网");

    /* 注网成功后 dump 一次：APN 是什么、注到哪家、什么频段、信号多少。 */
    net_diag_dump();
    step("网络诊断");

    /* 7. 激活 PDP。先查，已经激活就跳过。 */
    send_at_command("AT+CGACT?");
    if (wait_for_contains("+CGACT: 1,1", 2000)) {
        ESP_LOGI(TAG, "  PDP 已激活，跳过");
    } else {
        send_at_command("AT+CGACT=1,1");
        if (!wait_for_ok(30000)) {
            ESP_LOGW(TAG, "Failed to activate PDP context");
            apn_note_fail("激活 PDP");
            return false;
        }
    }
    step("激活 PDP");

    ESP_LOGI(TAG, "4G network initialized successfully");
    return true;
}

/* 0.6.1：本次连接用的是不是缓存接收（AT+QMTCFG="recv/mode",0,1,1 设成功了）。
 * 缓存模式：下行先存在模组里（5 个位置），模组只吐「+QMTRECV: 0,<位置>」通知，
 * 由 mqtt_drain_downlinks() 用 AT+QMTRECV 读出来。见 RECV_TEST.md。 */
static bool s_recv_buffered;
static int  s_drain_full;    /* 本次连接里 drain 时看到过「全满」的次数（溢出补救用） */
/* 0.6.2：最后一次查缓存之前的 RI 计数。RI 计数比它大 = 之后模组又吐过通知（可能有新下行），该再读一遍 */
static uint32_t s_ri_at_query;

/* force=false：没有会话就直接返回，不发无用的 QMTDISC/QMTCLOSE。
 * force=true ：重试路径用，socket 可能半开，必须强拆。 */
static bool do_disconnect(bool force)
{
    if (!mqtt_session_open && !force) {
        ESP_LOGI(TAG, "无 MQTT 会话，跳过 QMTDISC/QMTCLOSE");
        return true;
    }

    ESP_LOGI(TAG, "Closing MQTT connection...");

    // 1. 断开MQTT客户端连接
    send_at_command("AT+QMTDISC=0");
    bool disc_ok = wait_for_ok_then_contains("+QMTDISC: 0,0", 5000);

    // 2. 关闭MQTT网络连接
    send_at_command("AT+QMTCLOSE=0");
    bool close_ok = wait_for_ok_then_contains("+QMTCLOSE: 0,0", 5000);

    /* 收到 +QMTCLOSE: 0,0 就说明真的关完了，不需要再盲等 1 秒。
     * 只有在没等到 URC（可能是 ERROR / 超时）时才给模组一点缓冲。 */
    if (!close_ok) {
        ESP_LOGW(TAG, "未收到 QMTCLOSE URC（disc=%d close=%d），补 200ms 缓冲",
                 disc_ok, close_ok);
        vTaskDelay(200 / portTICK_PERIOD_MS);
    }

    ESP_LOGI(TAG, "MQTT connection closed");
    mqtt_session_open = false;
    return true;
}

bool mqtt_disconnect_broker(void)
{
    return do_disconnect(false);
}

bool mqtt_connect_broker(void)
{
    ESP_LOGI(TAG, "Connecting to MQTT broker...");
    
    // 最多尝试3次连接
    for (int attempt = 1; attempt <= 3; ++attempt) {
        ESP_LOGI(TAG, "Attempt %d/3: Cleaning up and connecting...", attempt);
        /* 第 1 次：模组刚开机、没有会话时直接跳过清理。
         * 第 2/3 次：上一轮可能把 socket 留成半开，强制拆掉再来。 */
        bool cleaned = (mqtt_session_open || attempt > 1);
        do_disconnect(attempt > 1);
        if (cleaned) {
            vTaskDelay(300 / portTICK_PERIOD_MS);   // 只在真拆过连接时给缓冲
        }

        // 1. 配置MQTT服务器版本
        ESP_LOGI(TAG, "Step 1: Setting MQTT version...");
        send_at_command("AT+QMTCFG=\"version\",0,4");
        if (!wait_for_ok(3000)) {
            ESP_LOGW(TAG, "Failed to set MQTT version (attempt %d)", attempt);
            goto connect_fail_delay;
        }
        
        // 2. 设置MQTT保持连接时间
        ESP_LOGI(TAG, "Step 2: Setting keepalive interval...");
        char keepalive_cmd[64];
        snprintf(keepalive_cmd, sizeof(keepalive_cmd), "AT+QMTCFG=\"keepalive\",0,%d", MQTT_KEEPALIVE);
        send_at_command(keepalive_cmd);
        if (!wait_for_ok(3000)) {
            ESP_LOGW(TAG, "Failed to set keepalive (attempt %d)", attempt);
            goto connect_fail_delay;
        }
        
        /* 2b. 下行接收模式（每次连接前都设，不依赖模组记住）。
         *  0.6.1 默认缓存模式（CT_RECV_BUFFERED=1）：AT+QMTCFG="recv/mode",0,1,1
         *     消息存在模组里，读出来是 +QMTRECV: 0,<msgid>,"<topic>",<len>,"<payload>"
         *  设不上 → 这一轮退回 0.6.0 的直接吐出（0,0,1），不算连接失败，照常收下行、照常上报。 */
        s_recv_buffered = false;
#if CT_RECV_BUFFERED
        send_at_command("AT+QMTCFG=\"recv/mode\",0,1,1");
        if (wait_for_ok(2000)) {
            s_recv_buffered = true;
            ESP_LOGI(TAG, "下行：缓存接收模式");
        } else {
            ESP_LOGW(TAG, "模组不接受缓存接收模式，这一轮退回直接接收（0.6.0 方式）");
        }
#endif
        if (!s_recv_buffered) {
            send_at_command("AT+QMTCFG=\"recv/mode\",0,0,1");
            if (!wait_for_ok(2000)) {
                ESP_LOGW(TAG, "模组不支持 recv/mode 带长度，下行按无长度格式解析");
            }
        }

        // 3. 打开MQTT网络连接
        ESP_LOGI(TAG, "Step 3: Opening MQTT network connection...");
        char open_cmd[256];
        snprintf(open_cmd, sizeof(open_cmd), "AT+QMTOPEN=0,\"%s\",%d", MQTT_BROKER_HOST, MQTT_BROKER_PORT);
        send_at_command(open_cmd);
        if (!wait_for_ok_then_contains("+QMTOPEN: 0,0", 15000)) {
            ESP_LOGW(TAG, "Failed to open MQTT network connection (attempt %d)", attempt);
            goto connect_fail_delay;
        }
        
        // 4. 连接MQTT客户端
        ESP_LOGI(TAG, "Step 4: Connecting MQTT client...");
        char conn_cmd[256];
        snprintf(conn_cmd, sizeof(conn_cmd), "AT+QMTCONN=0,\"%s\",\"%s\",\"%s\"", 
                 devid_get(), MQTT_USERNAME, MQTT_PASSWORD);   /* Client ID = 设备编号 */
        send_at_command(conn_cmd);
        if (!wait_for_ok_then_contains("+QMTCONN: 0,0,0", 10000)) {
            ESP_LOGW(TAG, "Failed to connect MQTT client (attempt %d)", attempt);
            goto connect_fail_delay;
        }

        ESP_LOGI(TAG, "Connected to MQTT broker successfully (attempt %d)", attempt);
        step("连 broker");
        mqtt_session_open = true;
        s_drain_full = 0;
        apn_note_ok();
        return true;

connect_fail_delay:
        mqtt_disconnect_broker();
        mqtt_session_open = false;
        if (attempt < 3) {
            ESP_LOGW(TAG, "Connect attempt %d failed, retry after delay...", attempt);
            vTaskDelay(2000 / portTICK_PERIOD_MS);
        }
    }

    ESP_LOGW(TAG, "All connection attempts failed");
    apn_note_fail("连 broker");
    return false;
}

bool mqtt_publish_message(const char* topic, const char* message)
{
    ESP_LOGI(TAG, "Publishing to topic: %s", topic);
    
    char pub_cmd[512];
    snprintf(pub_cmd, sizeof(pub_cmd), "AT+QMTPUBEX=0,0,%d,0,\"%s\",%d", 
             MQTT_QOS_LEVEL, topic, (int)strlen(message));
    send_at_command(pub_cmd);
    
    if (!wait_for_contains(">", 3000)) {
        return false;
    }
    
    // 发送消息内容
    uart_write_bytes(UART_EG800_NUM, message, strlen(message));

    // 等待发布完成URC
    if (!wait_for_contains("+QMTPUBEX: 0,0,0", 5000)) {
        ESP_LOGW(TAG, "Publish ack not received for msgId=0");
        return false;
    }
    
    ESP_LOGI(TAG, "Message published successfully");
    step("发布消息");
    return true;
}

/* QoS 0/1 + retain。ct/v1 用 QoS 1：模组收到 PUBACK 才回 +QMTPUBEX: 0,<msgid>,0
 * （<result> 1 = 正在重传，2 = 失败）。QoS 0 时 msgid 必须为 0。 */
bool mqtt_publish_ex(const char* topic, const char* message, int qos, bool retain)
{
    static uint16_t s_msgid = 0;
    uint16_t id = 0;
    if (qos > 0) {
        s_msgid = (uint16_t)((s_msgid % 65535U) + 1U);
        id = s_msgid;
    }

    char pub_cmd[160];
    snprintf(pub_cmd, sizeof(pub_cmd), "AT+QMTPUBEX=0,%u,%d,%d,\"%s\",%d",
             (unsigned)id, qos, retain ? 1 : 0, topic, (int)strlen(message));
    send_at_command(pub_cmd);
    if (!wait_for_contains(">", 3000)) {
        ESP_LOGW(TAG, "QMTPUBEX 没给出 '>' 提示符（%s）", topic);
        return false;
    }
    uart_write_bytes(UART_EG800_NUM, message, strlen(message));

    char want[40];
    snprintf(want, sizeof(want), "+QMTPUBEX: 0,%u,0", (unsigned)id);
    if (!wait_for_contains(want, qos > 0 ? 15000 : 5000)) {
        ESP_LOGW(TAG, "没等到 %s（%s）", want, topic);
        return false;
    }
    step(retain ? "发布(retained)" : "发布");
    return true;
}

/* ================= 下行：订阅 + 收 retained =================
 * 一条 AT+QMTSUB 订阅所有 topic，broker 回 SUBACK 后立刻把 retained 消息推过来。
 * 在 window_ms 内把模组吐出的东西全收进缓冲，再统一解析 +QMTRECV。
 * 消息很小（每条几百字节），一次全收完比边收边解析简单可靠。 */

#define SUBCOLLECT_BUF   4096
#define SUBACK_TIMEOUT_MS 10000

/* 解析缓冲里所有 +QMTRECV，逐条回调。兼容有长度 / 无长度两种格式 */
static int parse_qmtrecv(char *buf, int len, mqtt_recv_cb_t cb)
{
    int n = 0;
    char *p = buf, *end = buf + len;
    while (p < end && (p = strstr(p, "+QMTRECV: ")) != NULL) {
        char *q = p + 10;
        /* <client_idx>,<msgid>, */
        char *c1 = strchr(q, ',');
        char *c2 = c1 ? strchr(c1 + 1, ',') : NULL;
        if (!c2 || c2[1] != '"') { p = q; continue; }
        char *topic = c2 + 2;
        char *tq = strchr(topic, '"');
        if (!tq || tq[1] != ',') { p = q; continue; }
        *tq = '\0';
        char *r = tq + 2;
        char *payload = NULL;
        int plen = -1;

        if (*r >= '0' && *r <= '9') {
            /* 有长度：<len>,"<payload>" */
            plen = (int)strtol(r, &r, 10);
            if (r[0] == ',' && r[1] == '"' && r + 2 + plen <= end) {
                payload = r + 2;
                p = payload + plen;
            }
        } else if (*r == '"') {
            /* 无长度：payload 到 "\r\n 为止 */
            payload = r + 1;
            char *e = strstr(payload, "\"\r\n");
            if (e) { plen = (int)(e - payload); p = e + 3; }
            else   { payload = NULL; }
        }
        if (!payload || plen < 0) {
            ESP_LOGW(TAG, "+QMTRECV 不完整（topic=%s），丢弃", topic);
            p = tq + 1;
            continue;
        }
        char saved = payload[plen];
        payload[plen] = '\0';
        ESP_LOGI(TAG, "下行 %s (%d B)", topic, plen);
        cb(topic, payload, plen);
        payload[plen] = saved;
        n++;
    }
    return n;
}

/* ================= 0.6.1：缓存接收 =================
 * RECV_TEST.md 实测（EG800K）：5 个位置；通知只有「+QMTRECV: 0,<位置>」；
 * AT+QMTRECV? → +QMTRECV: 0,s0,s1,s2,s3,s4；AT+QMTRECV=0,<位置> 读出并清空该位置；
 * 满了以后**静默丢新来的**（连接不断、不报错）→ 读到全满就重新订阅拿最新 retained。 */
#define RECV_BUF        1536            /* 一条最长约 880 B（32 点围栏）+ 头 */
#define RECV_MAX_ROUNDS 8
static char s_recv_buf[RECV_BUF];

/* 发一条命令，收到 OK / ERROR 就返回（读出类回复按长度字段等内容收全，内容里的 "OK" 不算）。
 * 返回收到的字节数，结果在 s_recv_buf。 */
static int at_collect(const char *cmd, uint32_t timeout_ms)
{
    send_at_command(cmd);                   /* 会清掉之前的输入：缓存模式下只是几条通知，无所谓 */
    uart_read_busy = true;
    int len = 0;
    s_recv_buf[0] = '\0';
    TickType_t t0 = xTaskGetTickCount();
    while ((xTaskGetTickCount() - t0) < pdMS_TO_TICKS(timeout_ms) && len < RECV_BUF - 1) {
        size_t avail = 0;
        uart_get_buffered_data_len(UART_EG800_NUM, &avail);
        if (avail == 0) { vTaskDelay(pdMS_TO_TICKS(10)); continue; }
        int want = (int)avail;
        if (want > RECV_BUF - 1 - len) want = RECV_BUF - 1 - len;
        int r = uart_read_bytes(UART_EG800_NUM, (uint8_t *)s_recv_buf + len, want, 0);
        if (r <= 0) continue;
        len += r;
        s_recv_buf[len] = '\0';
        /* 有带长度的消息头：OK 必须出现在内容之后 */
        const char *from = s_recv_buf;
        const char *h = strstr(s_recv_buf, "+QMTRECV: ");
        while (h) {
            const char *q = strchr(h, '"');
            const char *nl = strchr(h, '\n');
            if (q && (!nl || q < nl)) {                  /* 这一行带引号 = 读出回复，不是通知 */
                const char *tq = strchr(q + 1, '"');
                if (tq && tq[1] == ',') {
                    char *e;
                    long pl = strtol(tq + 2, &e, 10);
                    if (e[0] == ',' && e[1] == '"') from = e + 2 + pl;
                }
                break;
            }
            h = strstr(h + 10, "+QMTRECV: ");
        }
        if (from > s_recv_buf + len) continue;           /* 内容还没收全 */
        if (strstr(from, "\r\nOK\r\n") || strstr(from, "OK\r\n") || strstr(from, "ERROR")) break;
    }
    uart_read_busy = false;
    return len;
}

/* 解析 AT+QMTRECV? 的回复：「+QMTRECV: 0,s0,s1,...」（夹在里面的「+QMTRECV: 0,n」通知跳过）。
 * 返回位置数，-1 = 没找到 */
static int parse_slots(int slots[], int max)
{
    for (const char *h = strstr(s_recv_buf, "+QMTRECV: "); h; h = strstr(h + 10, "+QMTRECV: ")) {
        char line[64];
        int li = 0;
        bool digits_only = true;
        for (const char *k = h + 10; *k && *k != '\r' && *k != '\n' && li < (int)sizeof(line) - 1; ++k) {
            if (*k != ',' && (*k < '0' || *k > '9')) digits_only = false;
            line[li++] = *k;
        }
        line[li] = '\0';
        int commas = 0;
        for (int i = 0; i < li; ++i) commas += (line[i] == ',');
        if (!digits_only || commas < 2) continue;        /* 通知（0,<位置>）或读出回复 */
        int ns = 0;
        char *save = NULL;
        char *tok = strtok_r(line, ",", &save);          /* 第一个是 client_idx */
        while ((tok = strtok_r(NULL, ",", &save)) != NULL && ns < max) slots[ns++] = atoi(tok);
        return ns;
    }
    return -1;
}

int mqtt_drain_downlinks(mqtt_recv_cb_t cb)
{
    if (!s_recv_buffered) return 0;
    int total = 0;
    for (int round = 0; round < RECV_MAX_ROUNDS; ++round) {
        int slots[8];
        s_ri_at_query = modem_ri_edges();
        at_collect("AT+QMTRECV?", 2000);
        int ns = parse_slots(slots, 8);
        if (ns <= 0) {
            ESP_LOGW(TAG, "查缓存没解析到结果：%s", s_recv_buf);
            break;
        }
        int filled = 0;
        for (int i = 0; i < ns; ++i) filled += slots[i] ? 1 : 0;
        if (!filled) break;
        if (filled == ns) {
            s_drain_full++;
            ESP_LOGW(TAG, "缓存 %d 个位置全满：可能有消息被模组丢掉，稍后重新订阅拿最新 retained", ns);
        }
        for (int i = 0; i < ns; ++i) {
            if (!slots[i]) continue;
            char cmd[24];
            snprintf(cmd, sizeof(cmd), "AT+QMTRECV=0,%d", i);
            int n = at_collect(cmd, 3000);
            int got = parse_qmtrecv(s_recv_buf, n, cb);
            if (got == 0) ESP_LOGW(TAG, "读位置 %d 没解析出消息：%.*s", i, n > 200 ? 200 : n, s_recv_buf);
            total += got;
        }
    }
    ESP_LOGI(TAG, "缓存读空：本次读出 %d 条（RI 累计 %lu 次）", total, (unsigned long)modem_ri_edges());
    return total;
}

bool mqtt_recv_is_buffered(void) { return s_recv_buffered; }

/* 缓存模式的订阅：每批 ≤ MQTT_SUB_MAX_PER_CMD 个 topic，等 SUBACK → 等 retained 推完 → drain。
 * 每批留 1 个空位给订阅那一刻正好到的实时消息。看到过全满 → 按同样的批次再订阅一次（每次调用最多一次）。 */
static bool subscribe_buffered(const char *const topics[], int n_topics, mqtt_recv_cb_t cb)
{
    static uint16_t s_sub_id = 0;
    static char cmd[384];
    bool ok_all = true;
    int got = 0;
    for (int pass = 0; pass < 2; ++pass) {
        int full0 = s_drain_full;
        for (int start = 0; start < n_topics; start += MQTT_SUB_MAX_PER_CMD) {
            int end = start + MQTT_SUB_MAX_PER_CMD;
            if (end > n_topics) end = n_topics;
            s_sub_id = (uint16_t)((s_sub_id % 65535U) + 1U);
            int k = snprintf(cmd, sizeof(cmd), "AT+QMTSUB=0,%u", (unsigned)s_sub_id);
            for (int i = start; i < end && k < (int)sizeof(cmd); ++i) {
                k += snprintf(cmd + k, sizeof(cmd) - k, ",\"%s\",1", topics[i]);
            }
            char want[32];
            snprintf(want, sizeof(want), "+QMTSUB: 0,%u,0", (unsigned)s_sub_id);
            send_at_command(cmd);
            if (!wait_for_ok_then_contains(want, SUBACK_TIMEOUT_MS)) {
                ESP_LOGW(TAG, "订阅没有收到 SUBACK：%d 个 topic 的第 %d–%d 个", n_topics, start + 1, end);
                ok_all = false;
                continue;
            }
            vTaskDelay(pdMS_TO_TICKS(CT_SUB_SETTLE_MS));   /* 等 retained 推完 */
            got += mqtt_drain_downlinks(cb);
        }
        if (!ok_all || s_drain_full == full0) break;
        if (pass == 0) ESP_LOGW(TAG, "订阅期间缓存全满过 → 按同样的批次重新订阅一次，拿每个 topic 最新的 retained");
    }
    ESP_LOGI(TAG, "订阅 %d 个 topic（缓存接收），%s，收到 %d 条下行", n_topics, ok_all ? "SUBACK OK" : "有 SUBACK 失败", got);
    step("订阅+收下行");
    return ok_all;
}

bool mqtt_unsubscribe(const char *const topics[], int n_topics)
{
    static uint16_t s_uns_id = 0x8000;
    char cmd[256];
    s_uns_id = (uint16_t)(s_uns_id >= 0xFFFF ? 0x8000 : s_uns_id + 1);
    int k = snprintf(cmd, sizeof(cmd), "AT+QMTUNS=0,%u", (unsigned)s_uns_id);
    for (int i = 0; i < n_topics && k < (int)sizeof(cmd); ++i) {
        k += snprintf(cmd + k, sizeof(cmd) - k, ",\"%s\"", topics[i]);
    }
    char want[32];
    snprintf(want, sizeof(want), "+QMTUNS: 0,%u,0", (unsigned)s_uns_id);
    send_at_command(cmd);
    bool ok = wait_for_ok_then_contains(want, 5000);
    if (!ok) ESP_LOGW(TAG, "退订没收到确认（不影响：断开连接时订阅也会清掉）");
    return ok;
}

/* 0.6.2：MQTT 连接还在不在（AT+QMTCONN? → +QMTCONN: 0,3 = 已连接）。模组必须醒着（DTR 低） */
bool mqtt_conn_alive(void)
{
    at_collect("AT+QMTCONN?", 1500);
    bool ok = strstr(s_recv_buf, "+QMTCONN: 0,3") != NULL;
    if (!ok) ESP_LOGW(TAG, "MQTT 连接已断：%s", s_recv_buf);
    return ok;
}

uint32_t mqtt_ri_at_last_drain(void) { return s_ri_at_query; }

/* 发一条查询类 AT，把整段回复（到 OK / ERROR 为止）拷进 out。返回字节数。STIM_TEST 的健康检查用 */
int mqtt_at_query(const char *cmd, char *out, int out_sz, uint32_t timeout_ms)
{
    int n = at_collect(cmd, timeout_ms);
    if (out && out_sz > 0) {
        snprintf(out, (size_t)out_sz, "%s", s_recv_buf);
    }
    return n;
}

bool mqtt_subscribe_collect(const char *const topics[], int n_topics,
                            uint32_t window_ms, mqtt_recv_cb_t cb)
{
    if (s_recv_buffered) return subscribe_buffered(topics, n_topics, cb);

    static uint16_t s_sub_id = 0;
    static char     buf[SUBCOLLECT_BUF];   /* 静态：周期任务栈放不下 4 KB */
    static char     cmd[384];

    uart_flush_input(UART_EG800_NUM);
    int len = 0;
    buf[0] = '\0';
    bool suback = true;
    bool full = false;

    /* 读模组输出追加到 buf；返回 false = 缓冲满了 */
    #define SUB_PULL()  do {                                                            \
        size_t avail_ = 0;                                                              \
        uart_get_buffered_data_len(UART_EG800_NUM, &avail_);                            \
        if (avail_ > 0 && len < SUBCOLLECT_BUF - 1) {                                   \
            int n_ = (int)avail_;                                                       \
            if (n_ > SUBCOLLECT_BUF - 1 - len) n_ = SUBCOLLECT_BUF - 1 - len;           \
            int r_ = uart_read_bytes(UART_EG800_NUM, (uint8_t *)buf + len, n_, 0);      \
            if (r_ > 0) { len += r_; buf[len] = '\0'; }                                \
        } else {                                                                        \
            if (len >= SUBCOLLECT_BUF - 1) full = true;                                 \
            vTaskDelay(pdMS_TO_TICKS(20));                                              \
        }                                                                               \
    } while (0)

    /* EG800 一条 AT+QMTSUB 最多只接受 4 个 topic（实测 6 个回 ERROR，2026-12-02），
     * 所以按 MQTT_SUB_MAX_PER_CMD 分批：每批等到自己的 SUBACK 再发下一批。
     * 前一批的 retained 可能在等下一批 SUBACK 时就到了 —— 都追加在同一个 buf 里，最后统一解析。
     * 全部 SUBACK 之后只等一次 window_ms，总耗时和以前一条命令差不多。 */
    for (int start = 0; start < n_topics && suback && !full; start += MQTT_SUB_MAX_PER_CMD) {
        int end = start + MQTT_SUB_MAX_PER_CMD;
        if (end > n_topics) end = n_topics;
        s_sub_id = (uint16_t)((s_sub_id % 65535U) + 1U);
        int k = snprintf(cmd, sizeof(cmd), "AT+QMTSUB=0,%u", (unsigned)s_sub_id);
        for (int i = start; i < end && k < (int)sizeof(cmd); ++i) {
            k += snprintf(cmd + k, sizeof(cmd) - k, ",\"%s\",1", topics[i]);
        }
        char want[32];
        snprintf(want, sizeof(want), "+QMTSUB: 0,%u,0", (unsigned)s_sub_id);
        int mark = len;                    /* 只在这次命令之后的输出里找 SUBACK / ERROR */

        /* send_at_command 会清 UART 输入：先把已经到的 retained 收进 buf 再发 */
        SUB_PULL();
        mark = len;
        uart_write_bytes(UART_EG800_NUM, cmd, strlen(cmd));
        uart_write_bytes(UART_EG800_NUM, "\r\n", 2);
        ESP_LOGI("UART1", "Sent: %s", cmd);

        TickType_t t0 = xTaskGetTickCount();
        bool ok = false;
        while ((xTaskGetTickCount() - t0) <= pdMS_TO_TICKS(SUBACK_TIMEOUT_MS) && !full) {
            SUB_PULL();
            if (strstr(buf + mark, want)) { ok = true; break; }
            if (strstr(buf + mark, "ERROR")) break;
        }
        if (!ok) {
            suback = false;
            ESP_LOGW(TAG, "订阅没有收到 SUBACK（%s）：%d 个 topic 的第 %d–%d 个",
                     strstr(buf + mark, "ERROR") ? "ERROR" : "超时", n_topics, start + 1, end);
        }
    }

    /* 全部订阅成功后，等 retained 推完 */
    if (suback) {
        TickType_t t_ack = xTaskGetTickCount();
        while ((xTaskGetTickCount() - t_ack) <= pdMS_TO_TICKS(window_ms) && !full) {
            SUB_PULL();
        }
    }
    if (full) ESP_LOGW(TAG, "下行缓冲满（%d B），后面的丢弃", SUBCOLLECT_BUF);
    #undef SUB_PULL

    int n = parse_qmtrecv(buf, len, cb);
    ESP_LOGI(TAG, "订阅 %d 个 topic，%s，收到 %d 条下行", n_topics,
             suback ? "SUBACK OK" : "SUBACK 失败", n);
    step("订阅+收下行");
    return suback;
}

void mqtt_poll_urc(void)
{
    if (mqtt_state != MQTT_STATE_CONNECTED) {
        return;
    }
    if (uart_read_busy || s_modem_debug_hold) {
        return;
    }

    size_t bytes_available = 0;
    ESP_ERROR_CHECK(uart_get_buffered_data_len(UART_EG800_NUM, &bytes_available));
    if (bytes_available == 0) {
        return;
    }

    char buf[512];
    int len = uart_read_bytes(UART_EG800_NUM, (uint8_t*)buf, sizeof(buf) - 1, 20 / portTICK_PERIOD_MS);
    if (len <= 0) {
        return;
    }
    buf[len] = '\0';
    ESP_LOGI(TAG, "URC buffer: %s", buf);

    // 连接状态上报：1=已断开
    if (strstr(buf, "+QMTSTAT: 0,1")) {
        ESP_LOGW(TAG, "+QMTSTAT indicates disconnected by peer/network (0,1). Cleaning up...");
        mqtt_disconnect_broker();
        mqtt_state = MQTT_STATE_DISCONNECTED;
    }
}
#endif // ENABLE_MQTT

void modem_power_cycle(void)
{
    /* Cattle_T: EG800。3.8V 轨默认是关的（MODEM_RAIL_ON_AT_BOOT=0），
     * 这里先开轨并等稳压建立，再打 PWRKEY 脉冲。
     * IO33(PWRKEY) 经 Q8 反相，置 1 相当于把 PWRKEY 拉低。 */
    ESP_LOGI("MODEM", "Power-cycle EG800: 开 3.8V 轨 -> PWRKEY 脉冲 -> 等 RDY");
    modem_power_enable(true);
    vTaskDelay(MODEM_RAIL_SETTLE_MS / portTICK_PERIOD_MS);

    /* PWRKEY 脉冲宽度：EG800 规格是拉低 ≥500ms，这里默认 600ms。
     * 万一 600ms 边界不够（等不到 RDY 且 STATUS 仍为 0），自动补一发
     * MODEM_PWRKEY_PULSE_RETRY_MS 的长脉冲，不至于整轮上报失败。 */
    uint32_t pulse = MODEM_PWRKEY_PULSE_MS;
    bool rdy = false;
    uint32_t ms = 0;

    for (int attempt = 1; attempt <= 2; ++attempt) {
        gpio_set_level(QT_POWER_PIN, 0);
        vTaskDelay(100 / portTICK_PERIOD_MS);
        gpio_set_level(QT_POWER_PIN, 1);                   // 置 1 = 模组 ~PWRKEY 拉低
        vTaskDelay(pulse / portTICK_PERIOD_MS);
        gpio_set_level(QT_POWER_PIN, 0);                   // 释放

        /* 等模组自己吐 RDY，而不是盲等固定秒数。 */
        TickType_t t0 = xTaskGetTickCount();
#if ENABLE_MQTT
        rdy = wait_boot_rdy(MODEM_BOOT_RDY_TIMEOUT_MS);
#else
        /* ENABLE_MQTT=0 时没有 UART1 收发，只能退回固定等待 */
        vTaskDelay(MODEM_BOOT_RDY_TIMEOUT_MS / 4 / portTICK_PERIOD_MS);
        rdy = false;
#endif
        ms = (uint32_t)((xTaskGetTickCount() - t0) * portTICK_PERIOD_MS);

        if (rdy) {
            ESP_LOGI("MODEM", "收到 RDY，模组已开机（脉冲 %lu ms，RDY 用时 %lu ms）",
                     (unsigned long)pulse, (unsigned long)ms);
            return;
        }
        if (modem_is_powered()) {
            ESP_LOGW("MODEM", "没收到 RDY 但 STATUS=1，认为已开机（脉冲 %lu ms）",
                     (unsigned long)pulse);
            return;
        }
        if (attempt == 1) {
            ESP_LOGW("MODEM", "%lu ms 脉冲没能开机（RDY 无 / STATUS=0），补一发 %d ms 长脉冲",
                     (unsigned long)pulse, MODEM_PWRKEY_PULSE_RETRY_MS);
            pulse = MODEM_PWRKEY_PULSE_RETRY_MS;
        }
    }

    ESP_LOGW("MODEM", "两次 PWRKEY 都没等到 RDY，继续（后面用 AT 轮询兜底）。STATUS(IO%d)=%d",
             MODEM_STATUS_PIN, gpio_get_level(MODEM_STATUS_PIN));
}

static void modem_power_off_soft(void)
{
    ESP_LOGI("MODEM", "Soft power off EG800 (AT+CFUN=0)");
#if ENABLE_MQTT
    send_at_command("AT+CFUN=0");
    wait_for_ok(10000);
#endif
}

/* 彻底关掉模组：先让它自己正常注销关机（AT+QPOWD），再断 3.8V 轨。
 *
 * 为什么仍然要先 QPOWD，而不是直接断电：断电是硬掉电，模组来不及向网络注销，
 * 基站侧还挂着这个上下文，下次入网要走完整流程、耗时更长；SIM 文件系统也有被
 * 写坏的风险。所以正常路径永远是 QPOWD -> 等 POWERED DOWN -> 断轨。
 *
 * 改版硬件（MODEM_EN_ACTIVE_HIGH=1）之后断轨是真断：IO48 高有效直驱 U27 的 EN，
 * 深睡期间 IO48 变高阻，板上的下拉把 EN 按在地上，3.8V 轨整个休眠期都是断的。
 * 初版硬件是反的（EN 上拉到 5V0），浮空会让轨自己恢复通电，见 POWER_BUDGET.md。 */
void modem_power_down_full(void)
{
#if ENABLE_MQTT
    ESP_LOGI("MODEM", "Full power down: AT+QPOWD=1 ...");
    send_at_command("AT+QPOWD=1");
    // 模组会回 OK 然后输出 POWERED DOWN，给它时间正常注销
    if (!wait_for_contains("POWERED DOWN", MODEM_QPOWD_TIMEOUT_MS)) {
        ESP_LOGW("MODEM", "没等到 POWERED DOWN，退回 AT+CFUN=0");
        modem_power_off_soft();
    }
#endif
    modem_power_enable(false);   // 断 3.8V 轨
    ESP_LOGI("MODEM", "Modem powered down, 3.8V rail disabled");
}

#if ENABLE_MQTT
// 电压与 SOC 统一由 battery_module 提供，这里不再另起一份实现。

// 唤醒模组之前采下的空载电压。模组入网/发射时电流冲击会把电池拉低，
// 用那时的读数换算 SOC 会明显偏低，所以在上电前先记一笔。
static float s_vbat_idle = 0.0f;

void battery_snapshot_idle(void)
{
    s_vbat_idle = read_battery_voltage();
    ESP_LOGI("BAT", "Idle VBAT snapshot: %.2f V (SOC %d%%)",
             s_vbat_idle, estimate_soc_from_voltage(s_vbat_idle));
}

// 构造电池 JSON。放成独立函数是为了能在联网拿到 IMEI 之后再调用。
static int build_battery_json(char *payload, size_t payload_sz)
{
    // 电压取板上 IO1 (IBL) 的实测值：ADC 读数 × 分压比 1.303。
    // 优先用唤醒模组之前的空载快照，拿不到才现场读一次。
    float voltage = (s_vbat_idle > 0.5f) ? s_vbat_idle : read_battery_voltage();
    int soc = estimate_soc_from_voltage(voltage);

    float temperature = 31.4f;
    int health = 96;
    int cycleCount = 182;
    float estimatedRangeKm = 120.5f;
    const char* chargingStatus = "discharging";
    
    // GPS数据
    double speed_kmh = gnss_last_location.spd_kn * 1.852;
    int heading = (int)(gnss_last_location.crs_deg + 0.5);
    float altitude = 156.0f;
    int accuracy = 5;
    
    // 时间戳
    uint64_t ts_ms = (uint64_t)xTaskGetTickCount() * 1000 / configTICK_RATE_HZ;

    /* 没有有效定位时整段省掉 gps 字段，而不是发 0,0。
     * 后端对 gps 缺失是容忍的（telemetryData.gps = undefined，日志打 "GPS: none"），
     * 但 0,0 会在地图上画出一个几内亚湾的假点。 */
    char gps_part[192];
    if (gnss_last_location.valid) {
        snprintf(gps_part, sizeof(gps_part),
            ",\"gps\":{"
                "\"lat\":%.6f,"
                "\"lng\":%.6f,"
                "\"speed\":%.1f,"
                "\"heading\":%d,"
                "\"altitude\":%.1f,"
                "\"accuracy\":%d"
            "}",
            gnss_last_location.lat_deg,
            gnss_last_location.lon_deg,
            speed_kmh,
            heading,
            altitude,
            accuracy);
    } else {
        gps_part[0] = '\0';
    }

    /* fleet manager 读的是**顶层**字段（src/services/mqtt-service.ts:
     * handleBatteryMessage → data.soc / data.voltage / data.temperature /
     * data.health / data.cycleCount / data.estimatedRangeKm /
     * data.chargingStatus / data.alerts / data.gps.*）。
     * 所以电池各项不能再包在 "battery": {} 里，且字段名是 estimatedRangeKm。
     * deviceId 与 timestamp 后端并不读取（设备身份取自主题、时间戳用服务器本地时间），
     * 这里保留只是为了排查时方便对照。 */
    /* 本轮的运动判定，后台据此知道这条是 HIGH 还是 LOW 报的、当时动了几次 */
    char track_part[128] = "";
#if ENABLE_TRACKING_POLICY
    {
        track_output_t to; track_input_t ti;
        track_last_snapshot(&to, &ti);
        snprintf(track_part, sizeof(track_part),
                 ",\"track\":{\"mode\":\"%s\",\"event\":\"%s\",\"latched\":%s,\"act_mg\":%d,\"streak\":%u,\"doubt\":%u}",
                 track_mode_str(to.mode),
                 to.event == TRACK_EV_MOTION ? "motion" :
                 to.event == TRACK_EV_STILL  ? "still"  : "doubt",
                 ti.latched ? "true" : "false",
                 ti.activity_mg, to.streak, to.doubt);
    }
#endif

    int n = snprintf(payload, payload_sz,
    "{"
        "\"deviceId\":\"%s\","
        "\"timestamp\":%llu,"
        "\"soc\":%d,"
        "\"voltage\":%.2f,"
        "\"temperature\":%.1f,"
        "\"health\":%d,"
        "\"cycleCount\":%d,"
        "\"estimatedRangeKm\":%.1f,"
        "\"chargingStatus\":\"%s\","
        "\"alerts\":[]"
        "%s"
        "%s"
    "}",
        device_get_id(),
        ts_ms,
        soc,
        voltage,
        temperature,
        health,
        cycleCount,
        estimatedRangeKm,
        chargingStatus,
        gps_part,
        track_part);
    return n;
}

bool publish_battery_payload(void)
{
    char payload[512];
    char topic[80];

    for (int attempt = 1; attempt <= MQTT_SEND_MAX_RETRY; ++attempt) {
        ESP_LOGI("BAT", "MQTT publish attempt %d/%d", attempt, MQTT_SEND_MAX_RETRY);
        if (!mqtt_init_network()) continue;
        if (!mqtt_connect_broker()) continue;

        // IMEI 是在 mqtt_init_network() 里读到的，主题和 payload 都要等它就位
        mqtt_build_topic(topic, sizeof(topic), MQTT_TOPIC_SUB_BATTERY);
        int n = build_battery_json(payload, sizeof(payload));
        if (n <= 0 || n >= (int)sizeof(payload)) {
            ESP_LOGE("BAT", "Battery JSON build failed");
            mqtt_disconnect_broker();
            return false;
        }

        ESP_LOGI("BAT", "Topic: %s\nPayload:\n%s", topic, payload);
        bool ok = mqtt_publish_message(topic, payload);
        mqtt_disconnect_broker();
        if (ok) return true;
        vTaskDelay(1000 / portTICK_PERIOD_MS);
    }
    return false;
}

// 注意：fleet manager 只订阅 fleet/+/battery、fleet/+/status、fleet/chargenode/+，
// 没有订阅 fleet/+/gps。GPS 数据是随 battery payload 的 "gps" 字段一起上去的，
// 本函数目前没有调用点，保留备用。
bool publish_gps_payload(void)
{
    if (!gnss_last_location.valid) {
        ESP_LOGW("GPS", "No valid GPS location to publish");
        return false;
    }
    
    char payload[256];
    uint64_t ts_ms = (uint64_t)xTaskGetTickCount() * 1000 / configTICK_RATE_HZ;
    double speed_kmh = gnss_last_location.spd_kn * 1.852;
    int heading = (int)(gnss_last_location.crs_deg + 0.5);
    
    int n = snprintf(payload, sizeof(payload),
    "{\n"
    "  \"deviceId\": \"%s\",\n"
    "  \"timestamp\": %llu,\n"
    "  \"lat\": %.6f,\n"
    "  \"lng\": %.6f,\n"
    "  \"speed\": %.1f,\n"
    "  \"heading\": %d,\n"
    "  \"altitude\": 156.0,\n"
    "  \"accuracy\": 5\n"
    "}",
        device_get_id(),
        ts_ms,
        gnss_last_location.lat_deg,
        gnss_last_location.lon_deg,
        speed_kmh,
        heading);
        
    if (n <= 0 || n >= (int)sizeof(payload)) {
        ESP_LOGE("GPS", "GPS JSON build failed");
        return false;
    }

    char topic[80];

    for (int attempt = 1; attempt <= MQTT_SEND_MAX_RETRY; ++attempt) {
        ESP_LOGI("GPS", "MQTT publish attempt %d/%d", attempt, MQTT_SEND_MAX_RETRY);
        if (!mqtt_init_network()) continue;
        if (!mqtt_connect_broker()) continue;
        mqtt_build_topic(topic, sizeof(topic), MQTT_TOPIC_SUB_GPS);
        ESP_LOGI("GPS", "Topic: %s\nPayload:\n%s", topic, payload);
        bool ok = mqtt_publish_message(topic, payload);
        mqtt_disconnect_broker();
        if (ok) return true;
        vTaskDelay(1000 / portTICK_PERIOD_MS);
    }
    return false;
}

/* ================= 手动上报（IO0 双击触发） =================
 * 不管有没有 GNSS 定位都发一条。跑在独立的一次性任务里，原因有两个：
 *   1) 整个流程最长可能几分钟，不能占着按键任务不放；
 *   2) MQTT 那一串函数的局部缓冲区加起来要 2.5KB 以上，按键任务的栈不够。
 */
static volatile bool s_manual_pub_running = false;

/* ================= 定位质量（2026-11-27） =================
 * 判断一句 GGA（加上最近一句 RMC 的状态 / 模式）够不够格。合格返回 NULL，
 * 不合格返回原因，并在 buf 里写带数字的说明（buf 可为 NULL）。门槛见 hardware_config.h。 */
static const char *fix_reject_reason(const gnss_gga_epoch_t *e, char *buf, size_t n)
{
    char tmp[48] = "";
    const char *why = NULL;

    if (!e || e->seq == 0) {
        why = "还没收到 GGA";
    } else if (!e->has_pos || e->fixq <= 0) {
        why = "GGA 还没定位";
    } else if (e->fixq == 6) {
        why = "GGA 是推算位置（质量 6）";
    } else if (e->sats < CT_FIX_MIN_SATS) {
        why = "卫星不够";
        snprintf(tmp, sizeof(tmp), "卫星 %d < %d", e->sats, CT_FIX_MIN_SATS);
    } else if (e->hdop <= 0.0f || e->hdop > CT_FIX_MAX_HDOP) {
        why = "HDOP 太大";
        snprintf(tmp, sizeof(tmp), "HDOP %.1f > %.1f", (double)e->hdop, (double)CT_FIX_MAX_HDOP);
    } else if (!gnss_rmc_valid) {
        why = "RMC 状态不是 A";
    } else if (gnss_rmc_mode == 'E' || gnss_rmc_mode == 'N') {
        why = "RMC 模式是推算/无效";
        snprintf(tmp, sizeof(tmp), "RMC 模式 %c（推算/无效）", gnss_rmc_mode);
    }

    if (why && buf && n) {
        strncpy(buf, tmp[0] ? tmp : why, n - 1);
        buf[n - 1] = '\0';
    }
    return why;
}

/* 等一个合格定位：每来一句新的 GGA 判断一次，连续 CT_FIX_STABLE_S 句都合格才接受，
 * 把最后那一句拷到 out。中间有一句不合格就重新计数。超时返回 false。
 * 不合格原因变化时才打日志，避免每秒刷屏。 */
static bool wait_for_good_fix(uint32_t timeout_ms, gnss_gga_epoch_t *out)
{
    TickType_t t0 = xTaskGetTickCount();
    gnss_gga_epoch_t ep;
    uint32_t last_seq = 0;
    int good_run = 0;
    char why[48] = "";
    char last_why[48] = "";
    int best_sats = -1;
    float best_hdop = 0.0f;

    while ((xTaskGetTickCount() - t0) < pdMS_TO_TICKS(timeout_ms)) {
        if (gnss_get_gga_epoch(&ep) && ep.seq != last_seq) {
            last_seq = ep.seq;
            if (fix_reject_reason(&ep, why, sizeof(why)) == NULL) {
                good_run++;
                ESP_LOGI("GPS", "  合格 %d/%d：卫星 %d  HDOP %.1f  EPE %.1f m", good_run, CT_FIX_STABLE_S,
                         ep.sats, (double)ep.hdop, (double)ep.epe_h);
                if (good_run >= CT_FIX_STABLE_S) {
                    if (out) *out = ep;
                    return true;
                }
                last_why[0] = '\0';
            } else {
                if (good_run > 0 || strcmp(why, last_why) != 0) {
                    float t = (float)((xTaskGetTickCount() - t0) * portTICK_PERIOD_MS) / 1000.0f;
                    ESP_LOGI("GPS", "  %.0f s：等稳定 —— %s%s", (double)t, why,
                             good_run > 0 ? "（重新计数）" : "");
                    strncpy(last_why, why, sizeof(last_why) - 1);
                    last_why[sizeof(last_why) - 1] = '\0';
                }
                good_run = 0;
            }
            if (ep.has_pos && ep.fixq > 0 && ep.sats > best_sats) {
                best_sats = ep.sats;
                best_hdop = ep.hdop;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    if (best_sats >= 0) {
        ESP_LOGW("GPS", "  超时：期间最好只有 卫星 %d / HDOP %.1f，不够格，不报这个位置",
                 best_sats, (double)best_hdop);
    }
    return false;
}


/* ================= 0.5.6：延长定位 + 报警期间连续定位 ================= */

static int cmp_dbl(const void *a, const void *b)
{
    double x = *(const double *)a, y = *(const double *)b;
    return (x > y) - (x < y);
}

/* 本次启动里 GNSS 是不是醒着（报警连续定位要接着用，不要再打一次 RESET） */
static bool s_gnss_running;
/* 0.6.2：加速度计已按「睡眠布防」配好（警戒里布防过）。报警在线等待时不再重新布防 */
static bool s_acc_armed;

/* V1.1 软件低电量保护（hardware_config.h CT_LOWBAT_*）。RTC：深睡保留，复位 / 欠压断电后从「正常」开始 */
RTC_DATA_ATTR static uint8_t s_lowbat;            /* 0 正常 / 1 不联网 / 2 深度保护 */
RTC_DATA_ATTR static bool    s_lowbat_reported;   /* 这次进入低电量后 low_bat 那条试过了（成功失败都算） */
static bool s_lowbat_sleeping;                     /* 深度保护这一觉：不走报警 light sleep */


/* ================= 后台上报任务（0.6.0 起；0.6.2 加队列和在线待命） =================
 * 警戒模式里判定每秒一次，不能被一次 15~60 s 的联网卡住，所以上报交给这个任务。
 *
 * 0.6.2：
 *   - 队列 CT_UPLOAD_QUEUE 条；满了先丢最旧的非围栏状态变化（运动 / 心跳 / 定期位置），状态变化不丢
 *   - 同一次连接里把队列发完（以前每条都开关一次模组）
 *   - link_hold(true)：在线待命。发完不断开，模组 AT+QSCLK=1 + DTR 高睡着、保持在网；
 *     RI 有动静（模组吐了通知）或者别人要求时，拉低 DTR → 读缓存 → 补 status → 看连接还在不在 → 再睡。
 *     断了就重连（失败隔 CT_LINK_RETRY_S 再试）
 *   - link_hold(false) + upload_flush()：发完 → 断开 → QPOWD + 断轨 */
#if ENABLE_MQTT
typedef struct {
    ct_report_t    rp;
    track_report_t tr;
    uint8_t        fcode;     /* 投递时的围栏状态码，发成功后交回 fence_run */
    uint32_t       seq;       /* 第一次尝试时取的序号，重试沿用 */
} up_req_t;

static up_req_t          s_upq[CT_UPLOAD_QUEUE];
static int               s_upq_head, s_upq_n;
static volatile bool     s_up_busy;          /* 任务正在干活（发 / 读 / 连） */
static volatile bool     s_link_hold;        /* 要求在线待命 */
static volatile bool     s_link_locked;      /* 任务拿着模组总线锁（模组开着） */
static volatile bool     s_link_req_service; /* 别人要求读一次下行（报警 light sleep 被 RI 叫醒） */
static volatile bool     s_modem_asleep;     /* 模组在 QSCLK=1 + DTR 高 */
static SemaphoreHandle_t s_up_mtx;
static TaskHandle_t      s_up_task;

static bool upq_protected(const up_req_t *q) { return q->rp.reason == CT_REASON_FENCE; }

/* 模组：醒着 / 睡（在线待命）。QSCLK=1 每次开机设一次，之后只靠 DTR */
static bool s_qsclk_set;
static void link_modem_wake(void)
{
    if (!s_modem_asleep) return;
    modem_dtr_set(0);
    vTaskDelay(pdMS_TO_TICKS(100));
    s_modem_asleep = false;
}
static void link_modem_sleep(void)
{
    if (s_modem_asleep) return;
    modem_dtr_set(0);
    if (!s_qsclk_set) {
        send_at_command("AT+QSCLK=1");
        s_qsclk_set = wait_for_ok(1000);
        if (!s_qsclk_set) ESP_LOGW("LINK", "AT+QSCLK=1 没回 OK：模组不睡（多耗电，功能不受影响）");
    }
    modem_dtr_set(1);
    s_modem_asleep = true;
}

static void link_power_down(void)
{
    if (ct_link_is_open()) { link_modem_wake(); ct_link_close(); }
    link_modem_wake();
    modem_power_down_full();
    modem_dtr_set(0);
    s_qsclk_set = false;
    s_modem_asleep = false;
}

static bool upq_pop(up_req_t *out)
{
    bool have = false;
    xSemaphoreTake(s_up_mtx, portMAX_DELAY);
    if (s_upq_n > 0) { *out = s_upq[s_upq_head]; have = true; }
    xSemaphoreGive(s_up_mtx);
    return have;
}
static void upq_drop_head(void)
{
    xSemaphoreTake(s_up_mtx, portMAX_DELAY);
    if (s_upq_n > 0) { s_upq_head = (s_upq_head + 1) % CT_UPLOAD_QUEUE; s_upq_n--; }
    xSemaphoreGive(s_up_mtx);
}
static void upq_set_head_seq(uint32_t seq)
{
    xSemaphoreTake(s_up_mtx, portMAX_DELAY);
    if (s_upq_n > 0) s_upq[s_upq_head].seq = seq;
    xSemaphoreGive(s_up_mtx);
}

static void uploader_task(void *pv)
{
    (void)pv;
    uint32_t retry_at = 0;               /* ct_mono_s：在线待命连不上，到这个时刻再试 */
    while (1) {
        ulTaskNotifyTake(pdTRUE, s_link_locked ? pdMS_TO_TICKS(1000) : portMAX_DELAY);
        s_up_busy = true;
        while (1) {
            up_req_t q;
            bool have = upq_pop(&q);
            if (!have && !s_link_hold) break;

            if (!s_link_locked) {
                modem_bus_lock(portMAX_DELAY);
                s_link_locked = true;
                battery_snapshot_idle();                 /* 模组还没上电：空载电压 */
                seq_begin();
                if (!modem_is_powered()) { modem_power_cycle(); step("模组开机"); }
                modem_dtr_set(0);
                s_modem_asleep = false;
            }
            if (!ct_link_is_open()) {
                if (s_link_hold && retry_at && ct_mono_s() < retry_at) break;   /* 在线待命：上次没连上，等一会再试 */
                link_modem_wake();
                if (!ct_link_open()) {
                    retry_at = ct_mono_s() + CT_LINK_RETRY_S;
                    if (have && !s_link_hold) {          /* 不在线待命：这条算失败，和以前一样 */
                        track_note_publish(false);
                        fence_run_note_reported_code(q.fcode, false);
                        upq_drop_head();
                        seq_report("后台上报（失败）");
                        continue;
                    }
                    break;
                }
                retry_at = 0;
            }
            if (have) {
                link_modem_wake();
                q.rp.vbat = s_vbat_idle;
                bool ok = ct_link_publish(&q.rp, &q.seq);
                upq_set_head_seq(q.seq);
                if (!ok) {
                    ESP_LOGW("UPLOAD", "发布失败：重连后再发同一条（seq %lu）", (unsigned long)q.seq);
                    if (!s_link_hold) {                  /* 不在线待命：再连一次，还不行就算失败 */
                        if (ct_link_open() && ct_link_publish(&q.rp, &q.seq)) ok = true;
                    } else {
                        continue;                        /* 在线待命：回到上面重连，这条还在队头 */
                    }
                }
                upq_drop_head();
                track_note_publish(ok);
                fence_run_note_reported_code(q.fcode, ok);
#if ENABLE_DEEP_SLEEP
                if (ok) app_note_publish_ok();
#endif
                seq_report(ok ? "后台上报（成功）" : "后台上报（失败）");
                continue;
            }
            /* 队列空、在线待命：有新通知 / 被要求就读一次下行，然后让模组睡 */
            if (s_link_req_service || modem_ri_edges() != mqtt_ri_at_last_drain()) {
                s_link_req_service = false;
                link_modem_wake();
                if (ct_link_service() < 0) { ESP_LOGW("LINK", "在线待命：连接断了，重连"); continue; }
            }
            link_modem_sleep();
            break;
        }
        if (!s_link_hold && s_link_locked && s_upq_n == 0) {
            link_power_down();
            s_link_locked = false;
            modem_bus_unlock();
            retry_at = 0;
        }
        s_up_busy = false;
    }
}

static void uploader_start(void)
{
    if (s_up_task) return;
    s_up_mtx = xSemaphoreCreateMutex();
    xTaskCreate(uploader_task, "uploader", 6144, NULL, 7, &s_up_task);
}

/* 投递一条上报。tr = 记到 tracking_policy 里的原因（心跳 / 动作限频按投递时刻算） */
static void upload_post(const ct_report_t *rp, track_report_t tr)
{
    if (s_lowbat >= 1 && rp->reason != CT_REASON_LOW_BAT) {
        ESP_LOGW("UPLOAD", "电池低（低电量保护 %d 档），不联网，丢掉 [%s]", s_lowbat, ct_reason_str(rp->reason));
        track_note_report(tr, ct_mono_s());
        return;
    }
    uploader_start();
    up_req_t q = { .rp = *rp, .tr = tr, .fcode = fence_run_state_code(), .seq = 0 };
    xSemaphoreTake(s_up_mtx, portMAX_DELAY);
    if (s_upq_n == CT_UPLOAD_QUEUE) {
        /* 满了：丢最旧的一条非状态变化；全是状态变化就丢最旧的那条 */
        int victim = 0;
        for (int k = 0; k < s_upq_n; ++k) {
            if (!upq_protected(&s_upq[(s_upq_head + k) % CT_UPLOAD_QUEUE])) { victim = k; break; }
        }
        ESP_LOGW("UPLOAD", "队列满（%d 条），丢掉第 %d 条 [%s]", CT_UPLOAD_QUEUE, victim + 1,
                 ct_reason_str(s_upq[(s_upq_head + victim) % CT_UPLOAD_QUEUE].rp.reason));
        for (int k = victim; k < s_upq_n - 1; ++k) {
            s_upq[(s_upq_head + k) % CT_UPLOAD_QUEUE] = s_upq[(s_upq_head + k + 1) % CT_UPLOAD_QUEUE];
        }
        s_upq_n--;
    }
    s_upq[(s_upq_head + s_upq_n) % CT_UPLOAD_QUEUE] = q;
    s_upq_n++;
    int n = s_upq_n;
    fence_run_note_posted(q.fcode);
    xSemaphoreGive(s_up_mtx);
    track_note_report(tr, ct_mono_s());     /* 失败也记一次，和同步上报一样 */
    ESP_LOGI("UPLOAD", "投递上报 [%s]（队列 %d 条%s）", ct_reason_str(rp->reason), n,
             s_link_locked ? "，模组在线" : "");
    xTaskNotifyGive(s_up_task);
}

/* 在线待命开 / 关。开：后台马上连上并保持；关：发完就断开关模组（等 upload_flush） */
static void link_hold(bool on)
{
    uploader_start();
    if (s_link_hold != on) ESP_LOGW("LINK", "在线待命：%s", on ? "开" : "关（发完就断开）");
    s_link_hold = on;
    xTaskNotifyGive(s_up_task);
}

/* 后台任务闲着（队列空、不在干活；在线待命时模组已经睡下）。最多等 timeout_ms */
static bool link_wait_idle(uint32_t timeout_ms)
{
    TickType_t t0 = xTaskGetTickCount();
    while (s_up_busy || s_upq_n > 0 || (s_link_hold && s_link_locked && ct_link_is_open() && !s_modem_asleep)) {
        if ((xTaskGetTickCount() - t0) >= pdMS_TO_TICKS(timeout_ms)) return false;
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    return true;
}

static bool link_active(void) { return s_link_hold || s_link_locked; }

/* 关掉在线待命，等后台上报全部做完、模组关掉。返回 false = 超时 */
static bool upload_flush(uint32_t timeout_s)
{
    if (!s_up_task) return true;
    link_hold(false);
    TickType_t t0 = xTaskGetTickCount();
    while (s_upq_n > 0 || s_up_busy || s_link_locked) {
        if ((xTaskGetTickCount() - t0) >= pdMS_TO_TICKS(timeout_s * 1000U)) {
            ESP_LOGW("UPLOAD", "等后台上报超过 %lu s，不等了", (unsigned long)timeout_s);
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    return true;
}
#else
static void upload_post(const ct_report_t *rp, track_report_t tr) { (void)rp; track_note_report(tr, ct_mono_s()); }
static bool upload_flush(uint32_t timeout_s) { (void)timeout_s; return true; }
static void link_hold(bool on) { (void)on; }
static bool link_wait_idle(uint32_t timeout_ms) { (void)timeout_ms; return true; }
static bool link_active(void) { return false; }
#endif

static track_report_t tr_of(ct_reason_t r)
{
    switch (r) {
        case CT_REASON_BOOT:      return TRACK_RPT_BOOT;
        case CT_REASON_MOTION:    return TRACK_RPT_MOTION;
        case CT_REASON_HEARTBEAT: return TRACK_RPT_HEARTBEAT;
        case CT_REASON_FENCE:
        case CT_REASON_ALARM:     return TRACK_RPT_FENCE;
        default:                  return TRACK_RPT_NONE;
    }
}

/* ================= 0.6.0：警戒模式（FENCE_LOGIC.md §4） =================
 * GNSS 已经醒着（g0 = 唤醒 GNSS 的时刻，余量 m 按它算）。ESP32 不睡，每秒：
 *   最近 CT_WATCH_CONFIRM_S 秒的合格点取中位 → fence_run_watch_eval（出界 / 回来都要连续 3 s 越过 ±m）
 * pending = 进来之前这一轮本来要报的（boot / motion / heartbeat），第一次判完再投递，带上判定结果。
 * 返回 true = 最后这段时间动过（睡觉按「锁存=1」算），false = 因静止退出。 */
#define WATCH_RING 8
static bool fence_watch_run(TickType_t g0, const ct_report_t *pending, uint32_t seg_s)
{
    ESP_LOGW("FENCE", "===== 警戒模式：GNSS 一直开，每秒判一次%s =====",
             fence_run_alarm() ? "（报警中）" : "");
    fence_run_set_watch(true);
    bool armed = motion_arm_for_sleep();               /* 用锁存位看「静止多久了」 */
    s_acc_armed = armed;
    if (!armed) ESP_LOGW("FENCE", "加速度计布防失败：警戒里不判静止");

    struct { double la, lo; TickType_t t; } ring[WATCH_RING];
    int rn = 0, rh = 0;
    uint32_t last_seq = 0;
    gnss_gga_epoch_t ep, last_good = {0};
    TickType_t now = xTaskGetTickCount();
    TickType_t t_eval = now, t_good = now, t_still = now, t_poll = now, t_charge = now, t_start = now;
    int deep_s = 0;
    bool posted_pending = (pending == NULL);
    bool moved = true;
    bool saw_motion = false;                           /* 这一段里加速度计动过（报警一小段用） */
    const char *why = "?";

    while (1) {
        now = xTaskGetTickCount();
        if (gnss_get_gga_epoch(&ep) && ep.seq != last_seq) {
            last_seq = ep.seq;
            if (fix_reject_reason(&ep, NULL, 0) == NULL) {
                ring[rh].la = ep.lat_deg; ring[rh].lo = ep.lon_deg; ring[rh].t = now;
                rh = (rh + 1) % WATCH_RING;
                if (rn < WATCH_RING) rn++;
                last_good = ep;
                t_good = now;
            }
        }

        /* ---- 加速度计：每 5 s 读一次锁存 ---- */
        if (armed && (now - t_poll) >= pdMS_TO_TICKS(5000)) {
            t_poll = now;
            if (motion_poll_latch()) {
                t_still = now;
                saw_motion = true;
                uint32_t ms = ct_mono_s();
                track_note_motion(ms);
                /* 走动中到了 motion 上报时间：照常报（定位用警戒里最新的点）。
                 * 报警期间不单独报：alarm 已经每 30 s 带位置，在动 / 静止放在 alarm 的 act 里（0.6.2） */
                if (posted_pending && track_motion_report_due(ms) && rn > 0 && !fence_run_alarm()) {
                    ct_report_t rp = {
                        .reason = CT_REASON_MOTION, .gnss_tried = true, .fix_ok = true, .ttff_s = -1.0f,
                        .fix = last_good, .act_event = "motion", .act_mg = -1,
                        .still_min = 0, .fix_mono_s = ms,
                        .fix_s = (float)((now - g0) * portTICK_PERIOD_MS) / 1000.0f,
                    };
                    upload_post(&rp, TRACK_RPT_MOTION);
                }
            }
        }

        if ((now - t_eval) >= pdMS_TO_TICKS(1000)) {
            t_eval = now;
            float on_s = (float)((now - g0) * portTICK_PERIOD_MS) / 1000.0f;
            fence_run_sync();
            if (ct_fence_key() == 0) { why = "围栏关了"; break; }

            /* 最近 CT_WATCH_CONFIRM_S 秒的合格点 → 中位 */
            double la[WATCH_RING], lo[WATCH_RING];
            int n = 0;
            for (int k = 0; k < rn; ++k) {
                if ((now - ring[k].t) <= pdMS_TO_TICKS(CT_WATCH_CONFIRM_S * 1000U)) {
                    la[n] = ring[k].la; lo[n] = ring[k].lo; n++;
                }
            }
            bool alarm = fence_run_alarm();
            bool   stim_have_d = false;                /* 0.8.0：给电击判断用 */
            double stim_d = 0, stim_la = 0, stim_lo = 0;
            if (n > 0) {
                qsort(la, n, sizeof(double), cmp_dbl);
                qsort(lo, n, sizeof(double), cmp_dbl);
                double mla = la[n / 2], mlo = lo[n / 2];
                gnss_last_location.lat_deg = mla;
                gnss_last_location.lon_deg = mlo;
                fence_eval_t fe = fence_run_watch_eval(mla, mlo, on_s);
                alarm = fence_run_alarm();
                if (fe.evaluated) { stim_have_d = true; stim_d = fe.d_m; stim_la = mla; stim_lo = mlo; }

                ct_report_t rp = {
                    .reason = CT_REASON_FENCE, .gnss_tried = true, .fix_ok = true, .ttff_s = -1.0f,
                    .fix = last_good, .act_event = NULL, .act_mg = -1,
                    .still_min = track_still_min(ct_mono_s()),
                    .fix_mono_s = ct_mono_s(), .fix_s = on_s,
                };
                rp.fix.lat_deg = mla;
                rp.fix.lon_deg = mlo;
                /* 报警期间 alarm / fence 上报带上在不在动（最近 10 s 加速度计动过 = motion），代替单独的 motion 上报 */
                if (alarm && armed) {
                    rp.act_event = (now - t_still) < pdMS_TO_TICKS(10000) ? "motion" : "still";
                }
                int due = fence_run_report_due();
                if (!posted_pending) {
                    /* 这一轮本来要报的那条：带上第一次判定的结果；状态变了就改成 fence */
                    ct_report_t pr = *pending;
                    pr.fix_ok = true; pr.gnss_tried = true;
                    pr.fix = rp.fix; pr.fix_mono_s = rp.fix_mono_s; pr.fix_s = on_s;
                    if (due == 1) pr.reason = CT_REASON_FENCE;
                    else if (due == 2) pr.reason = CT_REASON_ALARM;
                    upload_post(&pr, due ? TRACK_RPT_FENCE : tr_of(pending->reason));
                    posted_pending = true;
                } else if (due) {
                    rp.reason = (due == 1) ? CT_REASON_FENCE : CT_REASON_ALARM;
                    upload_post(&rp, TRACK_RPT_FENCE);
                } else if (track_heartbeat_due(ct_mono_s())) {
                    rp.reason = CT_REASON_HEARTBEAT;
                    upload_post(&rp, TRACK_RPT_HEARTBEAT);
                }

                /* 回到 W + m 以外持续 CT_WATCH_DEEP_S 秒 → 离开警戒 */
                if (!alarm && fe.evaluated &&
                    fe.d_m > (double)fence_run_w_m() + (double)fence_run_margin_m(on_s)) deep_s++;
                else deep_s = 0;
            } else {
                deep_s = 0;
            }
            fence_run_conn_blink(alarm);

            /* ---- 0.8.0：电击（FENCE_LOGIC.md §11）：报警中每秒看一次，到了检查时间才动作 ---- */
            {
                stim_out_t so[2];
                int ns = stim_run_tick(alarm, stim_have_d, stim_d, on_s, s_lowbat, so);
                for (int k = 0; k < ns; ++k) {
                    ct_report_t sr = {
                        .reason = so[k].reason, .gnss_tried = true, .fix_ok = stim_have_d, .ttff_s = -1.0f,
                        .fix = last_good, .act_event = "motion", .act_mg = -1,
                        .still_min = track_still_min(ct_mono_s()),
                        .fix_mono_s = ct_mono_s(), .fix_s = on_s,
                        .stim_ev = so[k].ev,
                    };
                    if (stim_have_d) { sr.fix.lat_deg = stim_la; sr.fix.lon_deg = stim_lo; }
                    upload_post(&sr, TRACK_RPT_FENCE);
                }
                if (ns) t_still = xTaskGetTickCount();   /* 放电 / 快响花了 1~2 s，不算静止 */
            }

            if (!alarm) {
                uint32_t dt = (uint32_t)((now - t_charge) * portTICK_PERIOD_MS / 1000U);
                if (dt) { fence_run_watch_charge(dt); t_charge += pdMS_TO_TICKS(dt * 1000U); }
            } else {
                t_charge = now;
            }

            if (alarm) {
                /* 0.6.2：一小段（报警静止后定时看 / 电池低）到时间就出去；否则静止 CT_WATCH_STILL_S 出去，
                 * 由报警流程关 GNSS、保持模组在线 */
                if (seg_s && (now - t_start) >= pdMS_TO_TICKS(seg_s * 1000U)) {
                    why = "报警中，这一段警戒到时间了"; moved = saw_motion; break;
                }
                if (!seg_s && armed && (now - t_still) >= pdMS_TO_TICKS(CT_WATCH_STILL_S * 1000U)) {
                    why = "报警中，静止"; moved = false; break;
                }
                if (!seg_s && !armed && (now - t_start) >= pdMS_TO_TICKS(CT_ALARM_HOLD_S * 1000U)) {
                    why = "报警中，加速度计不可用，按静止处理"; moved = false; break;
                }
            } else {
                if (deep_s >= CT_WATCH_DEEP_S) { why = "回到 W 以外"; break; }
                if (armed && (now - t_still) >= pdMS_TO_TICKS(CT_WATCH_STILL_S * 1000U)) {
                    why = "静止"; moved = false; break;
                }
                if (fence_run_watch_left_s() == 0) { why = "这一小时的警戒预算用完了"; break; }
                if ((now - t_good) >= pdMS_TO_TICKS(CT_WATCH_NOFIX_S * 1000U)) { why = "没有合格定位"; break; }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }

    fence_run_conn_blink(false);
    fence_run_set_watch(false);
    float on_s = (float)((xTaskGetTickCount() - g0) * portTICK_PERIOD_MS) / 1000.0f;
    ESP_LOGW("FENCE", "===== 警戒结束：%s（GNSS 开了 %.0f s，状态 %s，预算剩 %lu s） =====",
             why, (double)on_s, fence_run_alarm() ? "报警" : "未报警", (unsigned long)fence_run_watch_left_s());

    /* 本来要报的还没报（一直没有合格点）→ 不带定位报出去；状态变了没报成功的 → 补一次 */
    if (!posted_pending) {
        ct_report_t pr = *pending;
        pr.fix_ok = false;
        upload_post(&pr, tr_of(pending->reason));
    } else if (fence_run_report_due() == 1) {
        ct_report_t rp = {
            .reason = CT_REASON_FENCE, .gnss_tried = true, .fix_ok = rn > 0, .ttff_s = -1.0f,
            .fix = last_good, .act_mg = -1, .still_min = -1, .fix_mono_s = ct_mono_s(), .fix_s = on_s,
        };
        upload_post(&rp, TRACK_RPT_FENCE);
    }
    /* 0.6.2：不在这里等上报做完 —— 调用的地方决定是保持在线（报警）还是发完断开 */
    return moved;
}

static void manual_publish_task(void *pv)
{
    (void)pv;
    bool powered_here = false;

    if (s_modem_debug_hold) {
        ESP_LOGW("PUB", "模组处于调试保持模式，忽略手动上报");
        s_manual_pub_running = false;
        vTaskDelete(NULL);
        return;
    }

    // 不等待：周期任务正在用模组的话，这次手动请求直接放弃，避免两个任务抢 UART1
    if (!modem_bus_lock(0)) {
        ESP_LOGW("PUB", "Cycle task is using the modem, manual publish skipped");
        led_blink(LED_CONN_PIN, 1, 800, 200);
        s_manual_pub_running = false;
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI("PUB", "===== Manual publish (IO0 double-click) =====");
    ESP_LOGI("PUB", "GNSS fix: %s", gnss_last_location.valid ? "valid" : "none (gps field omitted)");

    // 模组上电前先采空载电压
    battery_snapshot_idle();

    led_blink(LED_CONN_PIN, GPS_UPLOAD_BLINK_TIMES,
              GPS_UPLOAD_BLINK_ON_MS, GPS_UPLOAD_BLINK_OFF_MS);

    seq_begin();    // 无论模组开没开都要开始计时，否则总计是从上电算起的假数
    if (!modem_is_powered()) {
        ESP_LOGI("PUB", "Modem is off, powering up...");
        modem_power_cycle();
        powered_here = true;
        step("模组开机");
    } else {
        ESP_LOGI("PUB", "Modem already on (STATUS=1)，跳过开机");
        step("模组开机(已开,跳过)");
    }

    /* 手动上报不等定位：此刻最新这一秒的定位合格就带上，否则 gps=null（不带 fix_fail，因为没尝试） */
    gnss_gga_epoch_t now_ep;
    bool now_ok = gnss_get_gga_epoch(&now_ep) && fix_reject_reason(&now_ep, NULL, 0) == NULL;
    ct_report_t rp = {
        .reason     = CT_REASON_MANUAL,
        .gnss_tried = false,
        .fix_ok     = now_ok,
        .fix_mono_s = now_ok ? ct_mono_s() : 0,
        .ttff_s     = -1.0f,
        .fix        = now_ep,
        .act_event  = NULL,
        .act_mg     = -1,
        .still_min  = -1,
        .vbat       = s_vbat_idle,
        .fix_s      = -1.0f,
    };
    if (rp.fix_ok) { ct_time_from_gnss(); }
    bool ok = ct_report(&rp);
    track_note_manual_report(ct_mono_s());
    ESP_LOGI("PUB", "Manual publish %s", ok ? "SUCCESS" : "FAILED");
    seq_report(ok ? "手动上报（成功）" : "手动上报（失败）");

    // 结果指示：成功闪 3 下，失败长亮一下
    if (ok) {
        led_blink(LED_CONN_PIN, 3, 120, 120);
    } else {
        led_blink(LED_CONN_PIN, 1, 1000, 200);
    }

    // 只关我们自己开起来的模组，避免打断周期任务的状态
    if (powered_here) {
        modem_power_off_soft();
    }

    modem_bus_unlock();
    s_manual_pub_running = false;
    vTaskDelete(NULL);
}

/* ===================== 模组调试保持模式 =====================
 * 长按 IO0 进入。只做一件事：确认模组开着；没开就打一次 PWRKEY。
 * 之后 ESP32 什么都不做 —— 不发 AT、不碰 GNSS、不闪灯、不再动任何引脚，
 * 把板子完整交给你用模组的 USB 口调试。只能靠复位退出。
 * ============================================================ */
static void modem_debug_hold_task(void *pv)
{
    (void)pv;

    /* 永久占住模组总线锁，这样双击的手动上报会自己跳过，不来抢 UART1。 */
    modem_bus_lock(portMAX_DELAY);
    s_modem_debug_hold = true;

    ESP_LOGW("HOLD", "=== 模组调试保持模式 ===");

    // 1. 确保 3.8V 轨打开
    modem_power_enable(true);
    vTaskDelay(pdMS_TO_TICKS(200));

    // 2. 看 STATUS：为 0 就是没开机，打一次 PWRKEY
    int st = gpio_get_level(MODEM_STATUS_PIN);
    ESP_LOGW("HOLD", "STATUS(IO%d) = %d", MODEM_STATUS_PIN, st);

    if (st == 0) {
        ESP_LOGW("HOLD", "模组未开机，打 PWRKEY：IO%d 置 1 保持 2 秒再释放", QT_POWER_PIN);
        gpio_set_level(QT_POWER_PIN, 1);
        vTaskDelay(pdMS_TO_TICKS(2000));
        gpio_set_level(QT_POWER_PIN, 0);

        // 等模组起来，每秒看一次 STATUS，最多 10 秒
        for (int i = 1; i <= 10; ++i) {
            vTaskDelay(pdMS_TO_TICKS(1000));
            st = gpio_get_level(MODEM_STATUS_PIN);
            ESP_LOGW("HOLD", "  +%d s  STATUS = %d", i, st);
            if (st) { break; }
        }
    } else {
        ESP_LOGW("HOLD", "模组已经开着，不打 PWRKEY");
    }

    ESP_LOGW("HOLD", "%s", st ? "模组已开机，交给 USB 侧调试"
                              : "STATUS 仍为 0，模组没起来（查 3.8V 轨 / PWRKEY 到 J10.7 的通路）");
    ESP_LOGW("HOLD", "ESP32 停止一切操作。退出请复位板子。");

    // 3. 到此为止，什么都不做
    vTaskSuspend(NULL);
    while (1) { vTaskDelay(portMAX_DELAY); }
}

void mqtt_modem_debug_hold(void)
{
    if (s_modem_debug_hold) {
        ESP_LOGW("HOLD", "已经在调试保持模式了");
        return;
    }
    xTaskCreate(modem_debug_hold_task, "modem_hold", 3072, NULL, 6, NULL);
}

void mqtt_manual_publish_request(void)
{
    if (s_manual_pub_running) {
        ESP_LOGW("PUB", "Manual publish already in progress, ignoring");
        return;
    }
    s_manual_pub_running = true;
    if (xTaskCreate(manual_publish_task, "manual_pub", 6144, NULL, 7, NULL) != pdPASS) {
        s_manual_pub_running = false;
        ESP_LOGE("PUB", "Failed to create manual publish task");
    }
}
#else  // !ENABLE_MQTT
void mqtt_manual_publish_request(void)
{
    ESP_LOGW("PUB", "Manual publish ignored: ENABLE_MQTT=0");
}
#endif // ENABLE_MQTT

#if ENABLE_DEEP_SLEEP
/* 进入 deep sleep。不返回：醒来等同于复位，从 app_main 重新跑一遍。
 * 跨睡眠不保留任何 RAM 状态——IMEI 每轮重读一次（模组本来就要重启），
 * APN 同理，成本可以忽略。 */
static void enter_deep_sleep_cycle(uint32_t seconds, bool arm_ext1, uint32_t hb_left_s)
{
    bool acc_armed = false;

    /* 加速度计挂在 3V3_ALWAYS_ON 上，MCU 睡了它不会跟着睡。
     * 必须显式写 power-down，否则高分辨率 100 Hz 会一直吃 ~185 µA
     * （电池侧约 360 µA，比整机其余底噪加起来还多）。 */
#if ENABLE_TRACKING_POLICY
    /* 阶段一：不再 power-down，而是切到 10 Hz 低功耗 + 锁存中断（约 3 µA）。
     * 这样下一轮醒来能拿到「整个睡眠窗口动过没有」这一个 bit。 */
    if (!motion_arm_for_sleep()) {
        ESP_LOGW("SLEEP", "加速度计布防失败，退回 power-down（本轮锁存位不可用）");
        motion_sensor_power_down();
    } else {
        acc_armed = true;
    }
#else
    motion_sensor_power_down();
#endif

    /* 围栏报警中：这一觉改成 light sleep 闪灯（RAM、GPIO 电平都保持，加速度计已布防）。
     * 睡满或被晃醒后，再深睡 10 ms 马上醒 —— 醒来照常从 app_main 走一遍，读锁存位、判断要不要报。
     * 原来是长睡 A（ext1 开）才在 IO17 变高时提前结束；冷却 B 本来就不理会晃动，这里也一样。 */
    const uint32_t planned_s = seconds;
    bool alarm_sleep = fence_run_alarm() && !s_lowbat_sleeping;   /* 低电量深度保护：不闪灯不响 */
    if (alarm_sleep && acc_armed) {
        /* 0.6.2：刚布防时可能锁一个假中断（见 alarm_hold），等 1 s 稳定再清掉，免得一睡就被「晃醒」 */
        vTaskDelay(pdMS_TO_TICKS(1000));
        motion_poll_latch();
    }
    if (alarm_sleep) {
        fence_alarm_light_sleep(seconds, arm_ext1 && acc_armed, false, NULL);
        arm_ext1 = false;
    }

    // 锁住 RTC GPIO 的电平（GNSS 供电必须保持，围栏引脚必须保持低）
    deep_sleep_prepare_pins();

#if CT_WAKE_EXT1
    /* ext1：IO17 ← LIS2DH12 INT1，锁存、高有效、推挽（加速度计在常开轨上，睡眠期一直驱动）。
     * 开不了的两种情况都退回「冷却睡」（定时 check_s、不开 ext1），醒来照样读锁存位：
     *   - 加速度计没布防成功：INT1 不会动，开了也白开
     *   - IO17 已经是高：布防到现在这零点几秒里又动了，开了会立刻醒 */
    if (arm_ext1) {
        const uint32_t cool = ct_cfg()->check_s;
        gpio_set_direction(MOTION_SENSOR_INT1_PIN, GPIO_MODE_INPUT);
        gpio_pullup_dis(MOTION_SENSOR_INT1_PIN);
        gpio_pulldown_dis(MOTION_SENSOR_INT1_PIN);
        int lv = gpio_get_level(MOTION_SENSOR_INT1_PIN);
        if (!acc_armed || lv) {
            ESP_LOGW("SLEEP", "%s，这一觉不开 ext1，改成冷却睡 %lu s",
                     !acc_armed ? "加速度计没布防" : "IO17 已经是高（刚又动了）",
                     (unsigned long)cool);
            arm_ext1 = false;
            if (seconds > cool) seconds = cool;
        }
    }
    if (arm_ext1) {
        ESP_ERROR_CHECK(esp_sleep_enable_ext1_wakeup(1ULL << MOTION_SENSOR_INT1_PIN,
                                                     ESP_EXT1_WAKEUP_ANY_HIGH));
    }
    /* RTC_PERIPH 交给 IDF 自动决定（ext1 + 定时器下会断电）。P0 实测 ext1 不额外耗电。 */
    esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_AUTO);
#else
    (void)acc_armed;
    arm_ext1 = false;
#endif

    if (alarm_sleep) {
        esp_sleep_enable_timer_wakeup(10 * 1000ULL);       /* light sleep 已经睡过了，马上醒 */
        track_note_sleep(TRACK_SLEEP_ALARM, planned_s, planned_s >= hb_left_s);
        ESP_LOGI("SLEEP", "deep sleep 10 ms（报警 light sleep 之后，马上醒）");
    } else {
    esp_sleep_enable_timer_wakeup((uint64_t)seconds * 1000000ULL);
    /* 记下这一觉的睡法，醒来好分清是「心跳定时器」还是「冷却定时器」 */
    track_note_sleep(arm_ext1 ? TRACK_SLEEP_A : (CT_WAKE_EXT1 ? TRACK_SLEEP_B : TRACK_SLEEP_POLL),
                     seconds, seconds >= hb_left_s);
    ESP_LOGI("SLEEP", "deep sleep：%s，定时 %lu s%s（醒来从 app_main 重新开始）",
             arm_ext1 ? "A 长睡" : (CT_WAKE_EXT1 ? "B 冷却" : "轮询"),
             (unsigned long)seconds, arm_ext1 ? " + IO17 加速度计中断" : "");
    }

#if DEEPSLEEP_WAKE_ON_BUTTON
    /* IO0 低电平唤醒。
     * 坑：IO0 的高电平只靠 gpio_init() 里的内部上拉，板上没有外部上拉电阻
     * （原理图 IO0 只接 SW2 到地 + 测试点 TP6）。进 deep sleep 后数字域的上拉
     * 会被关闭，引脚浮空 -> 读成低 -> ext0 立刻触发 -> 刚睡下就醒，死循环。
     * 所以必须显式打开 RTC 域的上拉，并关掉下拉。 */
    rtc_gpio_pullup_en((gpio_num_t)BUTTON_PIN);
    rtc_gpio_pulldown_dis((gpio_num_t)BUTTON_PIN);

    int io0 = gpio_get_level(BUTTON_PIN);
    if (io0 == 0) {
        // 按键卡住或被按着，此时挂 ext0 必然立刻唤醒，干脆不挂
        ESP_LOGW("SLEEP", "IO%d 当前为低，跳过按键唤醒源（否则会立刻被唤醒）", BUTTON_PIN);
        ESP_LOGI("SLEEP", "唤醒源：仅定时器 %lu 秒", (unsigned long)seconds);
    } else {
        esp_sleep_enable_ext0_wakeup((gpio_num_t)BUTTON_PIN, 0);
        ESP_LOGI("SLEEP", "唤醒源：定时器 %lu 秒 + IO%d 按键（RTC 上拉已开，当前电平=%d）",
                 (unsigned long)seconds, BUTTON_PIN, io0);
    }
#else
    ESP_LOGI("SLEEP", "唤醒源：定时器 %lu 秒", (unsigned long)seconds);
#endif

    vTaskDelay(pdMS_TO_TICKS(100));   // 让日志吐完
    esp_deep_sleep_start();
}
#endif // ENABLE_DEEP_SLEEP

#if !ENABLE_TRACKING_POLICY
#error "P1（ct/v1）需要 ENABLE_TRACKING_POLICY=1：心跳和动作限频都在 tracking_policy 里"
#endif

static const char *act_event_str(track_event_t e)
{
    switch (e) {
        case TRACK_EV_MOTION: return "motion";
        case TRACK_EV_STILL:  return "still";
        default:              return "doubt";
    }
}

static ct_reason_t reason_of(track_report_t r)
{
    switch (r) {
        case TRACK_RPT_BOOT:      return CT_REASON_BOOT;
        case TRACK_RPT_MOTION:    return CT_REASON_MOTION;
        case TRACK_RPT_HEARTBEAT: return CT_REASON_HEARTBEAT;
        case TRACK_RPT_FENCE:     return CT_REASON_FENCE;
        default:                  return CT_REASON_NONE;
    }
}

/* latched = 本轮醒来读到的锁存位。睡多久、开不开 ext1 见 track_sleep_plan()。
 * 在上报做完之后才算：上报可能花掉一两分钟，要按那一刻算离心跳还有多久。 */
static void cycle_sleep(bool latched)
{
    track_sleep_t sp = track_sleep_plan(latched, ct_mono_s());
    track_sleep_apply_fence(&sp, latched, fence_run_need_fix());
    uint32_t cap = fence_run_sleep_cap_s(latched);  /* 报警各阶段 / 疑似出界 + 静止（0.6.0） */
    if (cap && sp.sleep_s > cap) {
        ESP_LOGI("TRACK", "围栏：这一觉最多 %lu s（报警阶段 %d）", (unsigned long)cap, fence_run_alarm_phase());
        sp.sleep_s = cap;
    }
    ESP_LOGI("TRACK", "睡眠计划：锁存=%d -> %s %lu s（距心跳 %lu s）",
             (int)latched,
             sp.arm_ext1 ? "A 长睡(ext1)" : (CT_WAKE_EXT1 ? "B 冷却" : "轮询"),
             (unsigned long)sp.sleep_s, (unsigned long)sp.hb_left_s);
#if ENABLE_DEEP_SLEEP
    enter_deep_sleep_cycle(sp.sleep_s, sp.arm_ext1, sp.hb_left_s);   /* 不返回：醒来是复位，从 app_main 重新开始 */
#else
    vTaskDelay(pdMS_TO_TICKS(sp.sleep_s * 1000U));
#endif
}

/* ================= 0.6.2：报警流程（方案 2，hardware_config.h「报警期间」） =================
 *   在动：警戒（GNSS 开、每秒判）+ 模组在线，每 CT_ALARM_MOVE_RPT_S 报位置
 *   静止 120 s：关 GNSS，light sleep（灯照闪），模组再在线 CT_ALARM_HOLD_S；RI 叫醒读下行，动了回到「在动」
 *   在线满了还没动：关模组，每 CT_ALARM_STILL_FIX_S 醒来警戒 CT_ALARM_SEG_S + 上报，没动接着睡
 *   电池低：不在线，警戒 CT_ALARM_SEG_S / 睡 CT_ALARM_LOWBAT_OFF_S 交替 */
RTC_DATA_ATTR static uint8_t s_alarm_still;   /* 报警、静止、模组已关：醒来没动就只做一小段警戒 */

static void gnss_on_for_watch(void)
{
    if (s_gnss_running) return;
    gnss_enable(true);
    gnss_reset_release();
    gnss_wake_from_standby2();
    gnss_reset_state_for_ttff();
    s_gnss_running = true;
}

/* 报警、静止：模组在线、MCU light sleep。返回 0 到时间 / 1 动了 / 2 报警解除了 */
static int alarm_hold(uint32_t seconds)
{
    ESP_LOGW("FENCE", "===== 报警中、静止：关 GNSS，模组再在线 %lu s（来下行就醒），动一下就回到警戒 =====",
             (unsigned long)seconds);
    /* 不重新布防：重配置的一瞬间高通滤波还没稳，会锁一个假中断、IO17 变高，刚睡下就被当成「动了」
     * （12-07 天台：盒子没动，进在线等待马上又回到警戒，GNSS @ 归零）。
     * 警戒里已经布防过，这里只把锁存读掉；没布防过才布防，并等 1 s 让它稳定再清一次 */
    if (!s_acc_armed) {
        s_acc_armed = motion_arm_for_sleep();
        if (!s_acc_armed) ESP_LOGW("FENCE", "加速度计布防失败：这段在线期间动了也叫不醒");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    motion_poll_latch();
    bool ignored_early = false;                        /* 刚睡下 2 s 内的「动了」只信第二次 */
    uint32_t left = seconds;
    uint32_t ri_handled = modem_ri_edges();
    while (left > 0) {
#if ENABLE_MQTT
        if (link_active() && !ct_link_is_open()) {       /* 连接断了 / 还没连上：让后台先试一次（睡着时它跑不了） */
            xTaskNotifyGive(s_up_task);
            vTaskDelay(pdMS_TO_TICKS(200));
            link_wait_idle(90000);
        }
#endif
        if (!link_wait_idle(20000)) ESP_LOGW("FENCE", "后台上报 20 s 还没闲下来，先睡");
        if (!fence_run_alarm()) return 2;
        if (modem_ri_edges() != ri_handled) {          /* 醒着时模组吐过通知：先让后台读一次再睡 */
            ri_handled = modem_ri_edges();
#if ENABLE_MQTT
            s_link_req_service = true;
            xTaskNotifyGive(s_up_task);
#endif
            vTaskDelay(pdMS_TO_TICKS(300));
            continue;
        }
        uint32_t used = 0;
        bool online = link_active() && ct_link_is_open();
        int why = fence_alarm_light_sleep(left > 60 ? 60 : left, true, online, &used);
        left = used >= left ? 0 : left - used;
        if (why == 1 && used < 2 && !ignored_early) {
            ignored_early = true;
            motion_poll_latch();                       /* 读掉锁存，IO17 回低；真在动的话马上又会锁上 */
            ESP_LOGW("FENCE", "刚睡下就有加速度计中断：当作布防抖动，清掉再睡（再来一次才算动了）");
            continue;
        }
        if (why == 1) { ESP_LOGW("FENCE", "报警在线期间动了：回到警戒"); return 1; }
        if (why == 2) {
#if ENABLE_MQTT
            s_link_req_service = true;
            xTaskNotifyGive(s_up_task);
#endif
            vTaskDelay(pdMS_TO_TICKS(300));
        }
    }
    return 0;
}

/* 警戒结束之后（GNSS 已关）、还在报警：决定在线 / 关模组 / 睡多久 */
static void alarm_after_watch(bool moved, bool seg, bool lowbat)
{
    if (!fence_run_alarm()) {                          /* 解除了：回到普通流程 */
        s_alarm_still = 0;
        upload_flush(CT_WATCH_FLUSH_S);
        cycle_sleep(moved);
        return;
    }
    if (lowbat) {
        upload_flush(CT_WATCH_FLUSH_S);
        fence_run_set_alarm_cap(CT_ALARM_LOWBAT_OFF_S);
        cycle_sleep(moved);
        return;
    }
    if (seg) {
        if (moved) { s_alarm_still = 0; return; }       /* 定时看的时候动了：回到循环开头，按「在动」走 */
    } else {
        s_alarm_still = 0;
        int r = alarm_hold(CT_ALARM_HOLD_S);
        if (r == 1) return;                             /* 动了：回到循环开头，模组还在线 */
        if (r == 2) { upload_flush(CT_WATCH_FLUSH_S); return; }
    }
    ESP_LOGW("FENCE", "报警中、静止：关模组，%d s 后醒来看一次（动了提前醒）", CT_ALARM_STILL_FIX_S);
    upload_flush(CT_WATCH_FLUSH_S);
    s_alarm_still = 1;
    fence_run_set_alarm_cap(CT_ALARM_STILL_FIX_S);
    cycle_sleep(false);
}

static void alarm_cycle(void)
{
    bool latched = motion_read_and_clear_latch();      /* 上一觉里动过没有 */
#if ENABLE_MQTT
    if (!s_link_locked) battery_snapshot_idle();       /* 模组关着才是空载电压 */
#endif
    bool lowbat = s_vbat_idle > 0.0f && s_vbat_idle < CT_WATCH_VBAT_MIN;
    bool seg = lowbat || (s_alarm_still && !latched);
    ESP_LOGW("FENCE", "===== 报警中（已 %lu s）：%s =====", (unsigned long)fence_run_alarm_age_s(),
             lowbat ? "电池低，间歇警戒、不在线" :
             seg ? "静止中，定时醒来看一下（警戒一小段 + 上报）" : "在动 / 刚报警：警戒 + 模组在线");
    fence_run_set_alarm_rpt_s(lowbat ? CT_ALARM_LOWBAT_RPT_S : CT_ALARM_MOVE_RPT_S);
    if (!lowbat) link_hold(true);
    TickType_t g0 = xTaskGetTickCount();
    gnss_on_for_watch();
    bool moved = fence_watch_run(g0, NULL, seg ? CT_ALARM_SEG_S : 0);
    gnss_enter_standby2();
    s_gnss_running = false;
    alarm_after_watch(moved, seg, lowbat);
}

/* ================= 周期任务（MQTT_PROTOCOL.md） =================
 * 每次醒来（ext1 被晃醒 / 冷却到期 / 心跳到期；轮询方式下每 check_s）：
 *   1) 读加速度计锁存位（+ 必要时 5 秒采样）→ track_decide() 决定这一轮报不报、为什么报
 *   2) 要报：按原因定定位超时（motion/boot 90 s，heartbeat 30 s，0 = 不开 GNSS）
 *   3) 不管有没有定位都上报 —— 定位失败时 gps=null + fix_fail
 *   4) GNSS 回 Backup，模组 QPOWD + 断轨，深睡
 * ================================================================ */
/* ================= V1.1：软件低电量保护（hardware_config.h CT_LOWBAT_*） =================
 * 每轮开头、模组关着时量一次电压，更新 s_lowbat：
 *   0 正常 → < 3.40 → 1 不联网（进入时先发一条 low_bat）→ < 3.20 → 2 深度保护（只睡）
 *   2 → ≥ 3.40 → 1；1 → ≥ 3.50 → 0 */
static int lowbat_update(void)
{
    if (link_active() || modem_is_powered()) return s_lowbat;   /* 模组开着时电压被拉低，这一轮不判 */
    float v_raw = read_battery_voltage();
    int   ma = -1;
#if CT_HW_REV >= 11
    if (chg_det_state() == CHG_ST_CHARGING) ma = chg_current_ma();
#endif
    float v = battery_ocv_from(v_raw, ma);   /* 充电中扣掉 I × R，免得一晒太阳就误判「电回来了」 */
    if (ma > 0) ESP_LOGI("LOWBAT", "充电中 %d mA：%.2f V → 补偿后 %.2f V", ma, (double)v_raw, (double)v);
    uint8_t old = s_lowbat, st = old;
    if (v < CT_LOWBAT_DEEP_V)                          st = 2;
    else if (st == 2 && v >= CT_LOWBAT_DEEP_EXIT_V)    st = (v >= CT_LOWBAT_EXIT_V) ? 0 : 1;
    else if (st == 1 && v >= CT_LOWBAT_EXIT_V)         st = 0;
    else if (st == 0 && v < CT_LOWBAT_NET_V)           st = 1;
    static const char *const nm[] = { "正常", "不联网", "深度保护（只睡）" };
    if (st != old) {
        ESP_LOGW("LOWBAT", "电池 %.2f V：低电量保护 %s → %s", (double)v, nm[old], nm[st]);
        if (st == 0) s_lowbat_reported = false;          /* 下次再进低电量还要报一次 */
        s_lowbat = st;
    } else if (st) {
        ESP_LOGW("LOWBAT", "电池 %.2f V：低电量保护保持「%s」", (double)v, nm[st]);
    }
    return st;
}

static void lowbat_deep_sleep(void)
{
    ESP_LOGW("LOWBAT", "深度保护：不开模组 / GNSS / 高压，不处理报警，%d s 后再量电压", CT_LOWBAT_SLEEP_S);
    buzzer_set(false);
    fence_rails_enable(false);
    gnss_ensure_standby_fast();
    modem_power_enable(false);
    s_lowbat_sleeping = true;
#if ENABLE_DEEP_SLEEP
    enter_deep_sleep_cycle(CT_LOWBAT_SLEEP_S, false, CT_LOWBAT_SLEEP_S);   /* 不返回 */
#else
    vTaskDelay(pdMS_TO_TICKS(CT_LOWBAT_SLEEP_S * 1000U));
    s_lowbat_sleeping = false;
#endif
}

void gps_mqtt_cycle_task(void* pv)
{
    const ct_cfg_t *c = ct_cfg();
    ESP_LOGI("TRACK", "ct/v1：设备 %s｜心跳间隔 %u min｜走动时每 %u s 报一次｜%s %u s｜"
                      "定位等待 走动 %u s / 心跳 %u s｜在动门限 %u mg",
             devid_get(), c->heartbeat_min, c->motion_min_s,
             CT_WAKE_EXT1 ? "晃一下后再看" : "轮询间隔", c->check_s,
             c->fix_timeout_s, c->hb_fix_timeout_s, c->motion_th_mg);

    while (1) {
        bool powered_modem = false;
        bool woke_gnss     = false;

        /* ---- 0a) 低电量保护（V1.1）：深度保护只睡；刚进低电量先报一条 low_bat ---- */
        int  lb = lowbat_update();
        bool lowbat_rpt = (lb >= 1 && !s_lowbat_reported);
        if (lb == 2 && !lowbat_rpt) {
            lowbat_deep_sleep();
            continue;
        }

        /* ---- 0) 报警中：报警流程（0.6.2 方案 2，见 alarm_cycle） ---- */
        fence_run_sync();
        if (!lowbat_rpt && fence_run_alarm()) {
            alarm_cycle();
            continue;
        }
        /* 刚从报警 / 警戒出来、模组还在线：先发完、断开（下面的同步上报要用模组） */
        if (link_active()) upload_flush(CT_WATCH_FLUSH_S);
        s_alarm_still = 0;

        /* ---- 1) 运动判定 + 上报决策 ----
         * 放在唤醒 GNSS 之前：不上报的轮次 GNSS 一直在 Backup，RESET_N 都不用打。 */
        fence_run_sync();       /* 冷启动或上一轮下行换了围栏：先对齐判定状态 */
        track_input_t ti = { .latched = true, .activity_mg = -1, .now_s = ct_mono_s(),
                             .fence_fix = fence_run_need_fix() };
        ti.latched = motion_read_and_clear_latch();
        if (ti.latched) {
            ti.activity_mg = motion_activity_mg(MOTION_WINDOW_MS, NULL, NULL);
        } else {
            ESP_LOGI("TRACK", "睡眠窗口全程静止，跳过 %d ms 采样", MOTION_WINDOW_MS);
        }
        track_output_t td = track_decide(ti);
        if (lowbat_rpt) {
            /* 低电量那一条：不定位，马上报（借用心跳的记账，免得紧接着又报心跳） */
            td.do_gnss = false;
            if (td.report == TRACK_RPT_NONE) td.report = TRACK_RPT_HEARTBEAT;
            ESP_LOGW("LOWBAT", "进入低电量：发一条 low_bat（不定位），之后不再联网");
        }

        ESP_LOGW("TRACK", "第 %lu 轮｜锁存=%d 活动=%d mg -> %s%s｜%s%s",
                 (unsigned long)track_cycles(), (int)ti.latched, ti.activity_mg,
                 track_event_str(td.event), td.cold_boot ? "(冷启动)" : "",
                 td.report == TRACK_RPT_NONE ? "不上报" : track_report_str(td.report),
                 ti.fence_fix ? "｜围栏确认中，强制定位" : "");

        if (td.report == TRACK_RPT_NONE && !td.do_gnss) {
            /* gnss_init() 切 IO2 方向时可能给出复位脉冲把它叫醒，醒着没人管就是 40 mA 整个窗口 */
            gnss_ensure_standby_fast();
            modem_power_enable(false);
            cycle_sleep(ti.latched);
            continue;
        }

        ct_report_t rp = {
            .reason     = reason_of(td.report),
            .gnss_tried = false,
            .fix_ok     = false,
            .ttff_s     = -1.0f,
            .act_event  = act_event_str(td.event),
            .act_mg     = ti.activity_mg,
            .still_min  = td.still_min,
            .vbat       = 0.0f,
            .fix_s      = -1.0f,
        };
        if (lowbat_rpt) rp.reason = CT_REASON_LOW_BAT;

        /* ---- 2) 定位 ---- */
        if (td.do_gnss) {
            /* 深睡醒来模组还在 Backup，只能 RESET_N 唤醒；对已在跑的模组只是重启一次，无害 */
            gnss_enable(true);
            gnss_reset_release();
            gnss_wake_from_standby2();
            woke_gnss = true;
            s_gnss_running = true;
            if (td.cold_boot) gnss_navsat_ensure(CT_GNSS_NAVSAT_DEF);   /* 上电 / 复位：星座设置不对就改回来并保存 */

            gnss_last_location.valid = false;
            gnss_reset_state_for_ttff();
            ESP_LOGI("GPS", "等定位（%s，超时 %lu s；要求卫星>=%d、HDOP<=%.1f、连续 %d s）...",
                     track_report_str(td.report), (unsigned long)td.fix_timeout_sec,
                     CT_FIX_MIN_SATS, (double)CT_FIX_MAX_HDOP, CT_FIX_STABLE_S);
            TickType_t t0 = xTaskGetTickCount();
            bool accepted = wait_for_good_fix(td.fix_timeout_sec * 1000U, &rp.fix);
            rp.gnss_tried = true;

            if (accepted) {
                rp.fix_ok = true;
                rp.fix_mono_s = ct_mono_s();
                rp.ttff_s = (float)((xTaskGetTickCount() - t0) * portTICK_PERIOD_MS) / 1000.0f;
                rp.fix_s  = rp.ttff_s;
                gnss_last_location.lat_deg = rp.fix.lat_deg;   /* 让其它地方看到的也是这一点 */
                gnss_last_location.lon_deg = rp.fix.lon_deg;
                ESP_LOGI("GPS", "定位：%.6f, %.6f  卫星 %d  HDOP %.1f  用时 %.1f s",
                         rp.fix.lat_deg, rp.fix.lon_deg, rp.fix.sats, rp.fix.hdop, rp.ttff_s);
                if (!ct_time_from_gnss()) {
                    ESP_LOGW("GPS", "RMC 没有日期，本轮不用 GNSS 校时");
                }
                /* 警戒模式（0.6.0）：W 以内 / 界外 / 报警中 → GNSS 不关，每秒判一次，由它决定；
                 * 这一轮本来要报的交给它在第一次判定之后投递 */
                double d0;
                bool have_d = fence_run_dist(rp.fix.lat_deg, rp.fix.lon_deg, &d0);
                if (have_d) {
                    battery_snapshot_idle();
                    if (fence_run_want_watch(d0, s_vbat_idle)) {
#if ENABLE_DEEP_SLEEP
                        app_note_fix_ok();
#endif
                        rp.vbat = s_vbat_idle;
                        link_hold(true);                 /* 0.6.2：警戒期间模组在线待命 */
                        bool mv = fence_watch_run(t0, td.report != TRACK_RPT_NONE ? &rp : NULL, 0);
                        gnss_enter_standby2();
                        s_gnss_running = false;
                        if (fence_run_alarm()) {         /* 警戒里出界报警了：交给报警流程，模组保持在线 */
                            alarm_after_watch(mv, false, false);
                            continue;
                        }
                        upload_flush(CT_WATCH_FLUSH_S);
                        modem_power_enable(false);
                        cycle_sleep(mv);
                        continue;
                    }
                }
                /* 不进警戒（离边界远 / 预算用完 / 电池低）：快照，直接用快速定位（余量按开机时长，约 12 m） */
                fence_run_eval(rp.fix.lat_deg, rp.fix.lon_deg, rp.fix_s);
                int due = fence_run_report_due();
                if (due == 1) {
                    rp.reason = CT_REASON_FENCE;
                    if (td.report == TRACK_RPT_NONE) td.report = TRACK_RPT_FENCE;
                } else if (due == 2 && td.report == TRACK_RPT_NONE) {
                    rp.reason = CT_REASON_ALARM;
                    td.report = TRACK_RPT_FENCE;
                }
#if ENABLE_DEEP_SLEEP
                app_note_fix_ok();
#endif
            } else {
                ESP_LOGW("GPS", "%lu s 内没有合格定位 —— 照样上报（gps=null, fix_fail）",
                         (unsigned long)td.fix_timeout_sec);
            }
        } else {
            ESP_LOGI("GPS", "心跳配置为不开 GNSS（hb_fix_timeout_s=0）");
        }

        /* 只为围栏确认而定位、状态又没变 → 不联网，直接睡 */
        if (td.report == TRACK_RPT_NONE) {
            ESP_LOGI("TRACK", "围栏确认定位完成，报警状态没变，本轮不上报");
            gnss_enter_standby2();
            s_gnss_running = false;
            modem_power_enable(false);
            cycle_sleep(ti.latched);
            continue;
        }

        /* ---- 3) 上报：不管有没有定位 ---- */
        bool skip_net = (lb >= 1 && !lowbat_rpt);
        if (skip_net) {
            ESP_LOGW("LOWBAT", "电池低（低电量保护），本轮不联网（[%s] 不发）", ct_reason_str(rp.reason));
        }
#if ENABLE_MQTT
        if (!skip_net) {
        modem_bus_lock(portMAX_DELAY);          /* 独占模组，手动上报会让路 */
        battery_snapshot_idle();                /* 模组上电前的空载电压 */
        rp.vbat = s_vbat_idle;

        led_blink(LED_CONN_PIN, GPS_UPLOAD_BLINK_TIMES,
                  GPS_UPLOAD_BLINK_ON_MS, GPS_UPLOAD_BLINK_OFF_MS);

        seq_begin();
        if (!modem_is_powered()) {
            modem_power_cycle();
            step("模组开机");
        } else {
            step("模组开机(已开,跳过)");
        }
        powered_modem = true;

        bool pub_ok = ct_report(&rp);
        track_note_publish(pub_ok);
        if (pub_ok) fence_run_note_reported();
        if (lowbat_rpt) s_lowbat_reported = true;   /* 只试一次 */
        seq_report(pub_ok ? "上报（成功）" : "上报（失败）");
#if ENABLE_DEEP_SLEEP
        if (pub_ok) { app_note_publish_ok(); }
#endif
        }   /* !skip_net */
#endif
        /* 失败也记一次：没信号时每 check_s 重试会把电池耗光，等下一个心跳 / 动作再试 */
        track_note_report(td.report, ti.now_s);

#if CT_GNSS_DIAG && ENABLE_MQTT
        /* ---- 3b) GNSS 诊断：本轮连网收到了新的 diag 下行 ----
         * 模组总线锁还拿着；诊断里会自己关 / 开 EG800，结束时模组是开着的，
         * 下面第 4 步照常 QPOWD + 断轨 + 解锁。GNSS 结束时还醒着，第 4 步送回 Backup。 */
        {
            ct_diag_req_t dr;
            if (ct_diag_pending(&dr)) {
                if (dr.mode == 1) gnss_exp_run(&dr);
                else              gnss_diag_run(dr.ver, dr.minutes);
                woke_gnss = true;
            }
        }
#endif

        /* ---- 4) 省电：GNSS Backup + 模组关机断轨 + 深睡 ----
         * 例外：刚进入报警第一段（快照判出来的，没进警戒）→ GNSS 不关，关掉模组后回到循环开头进警戒 */
        bool to_cont = fence_run_alarm_phase() == 1;
        if (to_cont && woke_gnss) {
            ESP_LOGW("FENCE", "出界报警：GNSS 保持开着，转入连续定位");
        } else if (woke_gnss) {
            gnss_enter_standby2();
            s_gnss_running = false;
        } else {
            gnss_ensure_standby_fast();
        }
        if (powered_modem) {
#if ENABLE_MQTT
            modem_power_down_full();
            modem_bus_unlock();                 /* 和第 3 步的 lock 配对 */
#endif
        } else {
            modem_power_enable(false);
        }
        if (to_cont) continue;
        cycle_sleep(ti.latched);
    }
}

void mqtt_init(void)
{
    /* 幂等：自测模式下 app_main 和 Selftest_task 都会调到这里，
     * 重复 uart_driver_install() 返回 ESP_ERR_INVALID_STATE，会被
     * ESP_ERROR_CHECK 直接 abort。 */
    static bool inited = false;
    if (inited) {
        ESP_LOGI("UART", "mqtt_init() 已初始化过，跳过");
        return;
    }
    inited = true;

    if (s_modem_mutex == NULL) {
        s_modem_mutex = xSemaphoreCreateMutex();
    }

    // 初始化 UART1 (普通轮询模式)
    uart_config_t uart_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    
    ESP_LOGI("UART", "UART1 initialized at 115200 baud with polling mode");
    
    // 安装UART驱动，不使用中断
    ESP_ERROR_CHECK(uart_driver_install(UART_EG800_NUM, BUF_SIZE * 2, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_EG800_NUM, &uart_config));
    // uart_set_pin(port, tx_io, rx_io, rts, cts)
    ESP_ERROR_CHECK(uart_set_pin(UART_EG800_NUM, MODEM_UART_TX_PIN, MODEM_UART_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_LOGI("UART", "Modem UART pins: TX=IO%d -> EG800 RXD, RX=IO%d <- EG800 TXD",
             MODEM_UART_TX_PIN, MODEM_UART_RX_PIN);
    modem_ri_init();      /* 0.6.1：RI 只计数，0.6.2 在线待命时用来叫醒 light sleep */
}

mqtt_state_t get_mqtt_state(void)
{
#if ENABLE_MQTT
    return mqtt_state;
#else
    return MQTT_STATE_IDLE;
#endif
}

void set_mqtt_state(mqtt_state_t state)
{
#if ENABLE_MQTT
    mqtt_state = state;
#endif
}