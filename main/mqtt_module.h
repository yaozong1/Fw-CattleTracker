#ifndef MQTT_MODULE_H
#define MQTT_MODULE_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "gnss_module.h"

// MQTT连接状态
typedef enum {
    MQTT_STATE_IDLE,
    MQTT_STATE_INIT_NETWORK,
    MQTT_STATE_CONNECTING,
    MQTT_STATE_CONNECTED,
    MQTT_STATE_DISCONNECTED,
    MQTT_STATE_ERROR
} mqtt_state_t;

// MQTT相关配置（从mqtt_config.h获取）
#ifndef APN_NAME
#define APN_NAME ""
#endif
#ifndef MQTT_KEEPALIVE
#define MQTT_KEEPALIVE 120
#endif
#ifndef MQTT_QOS_LEVEL
#define MQTT_QOS_LEVEL 0
#endif

// 设备标识：deviceId 绑定模组 IMEI。
// device_fetch_imei() 在网络初始化时自动调一次，成功后结果被缓存。
bool device_fetch_imei(void);
const char* device_get_id(void);
bool device_id_is_imei(void);

// 拼出 fleet/<deviceId>/<suffix>，deviceId 取自 IMEI
void mqtt_build_topic(char *out, size_t out_sz, const char *suffix);

// 读信号强度：返回 dBm（拿不到返回 0），raw_rssi 回填原始 CSQ 值（99=无信号）
int modem_get_csq_dbm(int *raw_rssi);

// AT命令函数
void send_at_command(const char* command);
bool wait_for_ok(uint32_t timeout_ms);
int uart_read_response(char* buffer, int max_len, int timeout_ms);

// MQTT功能函数
bool mqtt_init_network(void);
bool mqtt_connect_broker(void);
bool mqtt_publish_message(const char* topic, const char* message);
bool mqtt_publish_ex(const char* topic, const char* message, int qos, bool retain);

/* 下行：一次订阅多个 topic（QoS1），SUBACK 后在 window_ms 内收集 retained 消息，
 * 对每条 +QMTRECV 回调 cb(topic, payload, len)。payload 以 '\0' 结尾，回调返回后失效。
 * 返回是否收到 SUBACK。 */
typedef void (*mqtt_recv_cb_t)(const char *topic, const char *payload, int len);
bool mqtt_subscribe_collect(const char *const topics[], int n_topics,
                            uint32_t window_ms, mqtt_recv_cb_t cb);
bool mqtt_disconnect_broker(void);
void mqtt_poll_urc(void);

/* 0.6.1 缓存接收（RECV_TEST.md）：
 * mqtt_recv_is_buffered()  本次连接是否用缓存模式（设不上会退回 0.6.0 的直接接收）
 * mqtt_drain_downlinks(cb) 查缓存 → 逐条读出回调 → 再查，直到读空。直接接收模式下什么都不做，返回 0
 * mqtt_unsubscribe()       退订（围栏内容拉完就退，0.6.2 在线待命时必须） */
bool mqtt_recv_is_buffered(void);
int  mqtt_drain_downlinks(mqtt_recv_cb_t cb);
bool mqtt_unsubscribe(const char *const topics[], int n_topics);
bool mqtt_conn_alive(void);              /* 0.6.2：AT+QMTCONN? 看连接还在不在 */
uint32_t mqtt_ri_at_last_drain(void);    /* 0.6.2：最后一次查缓存之前的 RI 计数 */
/* 发一条查询类 AT，整段回复拷进 out（到 OK / ERROR 为止），返回字节数（STIM_TEST 健康检查用） */
int  mqtt_at_query(const char *cmd, char *out, int out_sz, uint32_t timeout_ms);

// 在唤醒模组之前采一次空载电池电压，供本轮上报使用
void battery_snapshot_idle(void);

// RTC 内存里的跨深睡计数器（实现在 main.c）
uint32_t app_get_boot_count(void);
void app_note_fix_ok(void);
void app_note_publish_ok(void);

// 手动上报：不管有没有 GNSS 定位都发一条当前 payload。
// 立即返回，实际工作在独立的一次性任务里完成。
void mqtt_manual_publish_request(void);

/* 模组调试保持模式：开机之后 ESP32 不再碰模组，交给 USB 侧调试。
 * 只能靠复位退出。 */
void mqtt_modem_debug_hold(void);
bool modem_debug_hold_active(void);

// 业务功能函数
bool publish_gps_payload(void);
bool publish_battery_payload(void);
void modem_power_cycle(void);
/* QPOWD 正常关机 + 断 3.8V 轨（GNSS 诊断前段要让 EG800 彻底安静） */
void modem_power_down_full(void);

// GPS+MQTT周期任务
void gps_mqtt_cycle_task(void* pv);

// MQTT初始化
void mqtt_init(void);

// 获取MQTT状态
mqtt_state_t get_mqtt_state(void);
void set_mqtt_state(mqtt_state_t state);

#endif // MQTT_MODULE_H