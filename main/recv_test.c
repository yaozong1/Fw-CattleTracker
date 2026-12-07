/* MQTT 缓存接收测试固件（RECV_TEST = 1）—— 见 RECV_TEST.md
 *
 * 目的：在 EG800K 上验证 MQTT「缓存接收模式」（AT+QMTCFG="recv/mode",0,1,...），
 * 为以后「4G 在线待命 + MCU 睡眠」做准备。和功耗测试固件（POWER_TEST）完全分开。
 *
 * 启动：开机 → 注网 → 设缓存模式 → 连 MQTT → 订阅和正式固件相同的 6 个下行 topic，
 *       然后进状态 1。单击 IO0 在三个状态之间循环切换（1→2→3→1）。进入状态时 CONN_LED 闪 N 下 = 状态 N。
 *
 *   1  MCU 醒着、模组不睡：把模组吐出来的所有原始内容都打出来（看通知格式），
 *      每 10 s 查一次缓存（AT+QMTRECV?）并把有内容的位置逐条读出来
 *   2  MCU light sleep + 模组睡眠（QSCLK=1 + DTR 高）：每 30 s 醒一次，
 *      先把睡觉期间串口里残留的东西打出来，再拉低 DTR 叫醒模组、查缓存、逐条读、再让它睡
 *   3  同状态 2，但**不定时醒**：唤醒源 = 模组 RI（IO39）+ IO0，最长 10 min 兜底醒一次。
 *      验证「来消息 → 模组拉 RI → MCU 立刻醒来读」。醒来打印唤醒原因和睡了多久。
 *
 * 另外全程用中断数 RI 的下降沿（状态 1 里看到通知时 RI 计数应同步 +1，用来先确认 RI 硬件通）。
 *
 * 读到的下行**只打印，不应用**（不改配置 / 刺激 / 围栏）。FleetManager 上会一直显示 pending，
 * 换回正式固件联网时会再收到 retained 消息并应用。 */
#include "recv_test.h"
#include "hardware_config.h"
#include "mqtt_config.h"
#include "mqtt_module.h"
#include "gpio_module.h"
#include "motion_sensor.h"
#include "battery_module.h"
#include "device_id.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "esp_rom_gpio.h"
#include "esp_attr.h"

static const char *TAG = "RTEST";

#define RT_AWAKE_POLL_S   10
#define RT_SLEEP_POLL_S   30
#define RT_RAW_BUF        2048
#define RT_RI_MAX_S       600      /* 状态 3 兜底：最长睡 10 min */
#define RT_N_STATES       3

static volatile int  s_clicks;
static volatile bool s_btn_pause;
static int  s_state;             /* 0 = 状态 1，1 = 状态 2，2 = 状态 3 */
static int  s_total_read;        /* 本状态累计读出的消息条数 */
static int  s_n_notify;          /* 本状态累计看到的 +QMTRECV 通知条数 */
static bool s_buf_mode_ok;
static char s_raw[RT_RAW_BUF];
static volatile int s_ri_edges;  /* RI 下降沿计数（中断里加） */

/* ---------------- RI（IO39） ----------------
 * IO39 上电默认是 JTAG MTCK，要先切成 GPIO（CLAUDE.md 5.7）。RI 经电平转换进来，空闲为高，
 * 模组每吐一条 URC 拉低一个脉冲（默认约 120 ms）。不开内部上下拉。 */
static void IRAM_ATTR ri_isr(void *arg)
{
    (void)arg;
    s_ri_edges++;
}

static void ri_init(void)
{
    esp_rom_gpio_pad_select_gpio(MODEM_RI_PIN);
    gpio_set_direction(MODEM_RI_PIN, GPIO_MODE_INPUT);
    gpio_set_pull_mode(MODEM_RI_PIN, GPIO_FLOATING);
    gpio_set_intr_type(MODEM_RI_PIN, GPIO_INTR_NEGEDGE);
    esp_err_t e = gpio_install_isr_service(0);
    if (e != ESP_OK && e != ESP_ERR_INVALID_STATE) ESP_LOGE(TAG, "gpio_install_isr_service 失败 %d", e);
    gpio_isr_handler_add(MODEM_RI_PIN, ri_isr, NULL);
    gpio_intr_enable(MODEM_RI_PIN);
    ESP_LOGW(TAG, "RI（IO39）已切成 GPIO，当前电平 %d（空闲应为 1）", gpio_get_level(MODEM_RI_PIN));
}

/* ---------------- 小工具 ---------------- */
static void blink(int n)
{
    for (int i = 0; i < n; ++i) {
        gpio_set_level(LED_CONN_PIN, 1);
        vTaskDelay(pdMS_TO_TICKS(200));
        gpio_set_level(LED_CONN_PIN, 0);
        vTaskDelay(pdMS_TO_TICKS(300));
    }
}

static void button_task(void *pv)
{
    (void)pv;
    gpio_set_direction(BUTTON_PIN, GPIO_MODE_INPUT);
    gpio_set_pull_mode(BUTTON_PIN, GPIO_PULLUP_ONLY);
    int low_ms = 0;
    while (1) {
        if (s_btn_pause) { low_ms = 0; vTaskDelay(pdMS_TO_TICKS(20)); continue; }
        if (gpio_get_level(BUTTON_PIN) == 0) low_ms += 20;
        else { if (low_ms >= 40) s_clicks++; low_ms = 0; }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/* DTR = IO40，上电默认是 JTAG MTDO，要先切成 GPIO（CLAUDE.md 5.7） */
static void dtr_set(int lvl)
{
    static bool s_pad_ok;
    if (!s_pad_ok) {
        esp_rom_gpio_pad_select_gpio(MODEM_DTR_PIN);
        gpio_set_pull_mode(MODEM_DTR_PIN, GPIO_FLOATING);
        s_pad_ok = true;
    }
    gpio_set_level(MODEM_DTR_PIN, lvl);
    gpio_set_direction(MODEM_DTR_PIN, GPIO_MODE_INPUT_OUTPUT);
    gpio_set_level(MODEM_DTR_PIN, lvl);
}

/* 把串口里已经有的、以及 wait_ms 内陆续到的东西全收进 s_raw，返回长度 */
static int raw_collect(int wait_ms)
{
    int len = 0;
    s_raw[0] = '\0';
    int64_t t_end = esp_timer_get_time() + (int64_t)wait_ms * 1000;
    do {
        size_t avail = 0;
        uart_get_buffered_data_len(UART_EG800_NUM, &avail);
        if (avail > 0 && len < RT_RAW_BUF - 1) {
            int n = (int)avail;
            if (n > RT_RAW_BUF - 1 - len) n = RT_RAW_BUF - 1 - len;
            int r = uart_read_bytes(UART_EG800_NUM, (uint8_t *)s_raw + len, n, 0);
            if (r > 0) { len += r; s_raw[len] = '\0'; }
        } else {
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    } while (esp_timer_get_time() < t_end);
    return len;
}

/* 原样打印（\r\n 换成 ⏎，一行一行打，太长的截断提示） */
static void raw_print(const char *title, int len)
{
    if (len <= 0) { ESP_LOGI(TAG, "%s：（空）", title); return; }
    ESP_LOGW(TAG, "%s（%d B）：", title, len);
    char line[200];
    int k = 0;
    for (int i = 0; i < len; ++i) {
        char c = s_raw[i];
        if (c == '\r') continue;
        if (c == '\n' || k >= (int)sizeof(line) - 1) {
            line[k] = '\0';
            if (k) ESP_LOGI(TAG, "  | %s", line);
            k = 0;
            if (c != '\n') line[k++] = c;
            continue;
        }
        line[k++] = (c >= 0x20 && c < 0x7f) ? c : '.';
    }
    if (k) { line[k] = '\0'; ESP_LOGI(TAG, "  | %s", line); }
}

static int count_notify(int len)
{
    int n = 0;
    for (const char *p = s_raw; p && p < s_raw + len && (p = strstr(p, "+QMTRECV:")) != NULL; ++p) n++;
    return n;
}

/* 发一条 AT 并收 wait_ms 的原始回复 */
static int at_raw(const char *cmd, int wait_ms)
{
    uart_write_bytes(UART_EG800_NUM, cmd, strlen(cmd));
    uart_write_bytes(UART_EG800_NUM, "\r\n", 2);
    if (strncmp(cmd, "AT+QMTCONN=", 11) == 0) ESP_LOGI("UART1", "Sent: AT+QMTCONN=…（用户名密码不打印）");
    else ESP_LOGI("UART1", "Sent: %s", cmd);
    return raw_collect(wait_ms);
}

/* ---------------- 连接（缓存模式） ---------------- */
static bool rt_connect(void)
{
    ESP_LOGW(TAG, "4G：开机 + 注网……");
    if (!modem_is_powered()) modem_power_cycle();
    if (!mqtt_init_network()) { ESP_LOGE(TAG, "注网失败"); return false; }

    /* 清掉可能残留的会话 */
    at_raw("AT+QMTDISC=0", 500);
    at_raw("AT+QMTCLOSE=0", 500);

    char cmd[192];
    int n;
    n = at_raw("AT+QMTCFG=\"version\",0,4", 1000);
    snprintf(cmd, sizeof(cmd), "AT+QMTCFG=\"keepalive\",0,%d", MQTT_KEEPALIVE);
    n = at_raw(cmd, 1000);

    /* 关键：缓存模式。先试带长度（1,1），不行再试不带长度（1） */
    n = at_raw("AT+QMTCFG=\"recv/mode\",0,1,1", 1000);
    raw_print("设缓存模式 AT+QMTCFG=\"recv/mode\",0,1,1", n);
    s_buf_mode_ok = strstr(s_raw, "OK") != NULL;
    if (!s_buf_mode_ok) {
        n = at_raw("AT+QMTCFG=\"recv/mode\",0,1", 1000);
        raw_print("再试 AT+QMTCFG=\"recv/mode\",0,1", n);
        s_buf_mode_ok = strstr(s_raw, "OK") != NULL;
    }
    n = at_raw("AT+QMTCFG=\"recv/mode\",0", 1000);
    raw_print("读回 recv/mode 设置", n);
    if (!s_buf_mode_ok) {
        ESP_LOGE(TAG, "******** 模组不接受缓存模式（recv/mode 两种写法都没回 OK）：这个测试到此为止 ********");
        return false;
    }
    ESP_LOGW(TAG, "******** 缓存模式设置成功 ********");

    snprintf(cmd, sizeof(cmd), "AT+QMTOPEN=0,\"%s\",%d", MQTT_BROKER_HOST, MQTT_BROKER_PORT);
    n = at_raw(cmd, 8000);
    if (!strstr(s_raw, "+QMTOPEN: 0,0")) { raw_print("QMTOPEN 失败", n); return false; }

    snprintf(cmd, sizeof(cmd), "AT+QMTCONN=0,\"%s\",\"%s\",\"%s\"", devid_get(), MQTT_USERNAME, MQTT_PASSWORD);
    n = at_raw(cmd, 8000);
    if (!strstr(s_raw, "+QMTCONN: 0,0,0")) { raw_print("QMTCONN 失败", n); return false; }
    ESP_LOGW(TAG, "4G：已连上 MQTT（客户端 %s，缓存接收）", devid_get());
    return true;
}

/* 订阅和正式固件同样的 6 个下行 topic（EG800 一条最多 4 个，分两批），
 * 订阅后 retained 会马上推过来 —— 缓存模式下应该只看到通知，内容存在模组里 */
static void rt_subscribe(void)
{
    const char *id = devid_get();
    char t[6][64];
    snprintf(t[0], 64, "ct/v1/%s/config", id);
    snprintf(t[1], 64, "ct/v1/%s/stim", id);
    snprintf(t[2], 64, "ct/v1/all/stim");
    snprintf(t[3], 64, "ct/v1/%s/diag", id);
    snprintf(t[4], 64, "ct/v1/%s/fence_ver", id);
    snprintf(t[5], 64, "ct/v1/all/fence_ver");
    char cmd[384];
    int total_notify = 0;
    for (int start = 0, sid = 1; start < 6; start += MQTT_SUB_MAX_PER_CMD, ++sid) {
        int end = start + MQTT_SUB_MAX_PER_CMD;
        if (end > 6) end = 6;
        int k = snprintf(cmd, sizeof(cmd), "AT+QMTSUB=0,%d", sid);
        for (int i = start; i < end; ++i) k += snprintf(cmd + k, sizeof(cmd) - k, ",\"%s\",1", t[i]);
        int n = at_raw(cmd, 4000);
        char title[48];
        snprintf(title, sizeof(title), "订阅第 %d 批的原始输出", sid);
        raw_print(title, n);
        total_notify += count_notify(n);
    }
    int n = raw_collect(3000);
    raw_print("订阅后 3 s 内又收到的", n);
    total_notify += count_notify(n);
    s_n_notify += total_notify;
    ESP_LOGW(TAG, "订阅 6 个 topic：一共看到 %d 条 +QMTRECV（缓存模式下应是「通知」，不带内容）", total_notify);
}

/* 查一次缓存状态，填 slots[]，返回位置数（解析失败返回 -1） */
static int rt_query_slots(int slots[16], const char *title)
{
    int n = at_raw("AT+QMTRECV?", 800);
    raw_print(title, n);
    /* 预期：+QMTRECV: 0,<s0>,<s1>,...  每个 s 是 0/1（回复后面可能还跟着新到的通知，只看第一行） */
    char *p = strstr(s_raw, "+QMTRECV: ");
    if (!p) return -1;
    s_n_notify += count_notify(n) - 1;     /* 第一行是查询回复本身，其余是夹在后面的新通知 */
    char line[96];
    int li = 0;
    for (char *c = p + 10; *c && *c != '\r' && *c != '\n' && li < (int)sizeof(line) - 1; ++c) line[li++] = *c;
    line[li] = '\0';
    int ns = 0;
    char *save = NULL;
    char *tok = strtok_r(line, ",", &save);              /* 第一个是 client_idx，跳过 */
    while ((tok = strtok_r(NULL, ",", &save)) != NULL && ns < 16) slots[ns++] = atoi(tok);
    return ns;
}

static int s_ri_at_last_query;   /* 最后一次查缓存之前的 RI 计数：睡前比较用 */

/* 查缓存 → 读出有内容的位置 → 再查 → 还有就接着读，直到读空（最多 8 轮）。返回读出的条数 */
static int rt_drain(const char *why)
{
    int read = 0, rounds = 0;
    int slots[16];
    while (1) {
        s_ri_at_last_query = s_ri_edges;
        int ns = rt_query_slots(slots, rounds == 0 ? "缓存状态 AT+QMTRECV?" : "读完一轮后再查缓存状态");
        if (ns < 0) { ESP_LOGW(TAG, "%s：没解析到缓存状态（格式和预期不同，看上面原始输出）", why); break; }
        int filled = 0;
        for (int i = 0; i < ns; ++i) filled += slots[i] ? 1 : 0;
        if (rounds == 0 || filled) ESP_LOGW(TAG, "%s：第 %d 轮查缓存，一共 %d 个位置，有内容的 %d 个", why, rounds + 1, ns, filled);
        if (!filled) break;
        if (++rounds > 8) { ESP_LOGE(TAG, "%s：读了 8 轮还没读空，先停（看日志）", why); break; }
        if (filled == ns) ESP_LOGW(TAG, "%s：%d 个位置全满 —— 可能已经溢出（正式固件这里要重新订阅）", why, ns);
        for (int i = 0; i < ns; ++i) {
            if (!slots[i]) continue;
            char cmd[32];
            snprintf(cmd, sizeof(cmd), "AT+QMTRECV=0,%d", i);
            int n = at_raw(cmd, 1000);
            char title[40];
            snprintf(title, sizeof(title), "读位置 %d", i);
            raw_print(title, n);
            if (strstr(s_raw, "+QMTRECV:")) read++;
        }
    }
    s_total_read += read;
    ESP_LOGW(TAG, "%s：本次读出 %d 条（%d 轮），本状态累计读出 %d 条、看到通知 %d 条、RI 下降沿 %d 次",
             why, read, rounds, s_total_read, s_n_notify, s_ri_edges);
    return read;
}

/* ---------------- light sleep ---------------- */
static void keep_pins_in_light_sleep(void)
{
    const int pins[] = { MODEM_EN_PIN, MODEM_RESET_PIN, QT_POWER_PIN, MODEM_DTR_PIN, MODEM_UART_TX_PIN,
                         GNSS_EN_PIN, GNSS_RST_PIN, GNSS_UART_TX, LED_CONN_PIN, LED_ESP_PIN,
                         FENCE_CHARGE_EN_PIN, FENCE_TRIG_PIN, FENCE_12V_EN_PIN, FENCE_5V_ISO_EN_PIN,
                         BUTTON_PIN, MODEM_RI_PIN };
    for (size_t k = 0; k < sizeof(pins) / sizeof(pins[0]); ++k) gpio_sleep_sel_dis(pins[k]);
    gpio_set_pull_mode(BUTTON_PIN, GPIO_PULLUP_ONLY);
}

/* 睡到 until_us；IO0 按下提前醒并记一次单击。use_ri = 同时用 RI 低电平唤醒。
 * 返回唤醒原因：0 没睡 / 1 定时 / 2 RI / 3 按键 / 4 GPIO 但醒来时两个脚都已回高（多半是 RI 短脉冲） */
static int light_sleep_until(int64_t until_us, bool use_ri)
{
    int64_t left = until_us - esp_timer_get_time();
    if (left < 1000 || gpio_get_level(BUTTON_PIN) == 0) return 0;
    if (use_ri && gpio_get_level(MODEM_RI_PIN) == 0) {
        for (int i = 0; i < 50 && gpio_get_level(MODEM_RI_PIN) == 0; ++i) vTaskDelay(pdMS_TO_TICKS(20));
        if (gpio_get_level(MODEM_RI_PIN) == 0) {
            ESP_LOGW(TAG, "RI 一直是低（1 s 以上），这次不用 RI 唤醒（否则会马上醒）");
            use_ri = false;
        }
    }
    s_btn_pause = true;
    uart_wait_tx_idle_polling(CONFIG_ESP_CONSOLE_UART_NUM);
    esp_sleep_enable_timer_wakeup((uint64_t)left);
    gpio_wakeup_enable(BUTTON_PIN, GPIO_INTR_LOW_LEVEL);
    if (use_ri) {
        gpio_intr_disable(MODEM_RI_PIN);
        gpio_wakeup_enable(MODEM_RI_PIN, GPIO_INTR_LOW_LEVEL);
    }
    esp_sleep_enable_gpio_wakeup();
    esp_light_sleep_start();
    /* 先读电平，再做别的（RI 脉冲只有约 120 ms） */
    int btn_lvl = gpio_get_level(BUTTON_PIN);
    int ri_lvl  = gpio_get_level(MODEM_RI_PIN);
    gpio_wakeup_disable(BUTTON_PIN);
    if (use_ri) {
        gpio_wakeup_disable(MODEM_RI_PIN);
        gpio_set_intr_type(MODEM_RI_PIN, GPIO_INTR_NEGEDGE);
        gpio_intr_enable(MODEM_RI_PIN);
    }
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_GPIO);
    int why = 1;
    if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_GPIO) {
        why = (btn_lvl == 0) ? 3 : (ri_lvl == 0) ? 2 : 4;
        if (why == 2 || why == 4) s_ri_edges++;   /* 睡着时中断关着，补记一次 */
    }
    if (why == 3) {
        int low = 0;
        while (gpio_get_level(BUTTON_PIN) == 0 && low < 40) { esp_rom_delay_us(1000); low++; }
        if (low >= 40) {
            while (gpio_get_level(BUTTON_PIN) == 0) vTaskDelay(pdMS_TO_TICKS(20));
            s_clicks++;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    s_btn_pause = false;
    return why;
}

/* ---------------- 主循环 ---------------- */
static void modem_sleep(bool on)
{
    if (on) {
        dtr_set(0);
        vTaskDelay(pdMS_TO_TICKS(50));
        int n = at_raw("AT+QSCLK=1", 500);
        dtr_set(1);
        vTaskDelay(pdMS_TO_TICKS(20));
        ESP_LOGW(TAG, "模组睡眠：AT+QSCLK=1 %s，DTR 读回 %d", (n && strstr(s_raw, "OK")) ? "OK" : "没回 OK",
                 gpio_get_level(MODEM_DTR_PIN));
    } else {
        dtr_set(0);
        vTaskDelay(pdMS_TO_TICKS(100));
        int n = at_raw("AT+QSCLK=0", 500);
        ESP_LOGW(TAG, "模组不睡：DTR 拉低，AT+QSCLK=0 %s", (n && strstr(s_raw, "OK")) ? "OK" : "没回 OK");
    }
}

static void enter_state(int st)
{
    s_state = st;
    s_total_read = 0;
    s_n_notify = 0;
    s_ri_edges = 0;
    ESP_LOGW(TAG, "==================================================");
    if (st == 0) {
        ESP_LOGW(TAG, " 状态 1/3：MCU 醒着、模组不睡 · 模组吐出的原始内容实时打印 · 每 %d s 查一次缓存", RT_AWAKE_POLL_S);
        ESP_LOGW(TAG, "   测法：下发一次，看到 +QMTRECV 通知时「RI 下降沿」计数应同步 +1（确认 RI 硬件通）");
    } else if (st == 1) {
        ESP_LOGW(TAG, " 状态 2/3：MCU light sleep + 模组睡眠 · 每 %d s 醒来查一次缓存", RT_SLEEP_POLL_S);
        ESP_LOGW(TAG, "   测法：在两次醒来之间（30 s 内）从 FleetManager 连续下发几次，最好 6 次以上，看醒来后读到几条");
    } else {
        ESP_LOGW(TAG, " 状态 3/3：MCU light sleep + 模组睡眠 · 只靠 RI 唤醒（最长 %d s 兜底醒一次）", RT_RI_MAX_S);
        ESP_LOGW(TAG, "   测法：串口安静下来后下发一次，看是不是 1~2 s 内醒来、原因是 RI、读到这条");
    }
    ESP_LOGW(TAG, "   RI（IO39）当前电平 %d", gpio_get_level(MODEM_RI_PIN));
    ESP_LOGW(TAG, "==================================================");
    blink(st + 1);
    modem_sleep(st != 0);
}

static void rt_task(void *pv)
{
    (void)pv;
    keep_pins_in_light_sleep();
    dtr_set(0);
    bool ok = false;
    for (int a = 1; a <= 3 && !ok; ++a) {
        ok = rt_connect();
        if (!ok && s_buf_mode_ok) { modem_power_down_full(); vTaskDelay(pdMS_TO_TICKS(3000)); }
        if (!ok && !s_buf_mode_ok && modem_is_powered()) break;      /* 不支持缓存：不用重试 */
    }
    if (!ok) {
        ESP_LOGE(TAG, "连不上 / 不支持缓存模式，测试停在这里（把上面的日志发出来）");
        while (1) vTaskDelay(pdMS_TO_TICKS(1000));
    }
    ri_init();
    {
        int n = at_raw("AT+QCFG=\"urc/ri/other\"", 800);
        raw_print("RI 对普通 URC 的设置 AT+QCFG=\"urc/ri/other\"（不支持会回 ERROR，没关系）", n);
    }
    rt_subscribe();
    rt_drain("订阅之后");
    ESP_LOGW(TAG, "订阅期间 RI 下降沿 %d 次（每条 retained 通知应拉一次）", s_ri_edges);

    enter_state(0);
    int64_t t_poll = esp_timer_get_time();
    while (1) {
        if (s_clicks > 0) {
            s_clicks = 0;
            ESP_LOGW(TAG, "离开状态 %d：累计读出 %d 条、看到通知 %d 条、RI 下降沿 %d 次",
                     s_state + 1, s_total_read, s_n_notify, s_ri_edges);
            enter_state((s_state + 1) % RT_N_STATES);
            s_clicks = 0;
            t_poll = esp_timer_get_time();
        }
        int64_t now = esp_timer_get_time();
        if (s_state == 0) {
            /* 醒着：实时看模组主动吐的东西（缓存模式下应该是「+QMTRECV: 0,<id>」通知） */
            int n = raw_collect(200);
            if (n > 0) {
                int k = count_notify(n);
                s_n_notify += k;
                raw_print("模组主动输出", n);
                ESP_LOGW(TAG, "  → 本状态累计：通知 %d 条，RI 下降沿 %d 次", s_n_notify, s_ri_edges);
            }
            if (now - t_poll >= RT_AWAKE_POLL_S * 1000000LL) {
                t_poll = now;
                rt_drain("定时查缓存");
            }
        } else {
            bool ri_mode = (s_state == 2);
            int64_t t_sleep = esp_timer_get_time();
            int why;
            if (ri_mode && s_ri_edges != s_ri_at_last_query) {
                /* 最后一次查缓存之后 RI 又拉过（醒着时到的消息，RI 已回高，睡下去不会被它叫醒） */
                ESP_LOGW(TAG, "睡前检查：最后一次查缓存后 RI 又拉了 %d 次 → 先不睡，再读一遍",
                         s_ri_edges - s_ri_at_last_query);
                why = 5;
            } else {
                int64_t until = ri_mode ? t_sleep + RT_RI_MAX_S * 1000000LL : t_poll + RT_SLEEP_POLL_S * 1000000LL;
                why = light_sleep_until(until, ri_mode);
            }
            if (s_clicks) continue;
            t_poll = esp_timer_get_time();
            if (ri_mode) {
                static const char *const names[] = { "没睡（按键按着/时间到）", "兜底定时", "RI", "按键",
                                                     "GPIO（醒来时已回高，多半是 RI 短脉冲）", "睡前检查（没睡）" };
                ESP_LOGW(TAG, "醒来：原因 = %s，睡了 %.1f s，RI 下降沿累计 %d 次（日志时间戳在 light sleep 里不走，以这个为准）",
                         names[why], (double)(t_poll - t_sleep) / 1e6, s_ri_edges);
            }
            /* 睡觉期间串口来的东西：MCU 睡着时 UART 不工作，这里大概率是空或者半截 */
            int n = raw_collect(50);
            int k = count_notify(n);
            s_n_notify += k;
            raw_print("醒来时串口里残留的（睡着期间模组吐的通知多半收不到）", n);
            dtr_set(0);                                /* 叫醒模组 */
            vTaskDelay(pdMS_TO_TICKS(100));
            n = raw_collect(300);
            if (n > 0) { s_n_notify += count_notify(n); raw_print("拉低 DTR 后模组吐的", n); }
            rt_drain("醒来查缓存");
            n = at_raw("AT+QMTCONN?", 500);
            ESP_LOGI(TAG, "MQTT 连接：%s", strstr(s_raw, "+QMTCONN: 0,3") ? "还在" : "不在了（看原始输出）");
            if (!strstr(s_raw, "+QMTCONN: 0,3")) raw_print("AT+QMTCONN?", n);
            dtr_set(1);                                /* 让模组接着睡 */
        }
    }
}

void recv_test_start(void)
{
    ESP_LOGW(TAG, "******** MQTT 缓存接收测试固件（RECV_TEST=1）：单击 IO0 在三个状态间循环切换 ********");
    gpio_set_level(LED_CONN_PIN, 0);
    gpio_set_direction(LED_CONN_PIN, GPIO_MODE_OUTPUT);
    battery_init();
    if (motion_sensor_init()) motion_sensor_power_down();
    /* GNSS 不管（这个测试不测电流）；只开 4G 的串口 */
    mqtt_init();
    xTaskCreate(button_task, "rt_btn", 2048, NULL, 6, NULL);
    xTaskCreate(rt_task, "rt_main", 8192, NULL, 7, NULL);
}
