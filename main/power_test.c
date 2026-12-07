/* 功耗测试固件（POWER_TEST = 1）—— 见 POWER_TEST.md
 *
 * 单击 IO0 → 下一个状态（11 之后回到 1）。进入状态时 CONN_LED 闪 N 下 = 第 N 个状态。
 * 每 10 s 在 UART0 打一行：状态、已持续多久、电池电压；GNSS 开着时带卫星数 / HDOP / 位置。
 * （12-07 重新排序：睡眠相关的放前面）
 *
 *   1  GNSS Backup  · 4G 断电                · MCU light sleep   睡眠基准
 *   2  GNSS Backup  · 4G 连着，允许模组睡眠  · MCU 醒着          模组驻网 + 睡眠（AT+QSCLK=1 + DTR 高）
 *   3  GNSS Backup  · 4G 连着，允许模组睡眠  · MCU light sleep   「全睡，只有模组驻网」
 *   4  GNSS Backup  · 4G 飞行模式（CFUN=4），允许模组睡眠 · MCU light sleep
 *                     诊断：关掉射频后模组能不能睡。能 → 睡眠机制正常，是网络让它醒着；不能 → DTR / 命令的问题
 *   5  GNSS Backup  · 4G 断电                      MCU 醒着基准
 *   6  GNSS 定位    · 4G 断电                      GNSS 跟踪电流
 *   7  GNSS Backup  · 4G 连着 MQTT，不发数据        模组待机电流
 *   8  GNSS 定位    · 4G 连着 MQTT，不发数据        两个一起
 *   9  GNSS 定位    · 4G 连着，每 10 s 发一条       连续上报的平均电流
 *  10  GNSS 定位    · 4G 断电，统计定位散布         和 11 对比：4G 对定位的干扰
 *  11  GNSS 定位    · 4G 连着，每 10 s 发一条，统计定位散布
 *  2、3 每分钟把模组叫醒查一次 MQTT 连接还在不在（AT+QMTCONN?）。
 *
 * 不进深睡、不跑 gps_mqtt_cycle_task、不收下行。发布的 topic 是 ct/v1/<id>/ptest，
 * FleetManager 不订阅它，不会污染上报记录。 */
#include "power_test.h"
#include "hardware_config.h"
#include "gpio_module.h"
#include "gnss_module.h"
#include "mqtt_module.h"
#include "battery_module.h"
#include "motion_sensor.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "esp_rom_gpio.h"

static const char *TAG = "PTEST";

#define PT_N_STATES     11
#define PT_TICK_S       10        /* 打印 / 发布间隔 */
#define PT_MAX_PTS      1200      /* 定位散布统计：最多存 20 min 的 1 Hz 点 */
#define PT_PUB_BYTES    300       /* 每条发布的大小（约等于一条 telemetry） */

typedef struct {
    bool        gnss_on;
    int         modem;            /* 0 断电 / 1 连着不发 / 2 连着每 10 s 发一条 / 3 连着，允许模组睡眠 / 4 飞行模式，允许睡眠 */
    bool        stats;            /* 统计定位散布 */
    bool        mcu_sleep;        /* MCU light sleep（每 10 s 醒一次打日志，IO0 按下也会醒） */
    const char *what;
} pt_state_t;

static const pt_state_t S[PT_N_STATES] = {
    { false, 0, false, true,  "GNSS Backup · 4G 断电 · MCU light sleep（睡眠基准）" },
    { false, 3, false, false, "GNSS Backup · 4G 连着，允许模组睡眠（QSCLK=1 + DTR 高）· MCU 醒着" },
    { false, 3, false, true,  "GNSS Backup · 4G 连着，允许模组睡眠 · MCU light sleep（全睡，只有模组驻网）" },
    { false, 4, false, true,  "GNSS Backup · 4G 飞行模式（CFUN=4），允许模组睡眠 · MCU light sleep（诊断）" },
    { false, 0, false, false, "GNSS Backup · 4G 断电（MCU 醒着基准）" },
    { true,  0, false, false, "GNSS 定位 · 4G 断电" },
    { false, 1, false, false, "GNSS Backup · 4G 连着 MQTT，不发数据" },
    { true,  1, false, false, "GNSS 定位 · 4G 连着 MQTT，不发数据" },
    { true,  2, false, false, "GNSS 定位 · 4G 连着，每 10 s 发一条" },
    { true,  0, true,  false, "GNSS 定位 · 4G 断电 · 统计定位散布" },
    { true,  2, true,  false, "GNSS 定位 · 4G 连着每 10 s 发一条 · 统计定位散布" },
};

static volatile int s_clicks;           /* 按键任务累加，主循环取走 */
static volatile bool s_btn_pause;       /* light sleep 前后由主循环自己处理按键，按键任务暂停计数 */
static bool s_modem_sleep;              /* 模组允许睡眠（QSCLK=1 + DTR 高） */
static bool s_airplane;                 /* 模组在飞行模式（CFUN=4） */
static bool s_gnss_on  = true;          /* 上电后 GNSS 是开着的 */
static bool s_modem_up = false;         /* 已连上 MQTT */

/* ---------------- 按键：单击 ---------------- */
static void button_task(void *pv)
{
    (void)pv;
    gpio_set_direction(BUTTON_PIN, GPIO_MODE_INPUT);
    gpio_set_pull_mode(BUTTON_PIN, GPIO_PULLUP_ONLY);
    int low_ms = 0;
    while (1) {
        if (s_btn_pause) { low_ms = 0; vTaskDelay(pdMS_TO_TICKS(20)); continue; }
        if (gpio_get_level(BUTTON_PIN) == 0) {
            low_ms += 20;
        } else {
            if (low_ms >= 40) s_clicks++;
            low_ms = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

static void blink(int n)
{
    for (int i = 0; i < n; ++i) {
        gpio_set_level(LED_CONN_PIN, 1);
        vTaskDelay(pdMS_TO_TICKS(200));
        gpio_set_level(LED_CONN_PIN, 0);
        vTaskDelay(pdMS_TO_TICKS(300));
    }
}

/* ---------------- GNSS ---------------- */
static void gnss_set(bool on)
{
    if (on == s_gnss_on) return;
    if (on) {
        ESP_LOGW(TAG, "GNSS：从 Backup 唤醒（RESET 脉冲）");
        gnss_enable(true);
        gnss_reset_release();
        gnss_wake_from_standby2();
        gnss_reset_state_for_ttff();
    } else {
        ESP_LOGW(TAG, "GNSS：进 Backup");
        gnss_enter_standby2();
    }
    s_gnss_on = on;
}

/* ---------------- 4G ---------------- */
static bool modem_connect(void)
{
    for (int a = 1; a <= 3; ++a) {
        ESP_LOGW(TAG, "4G：开机 + 注网 + 连 MQTT（第 %d/3 次）……", a);
        if (!modem_is_powered()) modem_power_cycle();
        if (mqtt_init_network() && mqtt_connect_broker()) {
            /* mqtt_connect_broker() 自己不改 mqtt_state；不设的话下面判断「掉线」会一直成立，
             * 每 2 s 重连一次（12-07 第一版的 bug：状态 3/4/5/7 日志狂滚、电流 130~185 mA） */
            set_mqtt_state(MQTT_STATE_CONNECTED);
            ESP_LOGW(TAG, "4G：已连上 MQTT（keepalive 由模组自己发）。现在可以读电流了");
            s_modem_up = true;
            return true;
        }
        set_mqtt_state(MQTT_STATE_DISCONNECTED);
        ESP_LOGW(TAG, "4G：没连上，断电重来");
        modem_power_down_full();
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
    ESP_LOGE(TAG, "4G：连不上，这个状态的 4G 数据作废（单击切下一个状态）");
    s_modem_up = false;
    return false;
}

static void modem_off(void)
{
    if (modem_is_powered()) {
        ESP_LOGW(TAG, "4G：断开 MQTT + 关机断电");
        if (s_modem_up) mqtt_disconnect_broker();
        modem_power_down_full();
    }
    set_mqtt_state(MQTT_STATE_DISCONNECTED);
    s_modem_up = false;
    s_modem_sleep = false;
    s_airplane = false;
    gpio_set_level(MODEM_DTR_PIN, 0);
}

static void modem_publish(uint32_t n)
{
    char topic[64];
    snprintf(topic, sizeof(topic), "ct/v1/%s/ptest", device_get_id());
    char msg[PT_PUB_BYTES + 1];
    int k = snprintf(msg, sizeof(msg), "{\"n\":%lu,\"vbat\":%.2f,\"pad\":\"",
                     (unsigned long)n, (double)read_battery_voltage());
    while (k < PT_PUB_BYTES - 2) msg[k++] = 'x';
    msg[k++] = '"'; msg[k++] = '}'; msg[k] = '\0';
    bool ok = mqtt_publish_ex(topic, msg, 1, false);
    ESP_LOGI(TAG, "  发布第 %lu 条（%d B）%s", (unsigned long)n, k, ok ? "OK" : "失败 → 重连");
    if (!ok) { s_modem_up = false; set_mqtt_state(MQTT_STATE_DISCONNECTED); }
}

/* ---------------- 模组睡眠（AT+QSCLK=1，DTR 控制） ----------------
 * QSCLK=1：DTR 高 → 模组空闲时可以睡（寻呼间隙醒来），DTR 低 → 叫醒，可以收 AT。
 * DTR = IO40（经 TXB0108）。平时固件不动它。 */

/* IO40 上电默认是 JTAG 的 MTDO 功能（IO39~42 = MTCK/MTDO/MTDI/MTMS），只调 gpio_set_direction 不会把它切成
 * 普通 GPIO —— 12-07 第一版就是这样：写 1 读回 0，DTR 一直是低，模组根本不会睡（状态 2/3/4 都是 ~25 mA）。
 * 先 esp_rom_gpio_pad_select_gpio() 把引脚切到 GPIO 功能。 */
static void dtr_set(int lvl)
{
    static bool s_pad_ok;
    if (!s_pad_ok) {
        esp_rom_gpio_pad_select_gpio(MODEM_DTR_PIN);
        gpio_set_pull_mode(MODEM_DTR_PIN, GPIO_FLOATING);
        s_pad_ok = true;
    }
    gpio_set_level(MODEM_DTR_PIN, lvl);                           /* 先写电平再切方向 */
    gpio_set_direction(MODEM_DTR_PIN, GPIO_MODE_INPUT_OUTPUT);   /* 带输入，才能读回实际电平 */
    gpio_set_level(MODEM_DTR_PIN, lvl);
}

/* 发一条 AT，把回复压成一行打出来（诊断用） */
static void at_show(const char *cmd, const char *what)
{
    char r[160];
    send_at_command(cmd);
    int n = uart_read_response(r, sizeof(r), 1000);
    if (n <= 0) { ESP_LOGW(TAG, "  [%s] %s -> 无响应", what, cmd); return; }
    for (int k = 0; k < n; ++k) if (r[k] == '\r' || r[k] == '\n') r[k] = ' ';
    ESP_LOGW(TAG, "  [%s] %s -> %s", what, cmd, r);
}

static void modem_sleep_enable(bool on)
{
    if (on == s_modem_sleep) return;
    if (on) {
        dtr_set(0);
        vTaskDelay(pdMS_TO_TICKS(50));
        at_show("AT+QSCLK=?", "睡眠诊断：支持的取值");
        send_at_command("AT+QSCLK=1");
        bool ok = wait_for_ok(1000);
        at_show("AT+QSCLK?", "睡眠诊断：当前设置");
        dtr_set(1);
        vTaskDelay(pdMS_TO_TICKS(20));
        int rb = gpio_get_level(MODEM_DTR_PIN);
        ESP_LOGW(TAG, "4G：AT+QSCLK=1 %s，DTR（IO40）拉高，读回电平 = %d%s",
                 ok ? "OK" : "没回 OK（可能不支持，结果作废）", rb,
                 rb ? " → 模组空闲时自己睡" : " ← 读回是 0：DTR 没拉起来，这次睡眠结果作废");
    } else {
        dtr_set(0);                       /* 先叫醒 */
        vTaskDelay(pdMS_TO_TICKS(100));
        send_at_command("AT+QSCLK=0");
        bool ok = wait_for_ok(1000);
        ESP_LOGW(TAG, "4G：DTR 拉低、AT+QSCLK=0 %s → 模组不再睡", ok ? "OK" : "没回 OK");
    }
    s_modem_sleep = on;
}

/* 叫醒模组查一下 MQTT 连接还在不在（+QMTCONN: 0,3 = 已连接），查完再让它睡 */
static void modem_check_conn(void)
{
    dtr_set(0);
    vTaskDelay(pdMS_TO_TICKS(100));
    char resp[128];
    send_at_command("AT+QMTCONN?");
    int n = uart_read_response(resp, sizeof(resp), 1000);
    bool up = n > 0 && strstr(resp, "+QMTCONN: 0,3") != NULL;
    send_at_command("AT+CEREG?");
    char r2[96];
    int n2 = uart_read_response(r2, sizeof(r2), 1000);
    bool reg = n2 > 0 && (strstr(r2, ",1") || strstr(r2, ",5"));
    ESP_LOGW(TAG, "  检查：驻网 %s，MQTT 连接 %s", reg ? "在" : "不在", up ? "还在" : "断了");
    if (!up) { s_modem_up = false; set_mqtt_state(MQTT_STATE_DISCONNECTED); }
    if (s_modem_sleep) dtr_set(1);
}

/* ---------------- 定位散布 ---------------- */
static double s_la[PT_MAX_PTS], s_lo[PT_MAX_PTS];
static int    s_np;

static int cmp_d(const void *a, const void *b)
{
    double x = *(const double *)a, y = *(const double *)b;
    return x < y ? -1 : x > y;
}

static double dist_m(double la1, double lo1, double la2, double lo2)
{
    const double k = 111320.0;
    double dx = (lo2 - lo1) * k * cos(la1 * M_PI / 180.0);
    double dy = (la2 - la1) * k;
    return sqrt(dx * dx + dy * dy);
}

/* 以所有点的中位位置为中心，算每个点偏了多少：中位 / 95% / 最大 */
static void stats_print(const char *title)
{
    if (s_np < 5) {
        ESP_LOGW(TAG, "%s：合格点只有 %d 个，不够统计", title, s_np);
        return;
    }
    static double a[PT_MAX_PTS], b[PT_MAX_PTS], d[PT_MAX_PTS];
    memcpy(a, s_la, s_np * sizeof(double));
    memcpy(b, s_lo, s_np * sizeof(double));
    qsort(a, s_np, sizeof(double), cmp_d);
    qsort(b, s_np, sizeof(double), cmp_d);
    double mla = a[s_np / 2], mlo = b[s_np / 2];
    for (int i = 0; i < s_np; ++i) d[i] = dist_m(mla, mlo, s_la[i], s_lo[i]);
    qsort(d, s_np, sizeof(double), cmp_d);
    ESP_LOGW(TAG, "%s：%d 个点，离中位位置 中位 %.1f m / 95%% %.1f m / 最大 %.1f m（中位位置 %.6f, %.6f）",
             title, s_np, d[s_np / 2], d[(s_np * 95) / 100], d[s_np - 1], mla, mlo);
}

/* ---------------- 主循环 ---------------- */
static void enter_state(int i)
{
    const pt_state_t *st = &S[i];
    ESP_LOGW(TAG, "==================================================");
    ESP_LOGW(TAG, " 状态 %d/%d：%s", i + 1, PT_N_STATES, st->what);
    ESP_LOGW(TAG, "==================================================");
    blink(i + 1);
    /* 先关再开：先把不要的关掉，电流读数不被上一个状态拖着 */
    if (st->modem == 0) modem_off();
    else if ((st->modem < 3 || s_airplane) && s_modem_sleep) modem_sleep_enable(false);
    if (st->modem != 4 && s_airplane) {
        ESP_LOGW(TAG, "4G：退出飞行模式，重新注网 + 连 MQTT");
        s_airplane = false;
        s_modem_up = false;
        set_mqtt_state(MQTT_STATE_DISCONNECTED);
    }
    gnss_set(st->gnss_on);
    if (st->modem != 0 && st->modem != 4 && !s_modem_up) modem_connect();
    if (st->modem == 3 && s_modem_up) {
        modem_sleep_enable(true);
        ESP_LOGW(TAG, " 网络一般在最后一次收发后 10~20 s 才放掉连接，模组之后才睡：等半分钟再读电流");
    }
    if (st->modem == 4) {
        if (!modem_is_powered()) modem_power_cycle();
        dtr_set(0);                                  /* 叫醒才能收 AT */
        vTaskDelay(pdMS_TO_TICKS(100));
        if (s_modem_up) mqtt_disconnect_broker();
        s_modem_up = false;
        set_mqtt_state(MQTT_STATE_DISCONNECTED);
        send_at_command("AT+CFUN=4");
        bool ok = wait_for_ok(5000);
        ESP_LOGW(TAG, "4G：AT+CFUN=4（飞行模式，射频关）%s", ok ? "OK" : "没回 OK");
        s_airplane = true;
        s_modem_sleep = false;                       /* 强制重新设一遍 QSCLK=1 + DTR 高 */
        modem_sleep_enable(true);
        ESP_LOGW(TAG, " 射频关了，模组没有网络要处理：这里还降不下来，说明睡眠根本没生效（DTR / 命令的问题）");
    }
    if (st->mcu_sleep) ESP_LOGW(TAG, " MCU light sleep：每 10 s 醒来打一行日志，按 IO0 立刻醒（按一下 = 切到下一个状态）");
    s_np = 0;
    if (st->gnss_on) ESP_LOGW(TAG, " GNSS 刚开要 30 s ~ 1 min 才稳定，等日志里有卫星数再读电流");
    if (st->stats)   ESP_LOGW(TAG, " 散布统计：放在室外不动，至少跑 5 min 再单击切走（切走时打印结果）");
}

/* light sleep 期间输出脚保持原电平（不让 IDF 切到睡眠配置 / 隔离）：模组电源、DTR、GNSS 电源和复位、LED、围栏脚 */
static void keep_pins_in_light_sleep(void)
{
    const int pins[] = { MODEM_EN_PIN, MODEM_RESET_PIN, QT_POWER_PIN, MODEM_DTR_PIN, MODEM_UART_TX_PIN,
                         GNSS_EN_PIN, GNSS_RST_PIN, GNSS_UART_TX, LED_CONN_PIN, LED_ESP_PIN,
                         FENCE_CHARGE_EN_PIN, FENCE_TRIG_PIN, FENCE_12V_EN_PIN, FENCE_5V_ISO_EN_PIN,
                         BUTTON_PIN };
    for (size_t k = 0; k < sizeof(pins) / sizeof(pins[0]); ++k) gpio_sleep_sel_dis(pins[k]);
    /* IO0 睡眠时也要保持内部上拉：12-07 第一版没加，睡下去 IO0 浮空被当成「按下」，
     * 状态 8 只停了 0.2 s 就跳走，状态 9 连上后又被多出来的一次「单击」跳到 10 */
    gpio_set_pull_mode(BUTTON_PIN, GPIO_PULLUP_ONLY);
}

/* MCU light sleep 到 until_us（esp_timer 时间），IO0 按下提前醒并记一次单击 */
static void mcu_light_sleep_until(int64_t until_us)
{
    int64_t left = until_us - esp_timer_get_time();
    if (left < 1000) return;
    if (gpio_get_level(BUTTON_PIN) == 0) return;      /* 按着不放：不睡，交给按键任务 */
    s_btn_pause = true;
    uart_wait_tx_idle_polling(CONFIG_ESP_CONSOLE_UART_NUM);
    esp_sleep_enable_timer_wakeup((uint64_t)left);
    gpio_wakeup_enable(BUTTON_PIN, GPIO_INTR_LOW_LEVEL);
    esp_sleep_enable_gpio_wakeup();
    esp_light_sleep_start();
    gpio_wakeup_disable(BUTTON_PIN);
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_GPIO);
    if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_GPIO) {
        /* 真按下才算：醒来后还要连续 40 ms 是低电平 */
        int low = 0;
        while (gpio_get_level(BUTTON_PIN) == 0 && low < 40) { esp_rom_delay_us(1000); low++; }
        if (low >= 40) {
            while (gpio_get_level(BUTTON_PIN) == 0) vTaskDelay(pdMS_TO_TICKS(20));
            s_clicks++;
        } else {
            ESP_LOGW(TAG, "IO0 醒来但不是真按键（%d ms），忽略", low);
        }
        vTaskDelay(pdMS_TO_TICKS(100));                /* 松手抖动 */
    }
    s_btn_pause = false;
}

static void pt_task(void *pv)
{
    (void)pv;
    int cur = 0;
    keep_pins_in_light_sleep();
    enter_state(cur);
    /* 计时用 esp_timer（light sleep 期间也在走） */
    int64_t t_enter = esp_timer_get_time(), t_tick = t_enter, t_check = t_enter;
    uint32_t last_seq = 0, n_pub = 0;
    gnss_gga_epoch_t ep;

    while (1) {
        if (s_clicks > 0) {
            s_clicks = 0;
            if (S[cur].stats) {
                char t[64];
                snprintf(t, sizeof(t), "状态 %d（%s）定位散布", cur + 1, S[cur].modem == 0 ? "4G 断电" : "4G 发数据");
                stats_print(t);
            }
            if (S[cur].modem == 3) modem_check_conn();
            cur = (cur + 1) % PT_N_STATES;
            enter_state(cur);
            s_clicks = 0;                           /* 切换（连 4G 要十几秒）期间的按键不算 */
            t_enter = t_tick = t_check = esp_timer_get_time();
            n_pub = 0;
        }
        const pt_state_t *st = &S[cur];

        /* 定位点：每句新 GGA 看一次 */
        if (st->gnss_on && gnss_get_gga_epoch(&ep) && ep.seq != last_seq) {
            last_seq = ep.seq;
            if (st->stats && ep.has_pos && ep.fixq > 0 && ep.fixq != 6 && ep.sats >= CT_FIX_MIN_SATS &&
                ep.hdop <= CT_FIX_MAX_HDOP && s_np < PT_MAX_PTS) {
                s_la[s_np] = ep.lat_deg;
                s_lo[s_np] = ep.lon_deg;
                s_np++;
            }
        }

        if (st->modem == 1 || st->modem == 2) {
            /* 4G 掉线：重连 */
            mqtt_poll_urc();
            if (s_modem_up && get_mqtt_state() != MQTT_STATE_CONNECTED) {
                ESP_LOGW(TAG, "4G：模组报 MQTT 掉线（+QMTSTAT），重连");
                s_modem_up = false;
            }
            /* 连不上时别一直狂连：隔 30 s 再试 */
            static int64_t t_retry;
            if (!s_modem_up && (t_retry == 0 || esp_timer_get_time() - t_retry >= 30000000LL)) {
                t_retry = esp_timer_get_time();
                if (modem_connect()) t_retry = 0;
            }
        } else if (st->modem == 3) {
            /* 模组在睡：不读 UART。每分钟叫醒查一次连接，断了就重连 */
            if (esp_timer_get_time() - t_check >= 60000000LL) {
                t_check = esp_timer_get_time();
                modem_check_conn();
                if (!s_modem_up) {
                    modem_sleep_enable(false);
                    if (modem_connect()) modem_sleep_enable(true);
                }
            }
        }

        int64_t now = esp_timer_get_time();
        if (now - t_tick >= PT_TICK_S * 1000000LL) {
            t_tick = now;
            uint32_t el = (uint32_t)((now - t_enter) / 1000000LL);
            char g[96] = "";
            if (st->gnss_on) {
                if (gnss_get_gga_epoch(&ep) && ep.has_pos && ep.fixq > 0)
                    snprintf(g, sizeof(g), " · 卫星 %d HDOP %.1f %.6f,%.6f", ep.sats, (double)ep.hdop,
                             ep.lat_deg, ep.lon_deg);
                else
                    snprintf(g, sizeof(g), " · 还没定位");
            }
            const char *m = st->modem == 0 ? "断电" : st->modem == 4 ? "飞行模式（允许睡眠）" :
                            (s_modem_up ? (s_modem_sleep ? "已连接（允许睡眠）" : "已连接") : "未连接");
            ESP_LOGI(TAG, "[状态 %d] %4lu s · VBAT %.2f V · 4G %s%s%s", cur + 1, (unsigned long)el,
                     (double)read_battery_voltage(), m, g, st->mcu_sleep ? " · MCU light sleep" : "");
            if (st->stats) ESP_LOGI(TAG, "  散布统计已收 %d 个合格点", s_np);
            if (st->modem == 2 && s_modem_up) modem_publish(++n_pub);
        }

        if (st->mcu_sleep && s_clicks == 0) mcu_light_sleep_until(t_tick + PT_TICK_S * 1000000LL);
        else vTaskDelay(pdMS_TO_TICKS(50));
    }
}

void power_test_start(void)
{
    ESP_LOGW(TAG, "******** 功耗测试固件（POWER_TEST=1）：单击 IO0 切换状态，拔掉 USB 再读电流 ********");
    gpio_set_level(LED_CONN_PIN, 0);
    gpio_set_direction(LED_CONN_PIN, GPIO_MODE_OUTPUT);

    battery_init();
    if (motion_sensor_init()) motion_sensor_power_down();   /* 加速度计关掉，不算进来 */
    gnss_init();
    xTaskCreate(gnss_task, "gnss_task", 6144, NULL, 8, NULL);
    mqtt_init();
    vTaskDelay(pdMS_TO_TICKS(1500));                        /* 等 gnss_task 起来 */

    xTaskCreate(button_task, "pt_btn", 2048, NULL, 6, NULL);
    xTaskCreate(pt_task, "pt_main", 8192, NULL, 7, NULL);
}
