/* stim_test.c —— 电击测试固件（STIM_TEST = 1）。说明见 stim_test.h，操作和判据见 STIM_TEST.md。
 *
 * 发射部分（充电 → 撤 CHARGE → TRIG 脉冲）照抄 fence_bench.c 里验收过的时序和参数
 * （FENCE_BENCH_FIRE_*），没有改动：
 *   - 时序一律忙等（CONFIG_FREERTOS_HZ = 100，pdMS_TO_TICKS(2) = 0，CLAUDE.md 5.4）
 *   - 充电期间 TRIG 恒为 0；TRIG 前先撤 CHARGE 并等 FENCE_BENCH_FIRE_SETTLE_US
 *   - 收尾无论如何 CHARGE / TRIG = 0，关 12V / 5V_ISO，再走一遍 fence_pins_safe_init()
 *   - DONE 早于 FENCE_BENCH_FIRE_MIN_MS 算异常（兼做哑火探测），超过 FENCE_BENCH_FIRE_CHARGE_MAX_MS 算超时
 * 12-08 加的止损（CT-001 摔坏后暴露：高压块没就绪也照样「0 ms 充满」连打 10 发）：
 *   - 开 12V 后等 DONE 变高，等不到 = hv_not_ready，不放电
 *   - 每发前 DONE 必须高；超时 / 太快「充满」/ 充电前 DONE 低 → 这一发之后立刻停，不再连打
 *   - DONE 回高的检查在关 12V 之前做 */
#include "stim_test.h"
#include "hardware_config.h"

#if STIM_TEST

#ifndef STIM_TEST_HV_READY_MS
#define STIM_TEST_HV_READY_MS 500   /* 正常在 hardware_config.h 里；这里兜底，防止那边被旧版本覆盖后编译不过 */
#endif

#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_rom_sys.h"
#include "nvs.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "gpio_module.h"
#include "mqtt_module.h"
#include "ct_proto.h"
#include "gnss_module.h"
#include "motion_sensor.h"
#include "battery_module.h"
#include "device_id.h"

static const char *TAG = "STIM";

#define NVS_NS "stimtest"

/* ======================= 数据 ======================= */

typedef struct {
    bool     at;          /* 模组回 AT */
    bool     mqtt;        /* AT+QMTCONN? = 3（连着） */
    int      csq;         /* dBm，0 = 读不到 */
    int      reg;         /* AT+CEREG? 的 stat：1 本地 / 5 漫游 = 注上了；-1 = 读不到 */
    bool     nmea;        /* 2.5 s 内有新的 GGA */
    int      sats;
    bool     fix;
    bool     acc_id;      /* WHO_AM_I = 0x33 */
    bool     acc_rd;      /* 下面 9 个寄存器全部读成功 */
    uint8_t  acc_reg[9];
    int      vbat_mv;
    uint32_t heap;
} snap_t;

typedef struct {
    uint32_t n;
    uint8_t  res;                       /* 0 pass / 1 warn / 2 fail */
    char     why[160];                  /* 逗号分隔的代码（STIM_TEST.md 有对照表） */
    int      shots;                     /* 实际打了几发；-1 = 这一轮被 MCU 复位打断 */
    int32_t  chg_us[STIM_TEST_SHOTS];   /* 每发充电时间（µs），-1 = 超时 */
    bool     done_high;                 /* 放电后 DONE 回到高电平 */
    int      vmin_mv;                   /* 放电后 300 ms 内最低电池电压 */
    uint32_t gga_gap_ms;                /* 放电后到 +10 s，两句 GGA 的最长间隔 */
    int      rec_s;                     /* -1 = MQTT 没断；>= 0 = 断了，多少秒后重连上；-2 = 没重连上 */
    int      dl;                        /* 放电后收到的下行条数 */
    snap_t   pre, p1, p10;              /* 放电前 / +1 s / +10 s */
    const char *reset;                  /* shots = -1 时：复位原因 */
} round_t;

/* 加速度计要比对的寄存器：CTRL_REG1..6、INT1_CFG、INT1_THS、INT1_DURATION（干扰可能把它打回默认值） */
static const uint8_t ACC_REGS[9] = { 0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x30, 0x32, 0x33 };

static uint32_t s_rounds, s_pass, s_warn, s_fail, s_busy;   /* NVS：累计 + 正在跑的那一轮（0 = 没有） */
static round_t  s_last;
static bool     s_have_last;
static volatile int  s_auto_left;
static const char   *s_boot_reset;      /* 这次开机是异常复位（掉电 / 看门狗 / 崩溃）时的原因 */

/* 按键事件 */
enum { EV_NONE = 0, EV_SINGLE, EV_DOUBLE, EV_LONG };
static volatile int s_ev;

/* GGA 间隔监测 */
static uint32_t s_gap_seq;
static int64_t  s_gap_t;

/* ======================= 小工具 ======================= */

static const char *rst_str(esp_reset_reason_t r)
{
    switch (r) {
        case ESP_RST_POWERON:   return "poweron";
        case ESP_RST_SW:        return "sw";
        case ESP_RST_PANIC:     return "panic";
        case ESP_RST_INT_WDT:
        case ESP_RST_TASK_WDT:
        case ESP_RST_WDT:       return "wdt";
        case ESP_RST_BROWNOUT:  return "brownout";
        case ESP_RST_DEEPSLEEP: return "deepsleep";
        case ESP_RST_EXT:       return "ext";
        default:                return "other";
    }
}

static const char *res_str(uint8_t r) { return r == 0 ? "pass" : r == 1 ? "warn" : "fail"; }

static int64_t now_us(void) { return esp_timer_get_time(); }

static int vbat_mv(void) { return (int)(read_battery_voltage() * 1000.0f + 0.5f); }

static void why_add(round_t *r, uint8_t lvl, const char *code)
{
    if (lvl > r->res) r->res = lvl;
    size_t l = strlen(r->why);
    if (l + strlen(code) + 2 < sizeof(r->why)) {
        snprintf(r->why + l, sizeof(r->why) - l, "%s%s", l ? "," : "", code);
    }
    if (lvl == 2) ESP_LOGE(TAG, "  ✗ FAIL：%s", code);
    else          ESP_LOGW(TAG, "  ! WARN：%s", code);
}

static void nv_load(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return;
    nvs_get_u32(h, "rounds", &s_rounds);
    nvs_get_u32(h, "pass", &s_pass);
    nvs_get_u32(h, "warn", &s_warn);
    nvs_get_u32(h, "fail", &s_fail);
    nvs_get_u32(h, "busy", &s_busy);
    nvs_close(h);
}

static void nv_save(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) { ESP_LOGE(TAG, "nvs_open 失败，计数没存上"); return; }
    nvs_set_u32(h, "rounds", s_rounds);
    nvs_set_u32(h, "pass", s_pass);
    nvs_set_u32(h, "warn", s_warn);
    nvs_set_u32(h, "fail", s_fail);
    nvs_set_u32(h, "busy", s_busy);
    nvs_commit(h);
    nvs_close(h);
}

static void count_result(const round_t *r)
{
    s_rounds++;
    if (r->res == 0) s_pass++;
    else if (r->res == 1) s_warn++;
    else s_fail++;
}

/* ======================= 健康检查 ======================= */

static bool modem_at_ok(void)
{
    char b[96];
    mqtt_at_query("AT", b, sizeof(b), 1000);
    return strstr(b, "OK") != NULL;
}

static int modem_cereg(void)
{
    char b[192];
    mqtt_at_query("AT+CEREG?", b, sizeof(b), 1500);
    const char *p = strstr(b, "+CEREG: ");
    int n = 0, st = -1;
    if (p && sscanf(p + 8, "%d,%d", &n, &st) == 2) return st;
    return -1;
}

static bool reg_ok(int st) { return st == 1 || st == 5; }

/* 2.5 s 内有没有新的 GGA；顺便填卫星数 / 定位状态 */
static void gnss_check(snap_t *s)
{
    gnss_gga_epoch_t a, b;
    bool have = gnss_get_gga_epoch(&a);
    if (have) { s->sats = a.sats; s->fix = a.has_pos && a.fixq > 0; }
    int64_t t_end = now_us() + 2500000;
    while (now_us() < t_end) {
        vTaskDelay(pdMS_TO_TICKS(100));
        if (gnss_get_gga_epoch(&b) && (!have || b.seq != a.seq)) {
            s->nmea = true;
            s->sats = b.sats;
            s->fix = b.has_pos && b.fixq > 0;
            return;
        }
    }
    s->nmea = false;
}

static void acc_check(snap_t *s)
{
    uint8_t v = 0;
    s->acc_id = lis2dh12_read_register(LIS2DH12_WHO_AM_I, &v) && v == LIS2DH12_WHO_AM_I_VALUE;
    s->acc_rd = true;
    for (int i = 0; i < 9; ++i) {
        if (!lis2dh12_read_register(ACC_REGS[i], &s->acc_reg[i])) s->acc_rd = false;
    }
}

static void snap(snap_t *s, const char *tag)
{
    memset(s, 0, sizeof(*s));
    s->reg = -1;
    s->vbat_mv = vbat_mv();
    s->heap = esp_get_free_heap_size();
    s->at = modem_at_ok();
    if (s->at) {
        s->csq = modem_get_csq_dbm(NULL);
        s->reg = modem_cereg();
        s->mqtt = mqtt_conn_alive();
    }
    gnss_check(s);
    acc_check(s);
    ESP_LOGW(TAG, "[%s] 电池 %d mV｜内存 %lu｜模组 AT %s、%d dBm、注网 %d、MQTT %s｜GNSS %s、%d 颗、%s｜加速度计 %s、寄存器%s",
             tag, s->vbat_mv, (unsigned long)s->heap,
             s->at ? "OK" : "无应答", s->csq, s->reg, s->mqtt ? "连着" : "断了",
             s->nmea ? "有输出" : "没输出", s->sats, s->fix ? "已定位" : "未定位",
             s->acc_id ? "OK" : "读不到", s->acc_rd ? "读全" : "没读全");
}

/* ======================= 发射（照抄 fence_bench.c） ======================= */

static void delay_us_busy(uint32_t us)
{
    while (us >= 1000) { esp_rom_delay_us(1000); us -= 1000; }
    if (us) esp_rom_delay_us(us);
}

static int64_t charge_until_done(uint32_t max_ms)
{
    gpio_set_level(FENCE_TRIG_PIN, 0);          /* 充电期间绝不允许触发 */
    int64_t t0 = now_us();
    int64_t t_done = -1;
    gpio_set_level(FENCE_CHARGE_EN_PIN, 1);
    while ((now_us() - t0) < (int64_t)max_ms * 1000) {
        if (gpio_get_level(FENCE_CHARGE_DONE_PIN) == 0) {
            t_done = now_us() - t0;
            break;
        }
        esp_rom_delay_us(50);
    }
    gpio_set_level(FENCE_CHARGE_EN_PIN, 0);     /* 无论如何，收尾必须拉低 */
    return t_done;
}

static void do_trigger(void)
{
    gpio_set_level(FENCE_CHARGE_EN_PIN, 0);
    delay_us_busy(FENCE_BENCH_FIRE_SETTLE_US);  /* 让 LT3750 彻底停止开关 */
    gpio_set_level(FENCE_TRIG_PIN, 1);
    delay_us_busy(FENCE_BENCH_FIRE_TRIG_US);
    gpio_set_level(FENCE_TRIG_PIN, 0);
    gpio_set_level(FENCE_CHARGE_EN_PIN, 0);
}

/* 等 DONE 变高（芯片空闲、没报故障），最多 max_us；返回是否等到 */
static bool wait_done_high(int64_t max_us)
{
    int64_t t0 = now_us();
    while (gpio_get_level(FENCE_CHARGE_DONE_PIN) == 0) {
        if (now_us() - t0 >= max_us) return false;
        esp_rom_delay_us(50);
    }
    return true;
}

/* 止损规则（12-08）：任何一发出现异常就停，不再继续打。
 *   ① 开 12V 后最多 STIM_TEST_HV_READY_MS 等 DONE 变高，等不到 = 高压未就绪（芯片没电 / 欠压 / 故障锁存），不放电
 *   ② 每发充电前 DONE 必须是高（最多等 5 ms）
 *   ③ 充电时间必须在 FENCE_BENCH_FIRE_MIN_MS ~ FENCE_BENCH_FIRE_CHARGE_MAX_MS 之间：
 *      太快「充满」多半是次级断开（漏极尖峰让 RVOUT 误判），每多充一次就多一次尖峰打 LT3750 引脚
 *   ④ 打完后在 12V 还开着时确认 DONE 回高（关了 12V 之后读 DONE 没有意义） */
enum { AB_NONE = 0, AB_TIMEOUT, AB_EARLY, AB_DONE_LOW };

static void fire(round_t *r)
{
    r->shots = 0;
    for (int i = 0; i < STIM_TEST_SHOTS; ++i) r->chg_us[i] = -1;

    if (!FENCE_BENCH_D25_FITTED) {
        why_add(r, 2, "d25_not_fitted");        /* 12V 轨是死的，不放电 */
        return;
    }

    fence_iso_enable(true);                      /* 触发链路先通电（fence_bench：没开 ISO 就充电是最危险的状态） */
    fence_12v_enable(true);
    vTaskDelay(pdMS_TO_TICKS(FENCE_BENCH_12V_SETTLE_MS));

    /* ① 高压就绪 */
    int64_t t_rdy = now_us();
    bool ready = wait_done_high((int64_t)STIM_TEST_HV_READY_MS * 1000);
    if (!ready) {
        fence_12v_enable(false);
        fence_iso_enable(false);
        fence_pins_safe_init();
        ESP_LOGE(TAG, "  开 12V 后 %d ms DONE 还是低：高压块没就绪（LT3750 没电 / 欠压 / 故障锁存），这一轮不放电",
                 FENCE_BENCH_12V_SETTLE_MS + STIM_TEST_HV_READY_MS);
        why_add(r, 2, "hv_not_ready");
        return;
    }
    ESP_LOGI(TAG, "  高压就绪：DONE 已是高（开 12V 后 %d ms + %lld us）",
             FENCE_BENCH_12V_SETTLE_MS, (long long)(now_us() - t_rdy));

    /* 连发期间不让别的任务插进来打乱节奏（最多一发 2 s 超时，远小于看门狗） */
    UBaseType_t prio = uxTaskPriorityGet(NULL);
    vTaskPrioritySet(NULL, configMAX_PRIORITIES - 1);
    /* ======== 时序敏感段：不要插入任何打印 ======== */
    int abort = AB_NONE;
    int64_t iv = (int64_t)STIM_TEST_SHOT_INTERVAL_MS * 1000;
    int64_t t0 = now_us();
    for (int i = 0; i < STIM_TEST_SHOTS; ++i) {
        int64_t st = now_us();
        if (!wait_done_high(5000)) { abort = AB_DONE_LOW; break; }          /* ② */
        int64_t us = charge_until_done(FENCE_BENCH_FIRE_CHARGE_MAX_MS);
        r->chg_us[i] = (us < 0) ? -1 : (int32_t)us;
        do_trigger();                            /* 异常时也触发一次：电容里如果有电，放掉比留着安全 */
        r->shots++;
        if (us < 0) { abort = AB_TIMEOUT; break; }                          /* ③ 超时 */
        if (us < (int64_t)FENCE_BENCH_FIRE_MIN_MS * 1000) { abort = AB_EARLY; break; }   /* ③ 太快 */
        if (i < STIM_TEST_SHOTS - 1) {
            while ((now_us() - st) < iv) esp_rom_delay_us(50);
        }
    }
    int64_t total_us = now_us() - t0;
    /* ======== 时序敏感段结束 ======== */
    vTaskPrioritySet(NULL, prio);

    /* ④ 12V 还开着、CHARGE 已低：DONE 应该回高 */
    gpio_set_level(FENCE_CHARGE_EN_PIN, 0);
    gpio_set_level(FENCE_TRIG_PIN, 0);
    r->done_high = wait_done_high(50000);

    fence_12v_enable(false);
    fence_iso_enable(false);
    fence_pins_safe_init();

    /* 放电后 300 ms 内的最低电压 */
    int vmin = 99999;
    int64_t te = now_us() + 300000;
    while (now_us() < te) {
        int mv = vbat_mv();
        if (mv < vmin) vmin = mv;
        esp_rom_delay_us(2000);
    }
    r->vmin_mv = vmin;

    ESP_LOGW(TAG, "  打了 %d 发，总时长 %.1f ms，之后 300 ms 内电池最低 %d mV，DONE %s",
             r->shots, (double)total_us / 1000.0, vmin, r->done_high ? "已回高" : "没回高");
    for (int i = 0; i < r->shots; ++i) {
        if (r->chg_us[i] < 0) ESP_LOGE(TAG, "    #%d 充电超时", i + 1);
        else ESP_LOGI(TAG, "    #%d 充电 %.2f ms%s", i + 1, (double)r->chg_us[i] / 1000.0,
                      r->chg_us[i] < FENCE_BENCH_FIRE_MIN_MS * 1000 ? "（过早，疑故障）" : "");
    }
    switch (abort) {
        case AB_TIMEOUT:  why_add(r, 2, "chg_timeout");     ESP_LOGE(TAG, "  第 %d 发超时，后面的不打了", r->shots); break;
        case AB_EARLY:    why_add(r, 2, "chg_early");       ESP_LOGE(TAG, "  第 %d 发太快「充满」（疑次级断开），后面的不打了", r->shots); break;
        case AB_DONE_LOW: why_add(r, 2, "done_low_before"); ESP_LOGE(TAG, "  第 %d 发充电前 DONE 是低，后面的不打了", r->shots + 1); break;
        default: break;
    }
}

/* ======================= 联网 ======================= */

static bool link_up(int tries)
{
    for (int i = 0; i < tries; ++i) {
        if (ct_link_open()) return true;
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
    return false;
}

static void fill_fix(ct_report_t *rp)
{
    gnss_gga_epoch_t ep;
    if (gnss_get_gga_epoch(&ep) && ep.has_pos && ep.fixq > 0) {
        rp->fix_ok = true;
        rp->fix = ep;
        rp->fix_mono_s = ct_mono_s();
    }
}

/* 长连接上发一条 telemetry；断了就重连再发（同一个 seq，后台会去重） */
static bool send_report(ct_reason_t reason, int mv)
{
    ct_report_t rp;
    memset(&rp, 0, sizeof(rp));
    rp.reason = reason;
    rp.ttff_s = -1.0f;
    rp.fix_s = -1.0f;
    rp.act_mg = -1;
    rp.still_min = -1;
    rp.vbat = (float)mv / 1000.0f;
    fill_fix(&rp);
    uint32_t seq = 0;
    for (int a = 0; a < 3; ++a) {
        if (!ct_link_is_open() && !link_up(1)) continue;
        if (ct_link_publish(&rp, &seq)) return true;
    }
    ESP_LOGE(TAG, "上报 %s 没发出去", ct_reason_str(reason));
    return false;
}

static void publish_round(void)
{
    if (!send_report(CT_REASON_STIM_TEST, s_last.p10.vbat_mv ? s_last.p10.vbat_mv : vbat_mv())) return;
    if (!ct_link_send_status()) {
        if (link_up(2)) ct_link_send_status();   /* 重连时 ct_link_open 本身就会发一条 status */
    }
}

/* ======================= 一轮 ======================= */

static void buzz(int seconds)
{
    const int64_t per = CT_ALARM_BUZ_ON_MS + CT_ALARM_BUZ_OFF_MS;
    int64_t t0 = now_us();
    while (now_us() - t0 < (int64_t)seconds * 1000000) {
        int64_t ms = (now_us() - t0) / 1000;
        gpio_set_level(LED_ESP_PIN, (ms % per) < CT_ALARM_BUZ_ON_MS);
        gpio_set_level(LED_CONN_PIN, (ms % CT_ALARM_CONN_PERIOD_MS) < CT_ALARM_CONN_ON_MS);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    gpio_set_level(LED_ESP_PIN, 0);
    gpio_set_level(LED_CONN_PIN, 0);
}

/* 等到 until_us：每 100 ms 记 GGA 间隔；service = true 时每 2 s 读一次下行 / 看连接 */
static void wait_service(int64_t until_us, round_t *r, bool service, bool *lost)
{
    int64_t t_svc = now_us();
    while (now_us() < until_us) {
        gnss_gga_epoch_t ep;
        if (gnss_get_gga_epoch(&ep) && ep.seq != s_gap_seq) {
            uint32_t gap = (uint32_t)((now_us() - s_gap_t) / 1000);
            if (gap > r->gga_gap_ms) r->gga_gap_ms = gap;
            s_gap_seq = ep.seq;
            s_gap_t = now_us();
        }
        if (service && !*lost && ct_link_is_open() && now_us() - t_svc >= 2000000) {
            t_svc = now_us();
            int n = ct_link_service();
            if (n < 0) { *lost = true; ESP_LOGE(TAG, "  MQTT 连接断了"); }
            else if (n > 0) { r->dl += n; ESP_LOGW(TAG, "  收到下行 %d 条（累计 %d）", n, r->dl); }
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    /* 到时间时还没来新的 GGA：把「到现在为止」也算进间隔 */
    uint32_t gap = (uint32_t)((now_us() - s_gap_t) / 1000);
    if (gap > r->gga_gap_ms) r->gga_gap_ms = gap;
}

static void reconnect(round_t *r)
{
    ESP_LOGW(TAG, "  MQTT 断了：开始重连（最多 %d s）", STIM_TEST_RECONNECT_MAX_S);
    int64_t t0 = now_us();
    ct_link_close();
    while (now_us() - t0 < (int64_t)STIM_TEST_RECONNECT_MAX_S * 1000000) {
        if (ct_link_open()) {
            r->rec_s = (int)((now_us() - t0) / 1000000);
            ESP_LOGW(TAG, "  %d s 后重连上了", r->rec_s);
            return;
        }
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
    r->rec_s = -2;
    ESP_LOGE(TAG, "  %d s 内没重连上", STIM_TEST_RECONNECT_MAX_S);
}

static void judge(round_t *r)
{
    const snap_t *a = &r->pre, *b = &r->p1, *c = &r->p10;

    /* 高压块（这一轮没放电时 shots = 0，原因已经在 fire() / run_round() 里记过） */
    /* 充电异常（超时 / 太快 / 充电前 DONE 低 / 高压未就绪）已经在 fire() 里记过并中止 */
    if (r->shots > 0) {
        if (!r->done_high) why_add(r, 2, "done_stuck_low");
        if (r->vmin_mv < STIM_TEST_VBAT_FAIL_MV) why_add(r, 2, "vbat_dip");
    }

    /* 模组 */
    if (!c->at) why_add(r, 2, "at_dead");
    else if (!b->at) why_add(r, 1, "at_1s");
    if (reg_ok(a->reg) && !reg_ok(c->reg)) why_add(r, 2, "reg_lost");
    else if (reg_ok(a->reg) && !reg_ok(b->reg)) why_add(r, 1, "reg_1s");
    if (r->rec_s == -2) why_add(r, 2, "mqtt_lost");
    else if (r->rec_s >= 0) why_add(r, 1, "mqtt_drop");

    /* GNSS */
    if (a->nmea && !c->nmea) why_add(r, 2, "nmea_stop");
    else if (a->nmea && !b->nmea) why_add(r, 1, "nmea_1s");
    if (a->nmea && r->gga_gap_ms > STIM_TEST_GGA_GAP_WARN_MS) why_add(r, 1, "nmea_gap");
    if (a->fix && !c->fix) why_add(r, 1, "fix_lost");

    /* 加速度计 */
    if (a->acc_id && (!b->acc_id || !c->acc_id || !b->acc_rd || !c->acc_rd)) why_add(r, 2, "acc_i2c");
    else if (a->acc_rd && (memcmp(a->acc_reg, b->acc_reg, 9) || memcmp(a->acc_reg, c->acc_reg, 9))) why_add(r, 2, "acc_reg");
}

static void run_round(uint32_t n)
{
    round_t *r = &s_last;
    memset(r, 0, sizeof(*r));
    r->n = n;
    r->rec_s = -1;
    s_have_last = true;

    ESP_LOGW(TAG, "==================================================");
    ESP_LOGW(TAG, " 第 %lu 轮（累计 通过 %lu / 警告 %lu / 失败 %lu）",
             (unsigned long)n, (unsigned long)s_pass, (unsigned long)s_warn, (unsigned long)s_fail);
    ESP_LOGW(TAG, "==================================================");

    snap(&r->pre, "放电前");

    bool do_fire = true;
    if (r->pre.vbat_mv < STIM_TEST_VBAT_START_MV) {
        ESP_LOGE(TAG, "电池 %d mV 低于 %d mV：这一轮不放电", r->pre.vbat_mv, STIM_TEST_VBAT_START_MV);
        why_add(r, 2, "vbat_low_start");
        do_fire = false;
    }

    /* 正在跑的轮号存进 NVS：放电把 MCU 打复位了，下次开机能知道 */
    s_busy = n;
    nv_save();

    ESP_LOGW(TAG, "模拟出界：上报 alarm（test）");
    send_report(CT_REASON_ALARM, r->pre.vbat_mv);

    ESP_LOGW(TAG, "报警 %d s（ESP_LED 模拟蜂鸣器）", STIM_TEST_ALARM_S);
    buzz(STIM_TEST_ALARM_S);

    gnss_gga_epoch_t ep;
    s_gap_seq = gnss_get_gga_epoch(&ep) ? ep.seq : 0;
    s_gap_t = now_us();

    if (do_fire) {
        ESP_LOGW(TAG, "★★ 电击：%d 连发 —— J11/J4 输出 kV 级脉冲 ★★", STIM_TEST_SHOTS);
        fire(r);
    }
    int64_t t_fire = now_us();
    ESP_LOGW(TAG, "（可选）现在到 +%d s 之间可以在云端点一次 Send config，测放电后还能不能收下行", STIM_TEST_DL_WINDOW_S);

    bool lost = false;
    wait_service(t_fire + 1000000, r, false, &lost);
    snap(&r->p1, "+1 s");
    if (!r->p1.mqtt) lost = true;
    wait_service(t_fire + (int64_t)STIM_TEST_POST_S * 1000000, r, !lost, &lost);
    snap(&r->p10, "+10 s");
    if (!r->p10.mqtt) lost = true;
    if (lost) reconnect(r);
    bool lost2 = false;
    wait_service(t_fire + (int64_t)STIM_TEST_DL_WINDOW_S * 1000000, r, true, &lost2);
    if (lost2) {
        why_add(r, 1, "mqtt_drop_late");
        if (!link_up(3)) why_add(r, 2, "mqtt_lost");
    }

    judge(r);
    count_result(r);
    s_busy = 0;
    nv_save();

    ESP_LOGW(TAG, "==================================================");
    ESP_LOGW(TAG, " 第 %lu 轮结果：%s%s%s", (unsigned long)n,
             r->res == 0 ? "✅ PASS" : r->res == 1 ? "⚠ WARN" : "❌ FAIL",
             r->why[0] ? " —— " : "", r->why);
    ESP_LOGW(TAG, " 累计 %lu 轮：通过 %lu / 警告 %lu / 失败 %lu｜放电后收到下行 %d 条",
             (unsigned long)s_rounds, (unsigned long)s_pass, (unsigned long)s_warn, (unsigned long)s_fail, r->dl);
    ESP_LOGW(TAG, "==================================================");

    publish_round();
}

/* ======================= 按键 ======================= */

static void button_task(void *pv)
{
    (void)pv;
    gpio_set_direction(BUTTON_PIN, GPIO_MODE_INPUT);
    gpio_set_pull_mode(BUTTON_PIN, GPIO_PULLUP_ONLY);
    int low_ms = 0;
    bool long_sent = false;
    int pending_ms = -1;      /* 第一次单击后过了多久（等第二下），-1 = 没有 */
    while (1) {
        if (gpio_get_level(BUTTON_PIN) == 0) {
            low_ms += 20;
            if (!long_sent && low_ms >= 2000) { s_ev = EV_LONG; long_sent = true; pending_ms = -1; }
        } else {
            if (low_ms >= 40 && !long_sent) {
                if (pending_ms >= 0) { s_ev = EV_DOUBLE; pending_ms = -1; }
                else pending_ms = 0;
            }
            low_ms = 0;
            long_sent = false;
        }
        if (pending_ms >= 0 && low_ms == 0) {
            pending_ms += 20;
            if (pending_ms > 400) { s_ev = EV_SINGLE; pending_ms = -1; }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

static int take_ev(void)
{
    int e = s_ev;
    s_ev = EV_NONE;
    return e;
}

/* ======================= JSON（ct_proto.c 调用） ======================= */

static void add3(cJSON *o, const char *k, int a, int b, int c)
{
    int v[3] = { a, b, c };
    cJSON_AddItemToObject(o, k, cJSON_CreateIntArray(v, 3));
}

static void chg_stats(const round_t *r, int *mn, int *avg, int *mx)
{
    int n = 0;
    long sum = 0;
    *mn = 1 << 30; *mx = 0;
    for (int i = 0; i < r->shots; ++i) {
        if (r->chg_us[i] < 0) continue;
        int v = r->chg_us[i];
        if (v < *mn) *mn = v;
        if (v > *mx) *mx = v;
        sum += v; n++;
    }
    if (n == 0) { *mn = *avg = *mx = -1; return; }
    *avg = (int)(sum / n);
}

void stim_test_add_status(cJSON *o)
{
    if (s_rounds == 0 && !s_have_last && !s_boot_reset) return;
    cJSON *st = cJSON_AddObjectToObject(o, "stim_test");
    cJSON_AddNumberToObject(st, "rounds", s_rounds);
    cJSON_AddNumberToObject(st, "pass", s_pass);
    cJSON_AddNumberToObject(st, "warn", s_warn);
    cJSON_AddNumberToObject(st, "fail", s_fail);
    if (s_auto_left > 0) cJSON_AddNumberToObject(st, "auto_left", s_auto_left);
    if (s_boot_reset) cJSON_AddStringToObject(st, "boot_reset", s_boot_reset);
    if (!s_have_last) return;
    const round_t *r = &s_last;
    cJSON *l = cJSON_AddObjectToObject(st, "last");
    cJSON_AddNumberToObject(l, "n", r->n);
    cJSON_AddNumberToObject(l, "ts", (double)ct_time_now(NULL));
    cJSON_AddStringToObject(l, "res", res_str(r->res));
    cJSON_AddStringToObject(l, "why", r->why);
    cJSON_AddNumberToObject(l, "shots", r->shots);
    if (r->shots > 0) {
        int mn, avg, mx;
        chg_stats(r, &mn, &avg, &mx);
        add3(l, "chg_us", mn, avg, mx);                 /* 最快 / 平均 / 最慢 */
        cJSON_AddNumberToObject(l, "vmin_mv", r->vmin_mv);
    }
    cJSON_AddNumberToObject(l, "dl", r->dl);
}

void stim_test_add_round(cJSON *o)
{
    if (!s_have_last) return;
    const round_t *r = &s_last;
    cJSON *st = cJSON_AddObjectToObject(o, "stim_test");
    cJSON_AddNumberToObject(st, "n", r->n);
    cJSON_AddStringToObject(st, "res", res_str(r->res));
    cJSON_AddStringToObject(st, "why", r->why);
    if (r->shots < 0) {                                   /* 被 MCU 复位打断，没有明细 */
        cJSON_AddTrueToObject(st, "interrupted");
        cJSON_AddStringToObject(st, "reset", r->reset ? r->reset : "?");
        return;
    }
    const snap_t *a = &r->pre, *b = &r->p1, *c = &r->p10;
    cJSON_AddNumberToObject(st, "shots", r->shots);
    if (r->shots > 0) {
        int v[STIM_TEST_SHOTS];
        for (int i = 0; i < r->shots; ++i) v[i] = r->chg_us[i];
        cJSON_AddItemToObject(st, "chg_us", cJSON_CreateIntArray(v, r->shots));
        cJSON_AddBoolToObject(st, "done_ok", r->done_high);
    }
    add3(st, "vbat_mv", a->vbat_mv, r->shots > 0 ? r->vmin_mv : -1, c->vbat_mv);   /* 放电前 / 放电后最低 / +10 s */
    add3(st, "heap", (int)a->heap, (int)b->heap, (int)c->heap);

    cJSON *m = cJSON_AddObjectToObject(st, "modem");      /* 数组都是 [放电前, +1 s, +10 s] */
    add3(m, "at", a->at, b->at, c->at);
    add3(m, "csq", a->csq, b->csq, c->csq);
    add3(m, "reg", a->reg, b->reg, c->reg);
    add3(m, "mqtt", a->mqtt, b->mqtt, c->mqtt);
    cJSON_AddNumberToObject(m, "rec_s", r->rec_s);
    cJSON_AddNumberToObject(m, "dl", r->dl);

    cJSON *g = cJSON_AddObjectToObject(st, "gnss");
    add3(g, "nmea", a->nmea, b->nmea, c->nmea);
    add3(g, "sats", a->sats, b->sats, c->sats);
    add3(g, "fix", a->fix, b->fix, c->fix);
    cJSON_AddNumberToObject(g, "gap_ms", r->gga_gap_ms);

    cJSON *ac = cJSON_AddObjectToObject(st, "acc");
    add3(ac, "id", a->acc_id, b->acc_id, c->acc_id);
    add3(ac, "reg_same", a->acc_rd, b->acc_rd && !memcmp(a->acc_reg, b->acc_reg, 9),
         c->acc_rd && !memcmp(a->acc_reg, c->acc_reg, 9));
}

/* ======================= 入口 ======================= */

static void led_idle(bool armed, bool online)
{
    int64_t ms = now_us() / 1000;
    int conn;
    if (armed) conn = (ms % 200) < 100;                  /* arm：5 Hz 快闪 */
    else if (online) conn = (ms % 2000) < 60;            /* 在线：每 2 s 闪一下 */
    else conn = 0;
    gpio_set_level(LED_CONN_PIN, conn);
    gpio_set_level(LED_ESP_PIN, 0);
}

void stim_test_start(void)
{
    ESP_LOGW(TAG, "******** 电击测试固件（STIM_TEST=1）—— 输出端接 500 Ω 负载、电池供电、周围无人 ********");
    ESP_LOGW(TAG, " 单击 IO0 = arm（%d s）｜arm 后双击 = 跑 1 轮｜arm 后长按 2 s = 自动跑 %d 轮｜arm 时单击 = 取消｜没 arm 时长按 2 s = 计数清零",
             STIM_TEST_ARM_S, STIM_TEST_AUTO_ROUNDS);
    if (!FENCE_BENCH_D25_FITTED) ESP_LOGE(TAG, "FENCE_BENCH_D25_FITTED = 0：12V 轨是死的，每一轮都会判 FAIL（不放电）");

    nv_load();
    esp_reset_reason_t rr = esp_reset_reason();
    if (rr == ESP_RST_BROWNOUT || rr == ESP_RST_PANIC || rr == ESP_RST_INT_WDT ||
        rr == ESP_RST_TASK_WDT || rr == ESP_RST_WDT) {
        s_boot_reset = rst_str(rr);
        ESP_LOGE(TAG, "这次开机是异常复位：%s", s_boot_reset);
    }
    if (s_busy) {
        /* 上一轮跑到一半 MCU 复位了：这一轮判 FAIL，联网后补报 */
        memset(&s_last, 0, sizeof(s_last));
        s_last.n = s_busy;
        s_last.shots = -1;
        s_last.rec_s = -1;
        s_last.reset = rst_str(rr);
        s_have_last = true;
        char code[40];
        snprintf(code, sizeof(code), "mcu_reset_%s", s_last.reset);
        why_add(&s_last, 2, code);
        count_result(&s_last);
        ESP_LOGE(TAG, "第 %lu 轮跑到一半 MCU 复位了（%s），判 FAIL", (unsigned long)s_busy, s_last.reset);
        s_busy = 0;
        nv_save();
    }
    ESP_LOGW(TAG, "累计：%lu 轮，通过 %lu / 警告 %lu / 失败 %lu（存在 NVS，重启 / 重烧不清零；没 arm 时长按 IO0 2 s 清零）",
             (unsigned long)s_rounds, (unsigned long)s_pass, (unsigned long)s_warn, (unsigned long)s_fail);

    battery_init();

    /* 加速度计：按生产配置布防，之后比对这些寄存器有没有被打掉 */
    if (motion_sensor_init()) motion_arm_for_sleep();
    else ESP_LOGE(TAG, "加速度计初始化失败");

    /* GNSS：开着输出 */
    gnss_init();
    xTaskCreate(gnss_task, "gnss_task", 6144, NULL, 8, NULL);
    gnss_enable(true);
    gnss_reset_release();
    gnss_wake_from_standby2();

    /* 模组：开机、注网、MQTT 长连接；DTR 一直低（模组不睡，随时能查） */
    mqtt_init();
    modem_dtr_set(0);
    if (!modem_is_powered()) modem_power_cycle();
    bool online = link_up(3);
    if (!online) ESP_LOGE(TAG, "MQTT 连不上：测试照样能跑，结果只在串口；每 60 s 重试联网");
    if (online && s_have_last) publish_round();          /* 补报被复位打断的那一轮 */

    xTaskCreate(button_task, "stim_btn", 2048, NULL, 6, NULL);

    int64_t armed_until = 0, t_svc = now_us(), t_retry = now_us();
    while (1) {
        int64_t t = now_us();
        bool armed = t < armed_until;
        int ev = take_ev();

        if (ev == EV_SINGLE) {
            if (armed) { armed_until = 0; ESP_LOGW(TAG, "取消 arm"); }
            else {
                armed_until = t + (int64_t)STIM_TEST_ARM_S * 1000000;
                ESP_LOGW(TAG, "已 arm（%d s）：双击跑 1 轮，长按 2 s 自动跑 %d 轮，单击取消", STIM_TEST_ARM_S, STIM_TEST_AUTO_ROUNDS);
            }
        } else if (ev == EV_DOUBLE || ev == EV_LONG) {
            if (!armed && ev == EV_LONG) {
                s_rounds = s_pass = s_warn = s_fail = s_busy = 0;
                s_have_last = false;
                s_boot_reset = NULL;
                nv_save();
                ESP_LOGW(TAG, "没 arm 时长按：累计计数已清零");
                if (ct_link_is_open()) ct_link_send_status();
            } else if (!armed) {
                ESP_LOGW(TAG, "还没 arm：先单击一下");
            } else if (ev == EV_DOUBLE) {
                armed_until = 0;
                run_round(s_rounds + 1);
            } else {
                armed_until = 0;
                ESP_LOGW(TAG, "自动连跑 %d 轮，间隔 %d s；单击 = 跑完这一轮就停", STIM_TEST_AUTO_ROUNDS, STIM_TEST_AUTO_GAP_S);
                s_auto_left = STIM_TEST_AUTO_ROUNDS;
                while (s_auto_left > 0) {
                    s_auto_left--;
                    run_round(s_rounds + 1);
                    if (take_ev() == EV_SINGLE) { ESP_LOGW(TAG, "按键：停止自动"); break; }
                    if (s_auto_left == 0) break;
                    ESP_LOGW(TAG, "还剩 %d 轮，%d s 后下一轮（单击停止）", s_auto_left, STIM_TEST_AUTO_GAP_S);
                    int64_t until = now_us() + (int64_t)STIM_TEST_AUTO_GAP_S * 1000000;
                    bool stop = false;
                    while (now_us() < until) {
                        if (take_ev() == EV_SINGLE) { stop = true; break; }
                        led_idle(true, ct_link_is_open());
                        vTaskDelay(pdMS_TO_TICKS(50));
                    }
                    if (stop) { ESP_LOGW(TAG, "按键：停止自动"); break; }
                }
                s_auto_left = 0;
                if (ct_link_is_open()) ct_link_send_status();   /* 把 auto_left 清掉 */
                ESP_LOGW(TAG, "自动结束：累计 %lu 轮，通过 %lu / 警告 %lu / 失败 %lu",
                         (unsigned long)s_rounds, (unsigned long)s_pass, (unsigned long)s_warn, (unsigned long)s_fail);
            }
            t_svc = now_us();
        }

        /* 空闲时：每 10 s 看一次连接 / 读下行；断了每 60 s 重连 */
        t = now_us();
        if (ct_link_is_open()) {
            if (t - t_svc >= 10000000) {
                t_svc = t;
                if (ct_link_service() < 0) ESP_LOGW(TAG, "空闲时 MQTT 断了，60 s 内重连");
            }
        } else if (t - t_retry >= 60000000) {
            t_retry = t;
            link_up(1);
        }

        led_idle(now_us() < armed_until, ct_link_is_open());
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

#else   /* STIM_TEST == 0：生产固件里什么都没有 */

void stim_test_start(void) {}
void stim_test_add_status(cJSON *o) { (void)o; }
void stim_test_add_round(cJSON *o) { (void)o; }

#endif /* STIM_TEST */
