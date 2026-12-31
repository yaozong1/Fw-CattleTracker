#ifndef CT_PROTO_H
#define CT_PROTO_H

#include "gnss_module.h"
#include <stdint.h>
#include <stdbool.h>
#include <time.h>

/* ================= ct/v1 协议层（MQTT_PROTOCOL.md） =================
 * 一次上报 = 一次连接：连网 → 连 broker → status(retained) → telemetry → 断开。
 * 第二步会在 status 之前插入「订阅下行 + 等 retained + 应用」。
 * ================================================================== */

typedef enum {
    CT_REASON_NONE = 0,
    CT_REASON_BOOT,
    CT_REASON_MOTION,
    CT_REASON_HEARTBEAT,
    CT_REASON_MANUAL,
    CT_REASON_FENCE,          /* 围栏状态变了：出界报警 / 开始回来（returning）/ 解除（协议 v1.1） */
    CT_REASON_ALARM,          /* 报警期间的定期位置（0.6.2：在动 30 s / 静止 10 min / 电池低 5 min） */
    CT_REASON_STIM_TEST,      /* 只有 STIM_TEST 测试固件：一轮电击测试的结果（telemetry.stim_test） */
    CT_REASON_LOW_BAT,        /* V1.1：电池低于 CT_LOWBAT_NET_V，之后不再联网（回升到 CT_LOWBAT_EXIT_V 恢复） */
    CT_REASON_STIM,           /* 0.8.0：放了一次电（干跑固件里是「本来会放」），明细 telemetry.stim_ev */
    CT_REASON_STIM_SUP,       /* 0.8.0：放电前检查没过，没放（stim_ev.why） */
    CT_REASON_ESCAPE,         /* 0.8.0：这次出界已放满 max_ev 次，停止电击 */
} ct_reason_t;

/* 0.8.0：电击事件明细（reason = stim / stim_sup / escape 时带，FENCE_LOGIC.md §11） */
typedef struct {
    bool        has;
    uint8_t     n;            /* 这次出界已放几次（含这次） */
    uint16_t    day_n;        /* 最近 24 h 几次 */
    uint8_t     pulses;       /* 计划几发 */
    uint8_t     shots;        /* 实际打了几发（干跑 0） */
    int32_t     chg_us[10];   /* 每发充电时间 µs，-1 = 超时 / 没打 */
    float       d_m;          /* 到边界距离（负 = 界外） */
    float       dd_m;         /* d 最近 5 s 的变化（负 = 往外走）；NAN = 不知道 */
    bool        dry;          /* 干跑固件 */
    char        why[20];      /* 原因代码，"" = 正常 */
} ct_stim_ev_t;

typedef struct {
    ct_reason_t reason;
    bool        gnss_tried;   /* 本轮尝试过定位（没尝试 = 心跳配置成不开 GNSS） */
    bool        fix_ok;       /* 本轮拿到了合格的定位；位置和质量取自下面的 fix（同一句 GGA） */
    float       ttff_s;       /* 本轮从唤醒 GNSS 到「接受定位」的秒数 */
    gnss_gga_epoch_t fix;     /* fix_ok 时：被接受的那一秒的 GGA（坐标、卫星数、HDOP、海拔） */
    const char *act_event;    /* "motion" / "still" / "doubt"，NULL = 不带 act */
    int         act_mg;       /* -1 = 本轮没采样 */
    int         still_min;    /* -1 = 开机以来还没判定过 motion，不带这个字段 */
    float       vbat;         /* 伏，模组上电前的空载读数 */
    uint32_t    fix_mono_s;   /* fix_ok 时：拿到这个定位的时刻（ct_mono_s）。换围栏时用它重判，太旧就不用 */
    float       fix_s;        /* 0.5.6：上报的这个点是 GNSS 唤醒后第几秒的，< 0 = 不带 */
    bool        ext;          /* 0.5.6：这个点是延长定位（最后几秒的中位位置） */
    ct_stim_ev_t stim_ev;     /* 0.8.0：电击事件明细（has = false 不带） */
} ct_report_t;

/* ---- 时间 ----
 * 系统时间一旦校准（GNSS 或模组网络时间）就 settimeofday，深睡期间 RTC 继续走，
 * 之后没有定位的轮次也能给出 ts（ts_src = "rtc"）。
 * 间隔计算（心跳、动作限频）用 ct_mono_s()：校时造成的跳变已扣除，单调递增。 */
uint32_t    ct_mono_s(void);
bool        ct_time_from_gnss(void);   /* 本轮有 RMC 日期+时间时调用 */
time_t      ct_time_now(const char **src_out);

/* 只在 P1 的周期任务 / 手动上报里调用。模组必须已经开机。
 * 返回 true = status 和 telemetry 都发出去了。 */
bool        ct_report(const ct_report_t *r);

/* 只发一条 status（GNSS 诊断开始 / 结束时用）。模组必须已经开机 */
bool        ct_publish_status(void);

/* 0.6.2 长连接（在线待命），只在后台上报任务里用：见 ct_proto.c */
bool        ct_link_open(void);
bool        ct_link_is_open(void);
bool        ct_link_publish(const ct_report_t *r, uint32_t *seq);   /* *seq = 0 时取新序号 */
int         ct_link_service(void);                                  /* 读下行；-1 = 连接断了 */
void        ct_link_close(void);
bool        ct_link_send_status(void);                              /* 长连接上补发一条 status（STIM_TEST 用） */

const char *ct_reason_str(ct_reason_t r);

#endif /* CT_PROTO_H */
