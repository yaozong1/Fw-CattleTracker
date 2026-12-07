#ifndef GNSS_MODULE_H
#define GNSS_MODULE_H

#include <stdint.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// GNSS位置信息结构
typedef struct {
    bool   valid;     // 数据是否有效
    double lat_deg;   // 十进制度，北正南负
    double lon_deg;   // 十进制度，东正西负
    double spd_kn;    // 节
    double crs_deg;   // 航向角
    char   time_utc[16]; // hhmmss.sss（原样保存）
    char   date_utc[8];  // ddmmyy（RMC 字段 9，原样保存）
} gnss_location_t;

// GNSS状态变量（只读）
extern volatile bool  gnss_has_fix;
extern volatile int   gnss_fix_q;
extern volatile int   gnss_dim;
extern volatile int   gnss_sats;
extern volatile float gnss_hdop;
extern volatile float gnss_alt_m;
extern volatile bool  gnss_alt_valid;
extern volatile bool  gnss_rmc_valid;
extern volatile bool  gnss_seen_rmc;
extern volatile bool  gnss_seen_gga;
extern volatile bool  gnss_seen_gsa;

// GNSS位置数据
extern gnss_location_t gnss_last_location;

/* 一个 GGA 历元：坐标和定位质量来自同一句 GGA，保证配套（2026-11-27）。
 * 以前坐标取自 RMC、HDOP/卫星数取自「最近一句 GGA」，两者可能差一秒，
 * 而且 RMC 已经 A 时 GGA 可能还是 0 颗卫星（#48 跳点）。 */
typedef struct {
    uint32_t seq;          /* 每解析一句 GGA +1（0 = 还没收到过） */
    char     time_utc[16]; /* hhmmss.ss */
    bool     has_pos;      /* GGA 里有经纬度 */
    double   lat_deg;
    double   lon_deg;
    int      fixq;         /* 0 无效 / 1 GPS / 2 差分 / 4,5 RTK / 6 推算 */
    int      sats;
    float    hdop;         /* 没定位时模组给 99.99 */
    bool     alt_valid;
    float    alt_m;
    float    epe_h;        /* 模组估计的水平误差（$PQTMEPE 2D，米）；-1 = 没有（2.5 s 内没收到） */
    float    epe_v;        /* 模组估计的垂直误差（$PQTMEPE Down，米）；-1 = 没有 */
} gnss_gga_epoch_t;

/* 拷贝最新一句 GGA（gnss_task 在别的任务里写，这里加锁拷贝）。没收到过返回 false */
bool gnss_get_gga_epoch(gnss_gga_epoch_t *out);
/* RMC 模式字段（NMEA 2.3+，第 12 个字段）：'A' 自主 'D' 差分 'E' 推算 'N' 无效，0 = 没有这个字段 */
extern volatile char gnss_rmc_mode;
extern gnss_location_t gnss_saved_location;

/* ---- 逐星数据（GSV + GSA，2026-11-30，GNSS 诊断用）----
 * sys：1 GPS  2 GLONASS  3 Galileo  4 北斗  5 QZSS  6 NavIC  0 未知
 * 每个星座的 GSV 一组收齐才更新这个星座的条目；used 取该星座最近一句 GSA 的卫星列表。 */
typedef struct {
    uint8_t sys;
    uint8_t prn;
    int8_t  elev;      /* 度，-1 = 模组没给 */
    uint16_t az;       /* 度，0xFFFF = 模组没给 */
    uint8_t cn0;       /* dB-Hz，0 = 没跟踪上 */
    bool    used;      /* 在最近一句 GSA 的解算列表里 */
} gnss_sat_t;

#define GNSS_MAX_SATS 64

/* 拷贝当前逐星表，返回条目数。gsv_seq 每收齐一组 GSV +1（0 = 从没收到过 GSV） */
int  gnss_get_sats(gnss_sat_t *out, int max, uint32_t *gsv_seq);
/* GSA 里的 PDOP / VDOP（0 = 没收到）。VDOP 对应海拔误差 */
extern volatile float gnss_pdop;
extern volatile float gnss_vdop;
/* ---- $PQTMEPE：模组估计的定位误差（2026-12-01） ----
 * 模组默认不输出。gnss_wake_from_standby2() 里置位，gnss_task 收到第一句有效 NMEA
 * （模组已经起来）后发 $PQTMCFGMSGRATE,W,PQTMEPE,1,2 打开（V2，每次定位一句），
 * 3 s 没收到 EPE 就重发，最多 3 次。Backup 不保证保留配置，所以每次唤醒都发。 */
void gnss_request_epe(void);
/* 上电以来收到的 $PQTMEPE 句数（0 = 模组没回 / 不支持） */
extern volatile uint32_t gnss_epe_count;

/* 校验和不对被丢掉的 NMEA 句数（上电以来） */
extern volatile uint32_t gnss_bad_cs;

// GNSS控制函数
void gnss_enable(bool on);
void gnss_reset_assert(void);
void gnss_reset_release(void);

// GNSS状态管理
void gnss_reset_state_for_ttff(void);
void gnss_log_fix_summary_if_changed(void);
void gnss_report_ttff_if_needed(void);

// GNSS通信函数
void gnss_send_nmea(const char* sentence);
// 发送 $<body>*<校验和>\r\n，body 不含 '$'、'*' 和校验和
void gnss_send_nmea_cs(const char* body);

// 低功耗协议探测：让模组自己说明它认哪套命令（约 40 秒，结果打在串口）
// 调用前 gnss_init() 必须已执行、gnss_task 必须已在运行
void gnss_lp_probe_run(void);

// 使能星历自动存 Flash（CFG-EPHSAVE），Backup 唤醒后才能热启动
bool gnss_enable_ephemeris_save(void);
void gnss_send_ubx(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t len);
void gnss_send_quectel_bin(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t len);

/* 星座设置 CFG-NAVSAT（掩码：bit0 GPS, bit1 GLONASS, bit2 北斗 B1I, bit4 Galileo, bit5 QZSS,
 * bit6 SBAS, bit14 北斗 B1C）。只改模组内存，不存 Flash。gnss_task 必须在跑 */
bool gnss_navsat_get(uint32_t *mask, uint32_t timeout_ms);
bool gnss_navsat_set(uint32_t mask);
bool gnss_navsat_get_retry(uint32_t *mask, int tries);   /* 读不到隔 1 s 重试 */
bool gnss_cfg_save(void);                               /* CFG-CFG：所有设置存进模组 Flash */
bool gnss_navsat_set_save(uint32_t mask);               /* 设星座 + 保存 */
void gnss_navsat_ensure(uint32_t want);                 /* 冷启动检查：不对就改回来并保存 */

// GNSS低功耗管理
bool gnss_enter_standby2(void);

/* 跳过轮次专用：先探测 GNSS_STANDBY_PROBE_MS，确认模组没在输出就直接返回，
 * 省掉 gnss_enter_standby2() 那套「1s 测速 + 发命令 + 2s 验证静默」（约 4 s）。
 * 探测到还在输出，说明它不知怎么醒了 —— 退回走完整流程，不会漏放回 Backup。 */
bool gnss_ensure_standby_fast(void);
bool gnss_wake_from_standby2(void);
bool gnss_enter_backup_via_cfg(void);
void gnss_exit_backup_via_reset(void);
bool gnss_wait_for_quiet2(uint32_t quiet_ms, uint32_t timeout_ms);
bool gnss_wait_for_activity2(uint32_t timeout_ms);

// GNSS解析函数
void gnss_parse_and_log_rmc(const char* nmea);
void gnss_parse_and_log_gga(const char* nmea);
void gnss_parse_and_log_gsa(const char* nmea);
void gnss_parse_gsv(const char* nmea);

// GNSS任务
void gnss_task_stop_request(void);   // 让 gnss_task 自行退出（调试保持模式）
void gnss_task(void* pv);

// GNSS初始化
void gnss_init(void);

#endif // GNSS_MODULE_H