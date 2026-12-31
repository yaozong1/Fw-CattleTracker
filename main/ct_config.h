#ifndef CT_CONFIG_H
#define CT_CONFIG_H

#include <stdint.h>
#include <stdbool.h>
#include "fence_logic.h"

/* ================= 运行配置 + 下行（MQTT_PROTOCOL.md §5） =================
 * 服务器经 retained topic 下发：
 *   ct/v1/{id}/config     运行参数（ct_cfg_t）
 *   ct/v1/{id}/stim       本机刺激许可
 *   ct/v1/all/stim        全群总闸
 *   ct/v1/{id}/diag       GNSS 诊断（一次性命令，见 hardware_config.h 的 CT_GNSS_DIAG）
 *   ct/v1/{id}/fence_ver、ct/v1/all/fence_ver   围栏版本号（每次连网都订阅，十几字节）
 *   ct/v1/{id}/fence、ct/v1/all/fence           围栏内容（只在版本号变了时才订阅，见 §5.4）
 * 每次连网收到后整条校验，通过才应用并存 NVS（namespace "ct"，key "dl"），
 * 版本号经 status.applied 回报；拒收的原因经 status.err 回报。
 *
 * 业务代码一律通过 ct_cfg() 取参数。新配置在下一轮生效（本轮的睡眠时长在收到之前就算好了）。
 *
 * ★ 刺激许可只是"许可"：本模块没有、也不会调用任何放电函数。
 * ====================================================================== */

typedef struct {
    uint32_t ver;              /* 已生效的下发版本，0 = 固件默认 */
    uint16_t heartbeat_min;    /* 最长沉默时间 */
    uint16_t motion_min_s;     /* 两次 motion 上报的最小间隔 */
    uint16_t check_s;          /* 轮询方式下多久醒来看一次加速度计 */
    uint16_t fix_timeout_s;    /* motion / boot / manual 的定位超时 */
    uint16_t hb_fix_timeout_s; /* heartbeat 的定位超时，0 = 心跳不开 GNSS */
    uint16_t motion_th_mg;     /* 运动判定门限 */
} ct_cfg_t;

typedef enum {
    CT_DL_CONFIG = 0,
    CT_DL_STIM,
    CT_DL_ALL_STIM,
    CT_DL_DIAG,
    CT_DL_FENCE_VER,
    CT_DL_ALL_FENCE_VER,
    CT_DL_FENCE,
    CT_DL_ALL_FENCE,
} ct_dl_topic_t;

/* 最近一次被拒收的下行（status.err）。深睡保留，断电清空 */
typedef struct {
    bool     has;
    char     topic[16];        /* "config" / "stim" / "all/stim" / "all/fence_ver" ... */
    uint32_t ver;
    char     reason[64];
} ct_dl_err_t;

/* 开机时调用一次（NVS 已由 devid_init 初始化）：从 NVS 读出已生效的下行 */
void ct_cfg_load(void);

const ct_cfg_t *ct_cfg(void);

/* 处理一条下行。len = 0 表示 retained 被清空（恢复默认 / 许可关闭）。 */
void ct_downlink_apply(ct_dl_topic_t t, const char *payload, int len);

uint32_t ct_stim_ver(void);
uint32_t ct_all_stim_ver(void);
bool     ct_stim_enabled(void);       /* 本机开关 */
bool     ct_stim_effective(void);     /* 本机开关 AND 全群总闸（总闸没收到过 = 不拦截） */
bool     ct_all_stim_enabled(void);   /* 全群总闸（没收到过 = true，不拦截） */

/* 电击参数（0.8.0，随 ct/v1/{id}/stim 下发，FENCE_LOGIC.md §11.3）。没下发过 = 固件默认 */
typedef struct {
    uint8_t  warn_s;       /* 确认出界后先警告几秒 */
    uint8_t  pulses;       /* 每次几发 */
    uint8_t  max_ev;       /* 每次出界最多几次 */
    uint8_t  gap_s;        /* 两次检查之间几秒 */
    uint16_t day_max;      /* 滚动 24 h 上限 */
} ct_stim_params_t;
const ct_stim_params_t *ct_stim_params(void);
const ct_dl_err_t *ct_last_err(void);

/* ---- GNSS 诊断（一次性命令） ----
 * 收到新版本的 diag 只是「挂起」，由周期任务在本轮上报之后取走执行。
 * 开始执行前调 ct_diag_mark_started() 把版本号存进 NVS：同一个版本以后再收到都忽略，
 * 诊断中途复位也不会再跑一遍。 */
typedef struct {
    uint32_t ver;
    uint16_t minutes;         /* mode 0：诊断时长 */
    uint8_t  mode;            /* 0 = 普通诊断  1 = 星座对比实验 */
    uint8_t  n_setups;        /* mode 1：要比较的配置个数 1–3 */
    char     setups[4];       /* mode 1：'A'–'D'（见 CT_EXP_SETUPS） */
    uint8_t  cycles;          /* mode 1：轮数 */
    uint16_t gap_s;           /* mode 1：每次 Backup 睡多久（0.5.6，默认 CT_EXP_GAP_S） */
} ct_diag_req_t;
bool     ct_diag_pending(ct_diag_req_t *req);
void     ct_diag_mark_started(uint32_t ver);
uint32_t ct_diag_ver(void);           /* 最近一次开始执行的版本，0 = 没做过 */

/* ---- 电子围栏（协议 §5.4） ----
 * 单只（{id}）和全群（all）各存一份。生效规则：
 *   单只 = 多边形 → 用单只的；单只 = 关闭 → 这只不参与围栏；
 *   单只没收到过 / "use":"all" → 用全群的（全群也没有或关闭 → 无围栏）。 */
typedef enum {
    CT_FENCE_UNSET = 0,        /* 从没收到过 */
    CT_FENCE_INHERIT,          /* 只用于单只："use":"all" */
    CT_FENCE_OFF,              /* "enabled": false */
    CT_FENCE_POLY,             /* 有效的多边形 */
} ct_fence_mode_t;

typedef struct {
    uint32_t   magic;
    uint32_t   ver;            /* 已生效的版本，0 = 没收到过 */
    uint8_t    mode;           /* ct_fence_mode_t */
    uint8_t    n_confirm;
    uint16_t   u_m;
    uint8_t    npts;
    uint8_t    _pad[3];
    fence_pt_t pts[FENCE_MAX_PTS];
    /* 0.5.6 加在末尾：旧版 NVS 里的围栏（没有这两项）读出来补默认值 */
    uint16_t   w_m;            /* 边界附近延长定位的范围（米），0 = 不延长 */
    uint16_t   ext_s;          /* 0.6.0 起不用（延长定位去掉了），只为 NVS 布局保留，恒为 0 */
} ct_fence_t;

uint32_t ct_fence_ver(void);          /* 单只已生效的版本 */
uint32_t ct_all_fence_ver(void);      /* 全群已生效的版本 */

/* 本次连网收到的 fence_ver 和已生效的不一样（且这个版本没被拒收过）→ 要去拉对应的 fence */
void     ct_fence_fetch_needed(bool *id, bool *all);

/* 当前生效的围栏。没有（或被关闭）返回 NULL。src_out = "id" / "all" */
const ct_fence_t *ct_fence_effective(const char **src_out);

/* 当前生效围栏的标识（来源 + 版本），变了就要重置判定状态。无围栏 = 0 */
uint32_t ct_fence_key(void);

/* 围栏数据 + 判定状态的锁（递归）：后台上报任务收下行（换围栏）的同时，
 * 警戒模式每秒在判定。apply 下行和 fence_run 的公开函数都在锁里做。 */
void ct_fence_lock(void);
void ct_fence_unlock(void);

#endif /* CT_CONFIG_H */
