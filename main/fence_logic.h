#ifndef FENCE_LOGIC_H
#define FENCE_LOGIC_H

#include <stdint.h>
#include <stdbool.h>

/* ================= 电子围栏：几何 + 判定状态机（纯函数） =================
 * 不碰硬件、不碰 NVS / RTC，PC 上能直接编译测试（tools/fence_hosttest.c）。
 * 存储和下行在 ct_config.c，运行时状态和 LED 在 fence_run.c。
 *
 * 距离 d（米）：到多边形边界的最短距离，界内为正、界外为负。
 * 坐标换算：以第一个顶点为原点做等距投影（x 东、y 北），20 km 以内误差 < 0.1 %。
 *
 * 判定（详细见 FENCE_LOGIC.md，0.6.0）：
 *   状态：safe（d > W）/ near（0 < d <= W）/ suspect（d <= 0，未确认）/ alarm / returning
 *   余量 m(t)：随 GNSS 已开时间缩小的误差估计（fence_margin_m）
 *   快照（每次只有一个点，fence_sm_step）：
 *     出界：连续 n_confirm 个点 d < -U，或单点 d < -2U
 *     回来：连续 n_confirm 个点 d > m，或单点 d > U
 *   警戒（GNSS 一直开、每秒一次，fence_watch_step）：
 *     出界：连续 confirm_s 秒 d < -m，或 d < -U
 *     回来：连续 confirm_s 秒 d > +m，或 d > U
 *   防来回跳靠线两边的余量空档（0.5.6 的「最短报警 60 s」已去掉）。
 * ====================================================================== */

#define FENCE_MAX_PTS      32
#define FENCE_FAST_FACTOR  2        /* 快速通道：单点超过 2U 直接确认。写死，服务器改不了 */
#define FENCE_MAX_EXTENT_M 20000.0  /* 任一顶点离第一个顶点不超过 20 km */
#define FENCE_MIN_AREA_M2  100.0    /* 面积至少 100 m²（防止退化成一条线） */

/* 余量表 m(t)：GNSS 已开 t 秒时位置可能偏多少（米）。依据 12-03 夜间 / 12-04 天台实验的最差值，偏保守；
 * 那两次唤醒前只睡了 60 s，空旷地 + 长间隔实验后再收紧。 */
#ifndef FENCE_MARGIN_T1_S
#define FENCE_MARGIN_T1_S   30
#define FENCE_MARGIN_T2_S   60
#define FENCE_MARGIN_T3_S   120
#define FENCE_MARGIN_T4_S   240
#define FENCE_MARGIN_M0     12.0f   /* t < T1 */
#define FENCE_MARGIN_M1     10.0f   /* T1 <= t < T2 */
#define FENCE_MARGIN_M2     8.0f    /* T2 <= t < T3 */
#define FENCE_MARGIN_M3     6.0f    /* T3 <= t < T4 */
#define FENCE_MARGIN_M4     3.0f    /* t >= T4 */
#endif

typedef struct {
    int32_t lat_e7;     /* 度 × 1e7 */
    int32_t lng_e7;
} fence_pt_t;

typedef enum {
    FENCE_ST_NONE = 0,  /* 没有围栏 / 还没判断过 */
    FENCE_ST_SAFE,
    FENCE_ST_NEAR,
    FENCE_ST_SUSPECT,
    FENCE_ST_ALARM,
} fence_st_t;

/* 状态机的全部状态（调用方决定放 RTC 还是 NVS） */
typedef struct {
    uint8_t st;         /* fence_st_t */
    uint8_t out_cnt;    /* 未报警时：连续出界的点数（快照）/ 秒数（警戒） */
    uint8_t in_cnt;     /* 报警中：连续回到线内超过余量的点数（快照）/ 秒数（警戒） */
    uint8_t _pad;
    uint32_t alarm_t0;  /* 进入报警的时刻（调用方给的单调秒数） */
} fence_sm_t;

typedef struct {
    fence_st_t before;
    fence_st_t after;
    bool       entered_alarm;
    bool       left_alarm;
} fence_step_t;

/* 校验多边形：顶点数、坐标范围、范围、面积、自相交。合格返回 NULL，否则返回英文原因 */
const char *fence_poly_check(const fence_pt_t *p, int n);

/* 点到多边形的带符号距离（米），界内为正 */
double fence_signed_dist_m(const fence_pt_t *p, int n, double lat, double lng);

/* 判定参数 */
typedef struct {
    uint16_t u_m;        /* 围栏外误差缓冲 U */
    uint16_t w_m;        /* 围栏内谨慎区 W；0 = 没有谨慎区（near 退回 0 < d <= U） */
    uint8_t  n_confirm;  /* 快照：连续几个点 */
    float    margin_m;   /* 余量 m（fence_margin_m 算） */
} fence_params_t;

/* 余量表：GNSS 已开 gnss_on_s 秒时的余量（米） */
float fence_margin_m(float gnss_on_s);

/* 快照：喂一个定位点的距离。now_s = 单调秒数（记报警开始时间，给报警分段用） */
fence_step_t fence_sm_step(fence_sm_t *sm, double d_m, const fence_params_t *p, uint32_t now_s);

/* 警戒模式：每秒喂一次（最近几秒的中位位置）。confirm_s = 要连续几秒 */
fence_step_t fence_watch_step(fence_sm_t *sm, double d_m, const fence_params_t *p, uint8_t confirm_s, uint32_t now_s);

/* 换判定方式（快照 <-> 警戒）时清掉连续计数，状态不变 */
void fence_sm_clear_counts(fence_sm_t *sm);

/* 有确认在进行中：疑似出界，或报警中已有点回到界内。下一轮醒来要强制定位 */
bool fence_sm_need_fix(const fence_sm_t *sm);

const char *fence_st_str(fence_st_t st);

/* 对外显示的状态：报警中已有点回到界内 → "returning"，其余同 fence_st_str */
const char *fence_sm_label(const fence_sm_t *sm);

#endif /* FENCE_LOGIC_H */
