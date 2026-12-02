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
 * 判定（MQTT_PROTOCOL.md §5.4）：
 *   d > U          safe      安全
 *   0 < d <= U     near      靠近边界，只记录
 *   -U <= d <= 0   suspect   疑似出界，不动作
 *   d < -U         连续 n_confirm 个点 → alarm；单点 d < -2U 直接 alarm（快速通道）
 *   alarm 中：连续 n_confirm 个点 d > U 才解除（滞回）
 * ====================================================================== */

#define FENCE_MAX_PTS      32
#define FENCE_FAST_FACTOR  2        /* 快速通道：单点超过 2U 直接确认。写死，服务器改不了 */
#define FENCE_MAX_EXTENT_M 20000.0  /* 任一顶点离第一个顶点不超过 20 km */
#define FENCE_MIN_AREA_M2  100.0    /* 面积至少 100 m²（防止退化成一条线） */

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
    uint8_t out_cnt;    /* 连续 d < -U 的点数（未报警时） */
    uint8_t in_cnt;     /* 连续 d > U 的点数（报警中） */
    uint8_t _pad;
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

/* 喂一个有效定位点的距离，推进状态机 */
fence_step_t fence_sm_step(fence_sm_t *sm, double d_m, uint16_t u_m, uint8_t n_confirm);

/* 有确认在进行中：疑似出界，或报警中已有点回到界内。下一轮醒来要强制定位 */
bool fence_sm_need_fix(const fence_sm_t *sm);

const char *fence_st_str(fence_st_t st);

#endif /* FENCE_LOGIC_H */
