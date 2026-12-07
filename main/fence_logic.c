#include "fence_logic.h"

#include <math.h>
#include <stddef.h>

#define DEG2RAD   (3.14159265358979323846 / 180.0)
#define M_PER_DEG 111320.0

typedef struct { double x, y; } xy_t;

/* 以 o 为原点的等距投影（米） */
static xy_t proj(const fence_pt_t *o, double lat, double lng)
{
    double lat0 = o->lat_e7 * 1e-7, lng0 = o->lng_e7 * 1e-7;
    double dl = lng - lng0;
    if (dl > 180.0)  dl -= 360.0;     /* 跨 180° 经线 */
    if (dl < -180.0) dl += 360.0;
    xy_t r = { dl * cos(lat0 * DEG2RAD) * M_PER_DEG, (lat - lat0) * M_PER_DEG };
    return r;
}

static xy_t vtx(const fence_pt_t *p, int i)
{
    return proj(&p[0], p[i].lat_e7 * 1e-7, p[i].lng_e7 * 1e-7);
}

static double cross(xy_t o, xy_t a, xy_t b)
{
    return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
}

/* 两条线段是否相交（含端点接触、共线重叠） */
static bool on_seg(xy_t a, xy_t b, xy_t q)
{
    return fmin(a.x, b.x) - 1e-9 <= q.x && q.x <= fmax(a.x, b.x) + 1e-9 &&
           fmin(a.y, b.y) - 1e-9 <= q.y && q.y <= fmax(a.y, b.y) + 1e-9;
}

static int sgn(double v) { return (v > 1e-9) - (v < -1e-9); }

static bool seg_x(xy_t a, xy_t b, xy_t c, xy_t d)
{
    int d1 = sgn(cross(c, d, a)), d2 = sgn(cross(c, d, b));
    int d3 = sgn(cross(a, b, c)), d4 = sgn(cross(a, b, d));
    if (d1 * d2 < 0 && d3 * d4 < 0) return true;
    if (d1 == 0 && on_seg(c, d, a)) return true;
    if (d2 == 0 && on_seg(c, d, b)) return true;
    if (d3 == 0 && on_seg(a, b, c)) return true;
    if (d4 == 0 && on_seg(a, b, d)) return true;
    return false;
}

const char *fence_poly_check(const fence_pt_t *p, int n)
{
    if (n < 3 || n > FENCE_MAX_PTS) return "poly must have 3-32 points";
    for (int i = 0; i < n; ++i) {
        if (p[i].lat_e7 < -900000000 || p[i].lat_e7 > 900000000 ||
            p[i].lng_e7 < -1800000000 || p[i].lng_e7 > 1800000000) {
            return "poly point out of range";
        }
    }
    double area2 = 0.0;
    for (int i = 0; i < n; ++i) {
        xy_t a = vtx(p, i), b = vtx(p, (i + 1) % n);
        if (hypot(a.x, a.y) > FENCE_MAX_EXTENT_M) return "poly larger than 20 km";
        if (hypot(b.x - a.x, b.y - a.y) < 0.5) return "poly has duplicate points";
        area2 += a.x * b.y - b.x * a.y;
    }
    if (fabs(area2) / 2.0 < FENCE_MIN_AREA_M2) return "poly area too small";
    /* 不相邻的边两两不能相交 */
    for (int i = 0; i < n; ++i) {
        xy_t a = vtx(p, i), b = vtx(p, (i + 1) % n);
        for (int j = i + 1; j < n; ++j) {
            if (j == i + 1 || (i == 0 && j == n - 1)) continue;   /* 相邻边共享顶点 */
            xy_t c = vtx(p, j), d = vtx(p, (j + 1) % n);
            if (seg_x(a, b, c, d)) return "poly is self-intersecting";
        }
    }
    return NULL;
}

/* 点到线段距离 */
static double seg_dist(xy_t q, xy_t a, xy_t b)
{
    double vx = b.x - a.x, vy = b.y - a.y;
    double L2 = vx * vx + vy * vy;
    double t = L2 > 0 ? ((q.x - a.x) * vx + (q.y - a.y) * vy) / L2 : 0.0;
    if (t < 0) t = 0;
    if (t > 1) t = 1;
    return hypot(q.x - (a.x + t * vx), q.y - (a.y + t * vy));
}

double fence_signed_dist_m(const fence_pt_t *p, int n, double lat, double lng)
{
    xy_t q = proj(&p[0], lat, lng);
    bool inside = false;
    double dmin = INFINITY;
    for (int i = 0, j = n - 1; i < n; j = i++) {
        xy_t a = vtx(p, i), b = vtx(p, j);
        /* 射线法 */
        if ((a.y > q.y) != (b.y > q.y)) {
            double x = a.x + (q.y - a.y) * (b.x - a.x) / (b.y - a.y);
            if (q.x < x) inside = !inside;
        }
        double d = seg_dist(q, a, b);
        if (d < dmin) dmin = d;
    }
    return inside ? dmin : -dmin;
}

float fence_margin_m(float t)
{
    if (t < FENCE_MARGIN_T1_S) return FENCE_MARGIN_M0;
    if (t < FENCE_MARGIN_T2_S) return FENCE_MARGIN_M1;
    if (t < FENCE_MARGIN_T3_S) return FENCE_MARGIN_M2;
    if (t < FENCE_MARGIN_T4_S) return FENCE_MARGIN_M3;
    return FENCE_MARGIN_M4;
}

/* 不在报警时，按距离分区（W 管围栏内；W = 0 时退回用 U） */
static fence_st_t zone(double d, const fence_params_t *p)
{
    double w = p->w_m ? p->w_m : p->u_m;
    if (d > w)    return FENCE_ST_SAFE;
    if (d > 0)    return FENCE_ST_NEAR;
    return FENCE_ST_SUSPECT;
}

void fence_sm_clear_counts(fence_sm_t *sm)
{
    sm->out_cnt = 0;
    sm->in_cnt = 0;
}

static void enter_alarm(fence_sm_t *sm, fence_step_t *r, uint32_t now_s)
{
    sm->out_cnt = 0;
    sm->in_cnt = 0;
    sm->st = FENCE_ST_ALARM;
    sm->alarm_t0 = now_s;
    r->entered_alarm = true;
}

static void leave_alarm(fence_sm_t *sm, fence_step_t *r, double d, const fence_params_t *p)
{
    sm->out_cnt = 0;
    sm->in_cnt = 0;
    sm->st = zone(d, p);
    r->left_alarm = true;
}

fence_step_t fence_sm_step(fence_sm_t *sm, double d, const fence_params_t *p, uint32_t now_s)
{
    fence_step_t r = { .before = (fence_st_t)sm->st };
    uint8_t n = p->n_confirm < 1 ? 1 : p->n_confirm;
    double u = p->u_m, m = p->margin_m;

    if (sm->st == FENCE_ST_ALARM) {
        sm->out_cnt = 0;
        if (d > u) {
            leave_alarm(sm, &r, d, p);                     /* 快速通道：一个点深入超过 U */
        } else if (d > m) {
            if (sm->in_cnt < 255) sm->in_cnt++;
            if (sm->in_cnt >= n) leave_alarm(sm, &r, d, p);
        } else {
            sm->in_cnt = 0;                                /* 分不清 / 还在外面：重新数 */
        }
    } else {
        sm->in_cnt = 0;
        if (d < -(double)FENCE_FAST_FACTOR * u) {
            enter_alarm(sm, &r, now_s);
        } else if (d < -u) {
            if (++sm->out_cnt >= n) enter_alarm(sm, &r, now_s);
            else                    sm->st = FENCE_ST_SUSPECT;
        } else {
            sm->out_cnt = 0;
            sm->st = zone(d, p);
        }
    }
    r.after = (fence_st_t)sm->st;
    return r;
}

fence_step_t fence_watch_step(fence_sm_t *sm, double d, const fence_params_t *p, uint8_t confirm_s, uint32_t now_s)
{
    fence_step_t r = { .before = (fence_st_t)sm->st };
    if (confirm_s < 1) confirm_s = 1;
    double u = p->u_m, m = p->margin_m;

    if (sm->st == FENCE_ST_ALARM) {
        sm->out_cnt = 0;
        if (d > u) {
            leave_alarm(sm, &r, d, p);
        } else if (d > m) {
            if (sm->in_cnt < 255) sm->in_cnt++;
            if (sm->in_cnt >= confirm_s) leave_alarm(sm, &r, d, p);
        } else {
            sm->in_cnt = 0;
        }
    } else {
        sm->in_cnt = 0;
        if (d < -u) {
            enter_alarm(sm, &r, now_s);
        } else if (d < -m) {
            if (sm->out_cnt < 255) sm->out_cnt++;
            if (sm->out_cnt >= confirm_s) enter_alarm(sm, &r, now_s);
            else                          sm->st = FENCE_ST_SUSPECT;
        } else {
            sm->out_cnt = 0;
            sm->st = zone(d, p);
        }
    }
    r.after = (fence_st_t)sm->st;
    return r;
}

bool fence_sm_need_fix(const fence_sm_t *sm)
{
    return sm->st == FENCE_ST_SUSPECT || (sm->st == FENCE_ST_ALARM && sm->in_cnt > 0);
}

const char *fence_st_str(fence_st_t st)
{
    switch (st) {
        case FENCE_ST_SAFE:    return "safe";
        case FENCE_ST_NEAR:    return "near";
        case FENCE_ST_SUSPECT: return "suspect";
        case FENCE_ST_ALARM:   return "alarm";
        default:               return "none";
    }
}

const char *fence_sm_label(const fence_sm_t *sm)
{
    if (sm->st == FENCE_ST_ALARM && sm->in_cnt > 0) return "returning";
    return fence_st_str((fence_st_t)sm->st);
}
