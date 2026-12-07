/* PC 上测试 fence_logic.c：gcc -O1 -I../main fence_hosttest.c ../main/fence_logic.c -lm && ./a.out */
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "fence_logic.h"

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

#define P(la, ln) { (int32_t)llround((la) * 1e7), (int32_t)llround((ln) * 1e7) }

int main(void)
{
    /* 约 200 m × 200 m 的方块，深圳龙岗附近 */
    const double la0 = 22.6990, ln0 = 114.2000;
    const double dla = 200.0 / 111320.0, dln = 200.0 / (111320.0 * cos(la0 * M_PI / 180));
    fence_pt_t sq[4] = { P(la0, ln0), P(la0, ln0 + dln), P(la0 + dla, ln0 + dln), P(la0 + dla, ln0) };
    CHECK(fence_poly_check(sq, 4) == NULL, "square should be ok: %s", fence_poly_check(sq, 4));

    double c = fence_signed_dist_m(sq, 4, la0 + dla / 2, ln0 + dln / 2);
    CHECK(fabs(c - 100) < 0.5, "center d=%.2f", c);
    double out50 = fence_signed_dist_m(sq, 4, la0 - 50 / 111320.0, ln0 + dln / 2);
    CHECK(fabs(out50 + 50) < 0.5, "out50 d=%.2f", out50);
    double in10 = fence_signed_dist_m(sq, 4, la0 + 10 / 111320.0, ln0 + dln / 2);
    CHECK(fabs(in10 - 10) < 0.5, "in10 d=%.2f", in10);
    /* 角外：到顶点的距离 */
    double corner = fence_signed_dist_m(sq, 4, la0 - 30 / 111320.0, ln0 - 40 / (111320.0 * cos(la0 * M_PI / 180)));
    CHECK(fabs(corner + 50) < 0.5, "corner d=%.2f", corner);

    /* 凹多边形（L 形） */
    fence_pt_t L[6] = { P(la0, ln0), P(la0, ln0 + dln), P(la0 + dla / 2, ln0 + dln),
                        P(la0 + dla / 2, ln0 + dln / 2), P(la0 + dla, ln0 + dln / 2), P(la0 + dla, ln0) };
    CHECK(fence_poly_check(L, 6) == NULL, "L ok");
    double notch = fence_signed_dist_m(L, 6, la0 + dla * 0.75, ln0 + dln * 0.75);  /* 缺口里 = 界外 */
    CHECK(notch < 0 && fabs(notch + 50) < 0.5, "notch d=%.2f", notch);

    /* 校验：自相交（蝴蝶结）、太少点、重复点、太小、太大 */
    fence_pt_t bow[4] = { P(la0, ln0), P(la0 + dla, ln0 + dln), P(la0, ln0 + dln), P(la0 + dla, ln0) };
    CHECK(fence_poly_check(bow, 4) != NULL, "bowtie must fail");
    CHECK(fence_poly_check(sq, 2) != NULL, "2 pts must fail");
    fence_pt_t dup[4] = { sq[0], sq[0], sq[2], sq[3] };
    CHECK(fence_poly_check(dup, 4) != NULL, "dup must fail");
    fence_pt_t tiny[3] = { P(la0, ln0), P(la0, ln0 + 5e-5), P(la0 + 5e-5, ln0) };  /* ~5 m 三角 */
    CHECK(fence_poly_check(tiny, 3) != NULL, "tiny must fail");
    fence_pt_t huge[3] = { P(la0, ln0), P(la0, ln0 + 0.3), P(la0 + 0.3, ln0) };
    CHECK(fence_poly_check(huge, 3) != NULL, "huge must fail");
    /* 不对称的自相交（面积不抵消）：一个方块，最后一个顶点越过对边 */
    fence_pt_t sx[5] = { P(la0, ln0), P(la0, ln0 + dln), P(la0 + dla, ln0 + dln), P(la0 + dla, ln0), P(la0 + dla / 2, ln0 + dln * 1.5) };
    CHECK(fence_poly_check(sx, 5) && strstr(fence_poly_check(sx, 5), "self"), "self-x: %s", fence_poly_check(sx, 5));
    printf("tiny: %s / huge: %s / bow: %s\n", fence_poly_check(tiny, 3), fence_poly_check(huge, 3), fence_poly_check(bow, 4));

    /* ---- 余量表 ---- */
    CHECK(fence_margin_m(5) == 12.0f && fence_margin_m(45) == 10.0f && fence_margin_m(60) == 8.0f &&
          fence_margin_m(200) == 6.0f && fence_margin_m(600) == 3.0f, "margin table");

    /* ---- 快照：U=30, W=50, N=2 ---- */
    fence_params_t P = { .u_m = 30, .w_m = 50, .n_confirm = 2, .margin_m = 12 };
    fence_sm_t sm = {0};
    fence_step_t r;
    uint32_t t = 1000;
#define STEP(smp, d) fence_sm_step((smp), (d), &P, (t += 300))
    r = STEP(&sm, 100); CHECK(r.after == FENCE_ST_SAFE, "safe (> W)");
    r = STEP(&sm, 40);  CHECK(r.after == FENCE_ST_NEAR, "near uses W: 40 m inside is near");
    r = STEP(&sm, 20);  CHECK(r.after == FENCE_ST_NEAR, "near");
    r = STEP(&sm, -10); CHECK(r.after == FENCE_ST_SUSPECT && fence_sm_need_fix(&sm), "suspect");
    r = STEP(&sm, -40); CHECK(r.after == FENCE_ST_SUSPECT && !r.entered_alarm, "1st beyond -U");
    r = STEP(&sm, -20); CHECK(r.after == FENCE_ST_SUSPECT && sm.out_cnt == 0, "chain broken");
    r = STEP(&sm, -40); CHECK(!r.entered_alarm, "1/2");
    r = STEP(&sm, -45); CHECK(r.entered_alarm && r.after == FENCE_ST_ALARM, "confirm");
    CHECK(!fence_sm_need_fix(&sm) && strcmp(fence_sm_label(&sm), "alarm") == 0, "alarm no pending");
    /* 回来要超过余量 m（12）：线内 8 m 不算 */
    r = STEP(&sm, 8);   CHECK(r.after == FENCE_ST_ALARM && sm.in_cnt == 0, "8 m inside < margin: not counted");
    r = STEP(&sm, 15);  CHECK(sm.in_cnt == 1 && strcmp(fence_sm_label(&sm), "returning") == 0, "1/2 back -> returning");
    r = STEP(&sm, 5);   CHECK(sm.in_cnt == 0 && strcmp(fence_sm_label(&sm), "alarm") == 0, "back within margin resets");
    r = STEP(&sm, 14);
    r = STEP(&sm, 16);  CHECK(r.left_alarm && r.after == FENCE_ST_NEAR, "released by 2 beyond margin");
    r = STEP(&sm, -61); CHECK(r.entered_alarm, "fast path out");
    r = STEP(&sm, 35);  CHECK(r.left_alarm && r.after == FENCE_ST_NEAR, "single point deeper than U releases (near: 35 < W)");
    /* 没有 60 s 最短报警：报警后马上回来也能解除 */
    fence_sm_t s3 = {0};
    r = fence_sm_step(&s3, -70, &P, 5000);   CHECK(r.entered_alarm, "short: alarm");
    r = fence_sm_step(&s3, 40, &P, 5005);    CHECK(r.left_alarm, "short: released 5 s later (no min alarm time)");
    /* W = 0：near 退回用 U */
    fence_params_t P0 = P; P0.w_m = 0;
    fence_sm_t s5 = {0};
    r = fence_sm_step(&s5, 40, &P0, 1); CHECK(r.after == FENCE_ST_SAFE, "W=0: 40 m is safe");
    r = fence_sm_step(&s5, 20, &P0, 2); CHECK(r.after == FENCE_ST_NEAR, "W=0: 20 m is near");
#undef STEP

    /* ---- 警戒：每秒一次，confirm 3 s，余量 3 m（收敛后） ---- */
    fence_params_t W = { .u_m = 30, .w_m = 50, .n_confirm = 2, .margin_m = 3 };
    fence_sm_t w = {0};
    uint32_t ts = 100;
#define WSTEP(d) fence_watch_step(&w, (d), &W, 3, ts++)
    r = WSTEP(20);  CHECK(r.after == FENCE_ST_NEAR, "watch near");
    r = WSTEP(-2);  CHECK(r.after == FENCE_ST_SUSPECT && w.out_cnt == 0, "watch: -2 within margin, no count");
    r = WSTEP(-4);  CHECK(w.out_cnt == 1, "watch out 1 s");
    r = WSTEP(-5);  CHECK(w.out_cnt == 2 && !r.entered_alarm, "watch out 2 s");
    r = WSTEP(-1);  CHECK(w.out_cnt == 0, "watch: back within margin resets");
    r = WSTEP(-4); r = WSTEP(-4);
    r = WSTEP(-4);  CHECK(r.entered_alarm, "watch alarm after 3 s beyond m");
    r = WSTEP(2);   CHECK(w.in_cnt == 0 && !r.left_alarm, "watch: 2 m inside < m, hold alarm");
    r = WSTEP(4);   CHECK(w.in_cnt == 1 && strcmp(fence_sm_label(&w), "returning") == 0, "watch returning");
    r = WSTEP(5);
    r = WSTEP(6);   CHECK(r.left_alarm && r.after == FENCE_ST_NEAR, "watch released after 3 s beyond m");
    r = WSTEP(-31); CHECK(r.entered_alarm, "watch fast out (< -U)");
    r = WSTEP(31);  CHECK(r.left_alarm && r.after == FENCE_ST_NEAR, "watch fast back (> U)");
    /* 线上来回：在 ±m 之内来回不改变状态 */
    for (int i = 0; i < 10; ++i) {
        r = WSTEP((i & 1) ? -2.5 : 2.5);
        CHECK(!r.entered_alarm && !r.left_alarm, "watch bounce %d", i);
    }
    /* 刚开机余量 12 m：出线 8 m 不报警 */
    fence_params_t We = W; We.margin_m = 12;
    fence_sm_t w2 = {0};
    for (int i = 0; i < 5; ++i) { r = fence_watch_step(&w2, -8, &We, 3, 200 + i); CHECK(!r.entered_alarm, "early margin: -8 no alarm"); }
#undef WSTEP

    printf(fails ? "%d FAILED\n" : "ALL PASS\n", fails);
    return fails != 0;
}
