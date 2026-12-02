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

    /* 状态机：U=30, N=2 */
    fence_sm_t sm = {0};
    fence_step_t r;
    r = fence_sm_step(&sm, 100, 30, 2); CHECK(r.after == FENCE_ST_SAFE, "safe");
    r = fence_sm_step(&sm, 20, 30, 2);  CHECK(r.after == FENCE_ST_NEAR, "near");
    r = fence_sm_step(&sm, -10, 30, 2); CHECK(r.after == FENCE_ST_SUSPECT && fence_sm_need_fix(&sm), "suspect");
    r = fence_sm_step(&sm, -40, 30, 2); CHECK(r.after == FENCE_ST_SUSPECT && !r.entered_alarm, "1st beyond -U");
    r = fence_sm_step(&sm, -20, 30, 2); CHECK(r.after == FENCE_ST_SUSPECT && sm.out_cnt == 0, "chain broken");
    r = fence_sm_step(&sm, -40, 30, 2); CHECK(!r.entered_alarm, "1/2");
    r = fence_sm_step(&sm, -45, 30, 2); CHECK(r.entered_alarm && r.after == FENCE_ST_ALARM, "confirm");
    CHECK(!fence_sm_need_fix(&sm), "alarm no pending");
    r = fence_sm_step(&sm, 10, 30, 2);  CHECK(r.after == FENCE_ST_ALARM && sm.in_cnt == 0, "in but < U: stay");
    r = fence_sm_step(&sm, 40, 30, 2);  CHECK(r.after == FENCE_ST_ALARM && fence_sm_need_fix(&sm), "1/2 release");
    r = fence_sm_step(&sm, -5, 30, 2);  CHECK(r.after == FENCE_ST_ALARM && sm.in_cnt == 0, "release chain broken");
    r = fence_sm_step(&sm, 40, 30, 2);
    r = fence_sm_step(&sm, 50, 30, 2);  CHECK(r.left_alarm && r.after == FENCE_ST_SAFE, "released");
    r = fence_sm_step(&sm, -61, 30, 2); CHECK(r.entered_alarm, "fast path");
    fence_sm_t s1 = {0};
    r = fence_sm_step(&s1, -31, 30, 1); CHECK(r.entered_alarm, "N=1");

    printf(fails ? "%d FAILED\n" : "ALL PASS\n", fails);
    return fails != 0;
}
