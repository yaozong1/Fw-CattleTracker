#include "ct_config.h"

#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stddef.h>

#include "esp_log.h"
#include "esp_attr.h"
#include "nvs.h"
#include "cJSON.h"
#include "hardware_config.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *TAG = "CTCFG";

#define NVS_NS      "ct"
#define NVS_KEY_DL  "dl"
#define NVS_KEY_DIAG "diag"         /* 诊断单独存：不改 dl_state_t，已生效的配置不受影响 */
#define NVS_KEY_STP  "stp"          /* 电击参数（0.8.0）单独存：不改 dl_state_t 的长度 */
#define DL_MAGIC    0x43544431u     /* "CTD1"：结构体改了就换 magic，旧数据作废回默认 */
#define NVS_KEY_FID  "fid"          /* 单只围栏 */
#define NVS_KEY_FALL "fall"         /* 全群围栏 */
#define FENCE_MAGIC  0x43544631u    /* "CTF1" */

/* ---------------- 默认值与范围（必须和协议 §5.1、FleetManager collar-types.ts 一致） ---------------- */

typedef struct {
    const char *key;
    uint16_t    def;
    uint16_t    min;
    uint16_t    max;
    size_t      off;               /* 在 ct_cfg_t 里的偏移 */
} cfg_field_t;

#define F(k, d, lo, hi) { #k, d, lo, hi, offsetof(ct_cfg_t, k) }
static const cfg_field_t s_fields[] = {
    F(heartbeat_min,    CT_CFG_HEARTBEAT_MIN,    5,   1440),
    F(motion_min_s,     CT_CFG_MOTION_MIN_S,     60,  3600),
    F(check_s,          CT_CFG_CHECK_S,          10,  600),
    F(fix_timeout_s,    CT_CFG_FIX_TIMEOUT_S,    30,  300),
    F(hb_fix_timeout_s, CT_CFG_HB_FIX_TIMEOUT_S, 0,   120),
    F(motion_th_mg,     MOTION_MEAN_DELTA_TH_MG, 5,   200),
};
#undef F
#define N_FIELDS (sizeof(s_fields) / sizeof(s_fields[0]))

static uint16_t *field_ptr(ct_cfg_t *c, const cfg_field_t *f)
{
    return (uint16_t *)((uint8_t *)c + f->off);
}

static void cfg_defaults(ct_cfg_t *c)
{
    memset(c, 0, sizeof(*c));
    for (size_t i = 0; i < N_FIELDS; ++i) *field_ptr(c, &s_fields[i]) = s_fields[i].def;
    c->ver = 0;
}

/* ---------------- 状态 ---------------- */

typedef struct {
    uint32_t magic;
    ct_cfg_t cfg;
    uint32_t stim_ver;
    uint32_t astim_ver;
    uint8_t  stim_en;
    uint8_t  astim_set;            /* 全群总闸收到过 */
    uint8_t  astim_en;
    uint8_t  _pad;
} dl_state_t;

static dl_state_t s_st;
static bool       s_loaded = false;

RTC_DATA_ATTR static ct_dl_err_t s_err;   /* 深睡保留，断电清空 */

static uint32_t s_diag_ver;               /* NVS：最近一次开始执行的诊断版本 */

/* 围栏：[0] = 单只，[1] = 全群 */
static ct_fence_t s_fence[2];
static uint32_t   s_fv_ann[2];            /* 本次连网 fence_ver 宣告的版本（RAM，只在本轮有效） */
RTC_DATA_ATTR static uint32_t s_fence_rej[2];   /* 被拒收过的版本：宣告的还是它就不再拉（省流量） */
static ct_diag_req_t s_diag_req;          /* 本次连网收到、还没执行的诊断（RAM，只在本轮有效），ver 0 = 没有 */

/* ---- 电击参数（0.8.0）---- */
#define STP_MAGIC 0x53545031u       /* "STP1" */
typedef struct { uint32_t magic; ct_stim_params_t p; } stp_store_t;
static ct_stim_params_t s_stp;

static void stp_defaults(ct_stim_params_t *p)
{
    p->warn_s  = CT_STIM_WARN_S_DEF;
    p->pulses  = CT_STIM_PULSES_DEF;
    p->max_ev  = CT_STIM_MAX_EV_DEF;
    p->gap_s   = CT_STIM_GAP_S_DEF;
    p->day_max = CT_STIM_DAY_MAX_DEF;
}

static void stp_save(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    stp_store_t v = { .magic = STP_MAGIC, .p = s_stp };
    if (nvs_set_blob(h, NVS_KEY_STP, &v, sizeof(v)) != ESP_OK || nvs_commit(h) != ESP_OK) {
        ESP_LOGE(TAG, "NVS 写入失败（电击参数）");
    }
    nvs_close(h);
}

static void state_defaults(void)
{
    memset(&s_st, 0, sizeof(s_st));
    s_st.magic = DL_MAGIC;
    cfg_defaults(&s_st.cfg);
}

static void state_save(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGE(TAG, "nvs_open 失败，下行只在本次上电内有效");
        return;
    }
    if (nvs_set_blob(h, NVS_KEY_DL, &s_st, sizeof(s_st)) != ESP_OK || nvs_commit(h) != ESP_OK) {
        ESP_LOGE(TAG, "NVS 写入失败");
    }
    nvs_close(h);
}

static void fence_save(int k)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGE(TAG, "nvs_open 失败，围栏只在本次上电内有效");
        return;
    }
    if (nvs_set_blob(h, k ? NVS_KEY_FALL : NVS_KEY_FID, &s_fence[k], sizeof(s_fence[k])) != ESP_OK ||
        nvs_commit(h) != ESP_OK) {
        ESP_LOGE(TAG, "NVS 写入失败（围栏）");
    }
    nvs_close(h);
}

static void fence_load(nvs_handle_t h, int k)
{
    ct_fence_t tmp;
    size_t sz = sizeof(tmp);
    memset(&s_fence[k], 0, sizeof(s_fence[k]));
    s_fence[k].magic = FENCE_MAGIC;
    const size_t old_sz = offsetof(ct_fence_t, w_m);     /* 0.5.5 及以前存的长度 */
    memset(&tmp, 0, sizeof(tmp));
    if (nvs_get_blob(h, k ? NVS_KEY_FALL : NVS_KEY_FID, &tmp, &sz) == ESP_OK &&
        (sz == sizeof(tmp) || sz == old_sz) && tmp.magic == FENCE_MAGIC) {
        if (sz == old_sz) {
            tmp.w_m   = CT_FENCE_W_DEF;
            tmp.ext_s = 0;
        }
        s_fence[k] = tmp;
    }
}

static const char *fence_mode_str(uint8_t m)
{
    switch (m) {
        case CT_FENCE_INHERIT: return "跟随全群";
        case CT_FENCE_OFF:     return "关闭";
        case CT_FENCE_POLY:    return "多边形";
        default:               return "未收到";
    }
}

static SemaphoreHandle_t s_fence_mtx;

void ct_fence_lock(void)
{
    if (!s_fence_mtx) s_fence_mtx = xSemaphoreCreateRecursiveMutex();   /* 第一次在 app_main 里（单任务）调到 */
    xSemaphoreTakeRecursive(s_fence_mtx, portMAX_DELAY);
}

void ct_fence_unlock(void)
{
    if (s_fence_mtx) xSemaphoreGiveRecursive(s_fence_mtx);
}

void ct_cfg_load(void)
{
    if (!s_fence_mtx) s_fence_mtx = xSemaphoreCreateRecursiveMutex();
    state_defaults();
    stp_defaults(&s_stp);
    memset(s_fence, 0, sizeof(s_fence));
    s_fence[0].magic = s_fence[1].magic = FENCE_MAGIC;
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        dl_state_t tmp;
        size_t sz = sizeof(tmp);
        if (nvs_get_blob(h, NVS_KEY_DL, &tmp, &sz) == ESP_OK && sz == sizeof(tmp) && tmp.magic == DL_MAGIC) {
            s_st = tmp;
        }
        uint32_t dv = 0;
        if (nvs_get_u32(h, NVS_KEY_DIAG, &dv) == ESP_OK) s_diag_ver = dv;
        stp_store_t sp;
        size_t ssz = sizeof(sp);
        if (nvs_get_blob(h, NVS_KEY_STP, &sp, &ssz) == ESP_OK && ssz == sizeof(sp) && sp.magic == STP_MAGIC) {
            s_stp = sp.p;
        }
        fence_load(h, 0);
        fence_load(h, 1);
        nvs_close(h);
    }
    s_loaded = true;
    ESP_LOGI(TAG, "下行状态：cfg v%lu（心跳 %u min）  stim v%lu=%s  all/stim %s",
             (unsigned long)s_st.cfg.ver, s_st.cfg.heartbeat_min,
             (unsigned long)s_st.stim_ver, s_st.stim_en ? "ON" : "off",
             s_st.astim_set ? (s_st.astim_en ? "allowed" : "BLOCKED") : "未收到（不拦截）");
    if (s_diag_ver) ESP_LOGI(TAG, "GNSS 诊断：已执行过 v%lu", (unsigned long)s_diag_ver);
    ESP_LOGI(TAG, "电击参数：警告 %u s｜每次 %u 发｜每次出界最多 %u 次｜间隔 %u s｜24 h 上限 %u｜%s",
             s_stp.warn_s, s_stp.pulses, s_stp.max_ev, s_stp.gap_s, s_stp.day_max,
             CT_STIM_DRYRUN ? "干跑（不放电）" : "真放电");
    ESP_LOGI(TAG, "围栏：单只 v%lu %s（%u 点）｜全群 v%lu %s（%u 点）",
             (unsigned long)s_fence[0].ver, fence_mode_str(s_fence[0].mode), s_fence[0].npts,
             (unsigned long)s_fence[1].ver, fence_mode_str(s_fence[1].mode), s_fence[1].npts);
}

const ct_cfg_t *ct_cfg(void)
{
    if (!s_loaded) {          /* 防御：没调 ct_cfg_load 时也给出默认值 */
        state_defaults();
        stp_defaults(&s_stp);
        s_loaded = true;
    }
    return &s_st.cfg;
}

uint32_t ct_stim_ver(void)        { ct_cfg(); return s_st.stim_ver; }
uint32_t ct_all_stim_ver(void)    { ct_cfg(); return s_st.astim_set ? s_st.astim_ver : 0; }
bool     ct_stim_enabled(void)    { ct_cfg(); return s_st.stim_en != 0; }
bool     ct_all_stim_enabled(void) { ct_cfg(); return !s_st.astim_set || s_st.astim_en; }
const ct_stim_params_t *ct_stim_params(void) { ct_cfg(); return &s_stp; }
bool     ct_stim_effective(void)
{
    ct_cfg();
    return s_st.stim_en && (!s_st.astim_set || s_st.astim_en);
}
const ct_dl_err_t *ct_last_err(void) { return s_err.has ? &s_err : NULL; }

uint32_t ct_diag_ver(void) { ct_cfg(); return s_diag_ver; }

uint32_t ct_fence_ver(void)     { ct_cfg(); return s_fence[0].ver; }
uint32_t ct_all_fence_ver(void) { ct_cfg(); return s_fence[1].ver; }

void ct_fence_fetch_needed(bool *id, bool *all)
{
    for (int k = 0; k < 2; ++k) {
        bool need = s_fv_ann[k] != 0 && s_fv_ann[k] != s_fence[k].ver && s_fv_ann[k] != s_fence_rej[k];
        if (k == 0 && id)  *id  = need;
        if (k == 1 && all) *all = need;
    }
}

const ct_fence_t *ct_fence_effective(const char **src_out)
{
    ct_cfg();
    const ct_fence_t *f = NULL;
    const char *src = "none";
    if (s_fence[0].mode == CT_FENCE_POLY) {
        f = &s_fence[0]; src = "id";
    } else if (s_fence[0].mode == CT_FENCE_OFF) {
        src = "id";                         /* 单只关闭：不跟随全群 */
    } else if (s_fence[1].mode == CT_FENCE_POLY) {
        f = &s_fence[1]; src = "all";
    } else if (s_fence[1].mode == CT_FENCE_OFF) {
        src = "all";
    }
    if (src_out) *src_out = src;
    return f;
}

uint32_t ct_fence_key(void)
{
    const char *src;
    const ct_fence_t *f = ct_fence_effective(&src);
    if (!f) return 0;
    return (f->ver << 1) | (f == &s_fence[0] ? 1u : 0u);
}

bool ct_diag_pending(ct_diag_req_t *req)
{
    if (s_diag_req.ver == 0) return false;
    if (req) *req = s_diag_req;
    return true;
}

void ct_diag_mark_started(uint32_t ver)
{
    s_diag_ver = ver;
    s_diag_req.ver = 0;
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGE(TAG, "nvs_open 失败：诊断 v%lu 没记下来，下次连网可能再跑一遍", (unsigned long)ver);
        return;
    }
    if (nvs_set_u32(h, NVS_KEY_DIAG, ver) != ESP_OK || nvs_commit(h) != ESP_OK) {
        ESP_LOGE(TAG, "NVS 写入失败（诊断版本）");
    }
    nvs_close(h);
}

/* ---------------- 下行处理 ---------------- */

static const char *topic_name(ct_dl_topic_t t)
{
    switch (t) {
        case CT_DL_CONFIG:   return "config";
        case CT_DL_STIM:     return "stim";
        case CT_DL_DIAG:     return "diag";
        case CT_DL_FENCE_VER:     return "fence_ver";
        case CT_DL_ALL_FENCE_VER: return "all/fence_ver";
        case CT_DL_FENCE:         return "fence";
        case CT_DL_ALL_FENCE:     return "all/fence";
        default:             return "all/stim";
    }
}

static void reject(ct_dl_topic_t t, uint32_t ver, const char *reason)
{
    s_err.has = true;
    snprintf(s_err.topic, sizeof(s_err.topic), "%s", topic_name(t));
    s_err.ver = ver;
    snprintf(s_err.reason, sizeof(s_err.reason), "%s", reason);
    ESP_LOGW(TAG, "拒收 %s v%lu：%s（继续使用之前的值）", s_err.topic, (unsigned long)ver, reason);
}

static void clear_err_if(ct_dl_topic_t t)
{
    if (s_err.has && strcmp(s_err.topic, topic_name(t)) == 0) s_err.has = false;
}

/* 取正整数。是数字、是整数、在 [lo, hi] 内才算 */
static bool get_uint(const cJSON *o, const char *key, double lo, double hi, uint32_t *out, bool *present)
{
    const cJSON *v = cJSON_GetObjectItemCaseSensitive(o, key);
    *present = (v != NULL);
    if (!v) return true;
    if (!cJSON_IsNumber(v)) return false;
    double d = v->valuedouble;
    if (d != floor(d) || d < lo || d > hi) return false;
    *out = (uint32_t)d;
    return true;
}

static void apply_config(cJSON *o, uint32_t ver)
{
    ct_cfg_t n;
    cfg_defaults(&n);             /* 省略的字段取默认值（协议 §5.1） */
    char why[64];
    for (size_t i = 0; i < N_FIELDS; ++i) {
        const cfg_field_t *f = &s_fields[i];
        uint32_t v = 0;
        bool present = false;
        if (!get_uint(o, f->key, f->min, f->max, &v, &present)) {
            snprintf(why, sizeof(why), "%s must be an integer %u-%u", f->key, f->min, f->max);
            reject(CT_DL_CONFIG, ver, why);
            return;
        }
        if (present) *field_ptr(&n, f) = (uint16_t)v;
    }
    n.ver = ver;
    s_st.cfg = n;
    state_save();
    clear_err_if(CT_DL_CONFIG);
    ESP_LOGW(TAG, "已应用 config v%lu：心跳 %u min｜动作间隔 %u s｜检查 %u s｜定位 %u/%u s｜门限 %u mg（下一轮生效）",
             (unsigned long)ver, n.heartbeat_min, n.motion_min_s, n.check_s,
             n.fix_timeout_s, n.hb_fix_timeout_s, n.motion_th_mg);
}

static void apply_switch(ct_dl_topic_t t, cJSON *o, uint32_t ver)
{
    const cJSON *en = cJSON_GetObjectItemCaseSensitive(o, "enabled");
    if (!cJSON_IsBool(en)) {
        reject(t, ver, "enabled must be true/false");
        return;
    }
    bool on = cJSON_IsTrue(en);
    if (t == CT_DL_STIM) {
        /* 0.8.0：电击参数（没带的取默认；任何一个超范围整条拒收，许可也不改） */
        static const struct { const char *k; uint16_t def, lo, hi; } P[] = {
            { "warn_s",  CT_STIM_WARN_S_DEF,  CT_STIM_WARN_S_MIN,  CT_STIM_WARN_S_MAX  },
            { "pulses",  CT_STIM_PULSES_DEF,  CT_STIM_PULSES_MIN,  CT_STIM_PULSES_MAX  },
            { "max_ev",  CT_STIM_MAX_EV_DEF,  CT_STIM_MAX_EV_MIN,  CT_STIM_MAX_EV_MAX  },
            { "gap_s",   CT_STIM_GAP_S_DEF,   CT_STIM_GAP_S_MIN,   CT_STIM_GAP_S_MAX   },
            { "day_max", CT_STIM_DAY_MAX_DEF, CT_STIM_DAY_MAX_MIN, CT_STIM_DAY_MAX_MAX },
        };
        uint32_t val[5];
        for (int i = 0; i < 5; ++i) {
            bool present = false;
            val[i] = P[i].def;
            if (!get_uint(o, P[i].k, P[i].lo, P[i].hi, &val[i], &present)) {
                char why[64];
                snprintf(why, sizeof(why), "%s must be an integer %u-%u", P[i].k, P[i].lo, P[i].hi);
                reject(t, ver, why);
                return;
            }
        }
        s_stp.warn_s  = (uint8_t)val[0];
        s_stp.pulses  = (uint8_t)val[1];
        s_stp.max_ev  = (uint8_t)val[2];
        s_stp.gap_s   = (uint8_t)val[3];
        s_stp.day_max = (uint16_t)val[4];
        stp_save();
        s_st.stim_ver = ver;
        s_st.stim_en  = on;
    } else {
        s_st.astim_set = 1;
        s_st.astim_ver = ver;
        s_st.astim_en  = on;
    }
    state_save();
    clear_err_if(t);
    ESP_LOGW(TAG, "已应用 %s v%lu：%s  →  实际刺激许可 %s",
             topic_name(t), (unsigned long)ver, on ? "ON" : "off",
             ct_stim_effective() ? "ON" : "off");
    if (t == CT_DL_STIM) {
        ESP_LOGW(TAG, "  电击参数：警告 %u s｜每次 %u 发｜每次出界最多 %u 次｜间隔 %u s｜24 h 上限 %u",
                 s_stp.warn_s, s_stp.pulses, s_stp.max_ev, s_stp.gap_s, s_stp.day_max);
    }
}

static void apply_diag(cJSON *o, uint32_t ver)
{
#if CT_GNSS_DIAG
    uint32_t m = 0;
    bool present = false;
    const cJSON *mode = cJSON_GetObjectItemCaseSensitive(o, "mode");
    if (cJSON_IsString(mode) && strcmp(mode->valuestring, "exp") == 0) {
        /* 星座对比实验：{"ver":n,"mode":"exp","setups":["A","B"],"cycles":5,"gap_s":60} */
        ct_diag_req_t r = { .ver = ver, .mode = 1, .cycles = CT_EXP_CYCLES_DEF };
        const cJSON *su = cJSON_GetObjectItemCaseSensitive(o, "setups");
        int ns = cJSON_IsArray(su) ? cJSON_GetArraySize(su) : 0;
        if (ns < 1 || ns > 3) {
            reject(CT_DL_DIAG, ver, "setups must be 1-3 of \"A\"-\"D\"");
            return;
        }
        for (int i = 0; i < ns; ++i) {
            const cJSON *it = cJSON_GetArrayItem(su, i);
            char c = cJSON_IsString(it) && strlen(it->valuestring) == 1 ? it->valuestring[0] : 0;
            if (c < 'A' || c > 'D' || memchr(r.setups, c, (size_t)i)) {
                reject(CT_DL_DIAG, ver, "setups must be 1-3 different of \"A\"-\"D\"");
                return;
            }
            r.setups[i] = c;
        }
        r.n_setups = (uint8_t)ns;
        uint32_t cy = CT_EXP_CYCLES_DEF;
        if (!get_uint(o, "cycles", CT_EXP_CYCLES_MIN, CT_EXP_CYCLES_MAX, &cy, &present)) {
            char why[64];
            snprintf(why, sizeof(why), "cycles must be an integer %d-%d", CT_EXP_CYCLES_MIN, CT_EXP_CYCLES_MAX);
            reject(CT_DL_DIAG, ver, why);
            return;
        }
        r.cycles = (uint8_t)cy;
        uint32_t gp = CT_EXP_GAP_S;
        if (!get_uint(o, "gap_s", CT_EXP_GAP_MIN, CT_EXP_GAP_MAX, &gp, &present)) {
            char why[64];
            snprintf(why, sizeof(why), "gap_s must be an integer %d-%d", CT_EXP_GAP_MIN, CT_EXP_GAP_MAX);
            reject(CT_DL_DIAG, ver, why);
            return;
        }
        r.gap_s = (uint16_t)gp;
        s_diag_req = r;
        clear_err_if(CT_DL_DIAG);
        ESP_LOGW(TAG, "收到星座对比实验 v%lu：配置 %.*s，%u 轮，Backup %u s（本轮上报之后开始）",
                 (unsigned long)ver, ns, r.setups, r.cycles, r.gap_s);
        return;
    }
    if (!get_uint(o, "minutes", 1, CT_DIAG_MIN_MAX, &m, &present) || !present) {
        char why[64];
        snprintf(why, sizeof(why), "minutes must be an integer 1-%d", CT_DIAG_MIN_MAX);
        reject(CT_DL_DIAG, ver, why);
        return;
    }
    memset(&s_diag_req, 0, sizeof(s_diag_req));
    s_diag_req.ver = ver;
    s_diag_req.minutes = (uint16_t)m;
    clear_err_if(CT_DL_DIAG);
    ESP_LOGW(TAG, "收到 GNSS 诊断 v%lu：%lu 分钟（本轮上报之后开始）", (unsigned long)ver, (unsigned long)m);
#else
    (void)o;
    reject(CT_DL_DIAG, ver, "diag not built into this firmware");
#endif
}

/* fence_ver：{"ver": n}。只记下宣告的版本，要不要拉内容由 ct_fence_fetch_needed() 判断 */
static void apply_fence_ver(ct_dl_topic_t t, uint32_t ver)
{
    int k = (t == CT_DL_FENCE_VER) ? 0 : 1;
    s_fv_ann[k] = ver;
    if (ver == s_fence[k].ver) {
        ESP_LOGI(TAG, "%s v%lu 已在使用", topic_name(t), (unsigned long)ver);
    } else if (ver == s_fence_rej[k]) {
        ESP_LOGW(TAG, "%s v%lu 之前被拒收过，不再拉取（等后台发新版本）", topic_name(t), (unsigned long)ver);
    } else {
        ESP_LOGW(TAG, "%s：v%lu → v%lu，本次连网去拉围栏内容", topic_name(t),
                 (unsigned long)s_fence[k].ver, (unsigned long)ver);
    }
}

static bool get_num(const cJSON *v, double *out)
{
    if (!cJSON_IsNumber(v)) return false;
    *out = v->valuedouble;
    return isfinite(*out);
}

/* fence / all/fence：
 *   {"ver":n,"enabled":true,"poly":[[lat,lng],...],"u_m":30,"n_confirm":2,"w_m":50}（ext_s 0.6.0 起忽略）
 *   {"ver":n,"enabled":false}
 *   {"ver":n,"use":"all"}            只有单只可以用：跟随全群 */
static void apply_fence(ct_dl_topic_t t, cJSON *o, uint32_t ver)
{
    int k = (t == CT_DL_FENCE) ? 0 : 1;
    ct_fence_t n;
    memset(&n, 0, sizeof(n));
    n.magic = FENCE_MAGIC;
    n.ver = ver;

    const cJSON *use = cJSON_GetObjectItemCaseSensitive(o, "use");
    const cJSON *en  = cJSON_GetObjectItemCaseSensitive(o, "enabled");
    char why[64];

    if (use) {
        if (k != 0 || !cJSON_IsString(use) || strcmp(use->valuestring, "all") != 0) {
            s_fence_rej[k] = ver;
            reject(t, ver, k ? "use is only allowed on {id}/fence" : "use must be \"all\"");
            return;
        }
        n.mode = CT_FENCE_INHERIT;
    } else if (!cJSON_IsBool(en)) {
        s_fence_rej[k] = ver;
        reject(t, ver, "enabled must be true/false");
        return;
    } else if (!cJSON_IsTrue(en)) {
        n.mode = CT_FENCE_OFF;
    } else {
        uint32_t u = CT_FENCE_U_DEF, nc = CT_FENCE_N_DEF;
        bool present = false;
        if (!get_uint(o, "u_m", CT_FENCE_U_MIN, CT_FENCE_U_MAX, &u, &present)) {
            snprintf(why, sizeof(why), "u_m must be an integer %d-%d", CT_FENCE_U_MIN, CT_FENCE_U_MAX);
            s_fence_rej[k] = ver;
            reject(t, ver, why);
            return;
        }
        if (!get_uint(o, "n_confirm", CT_FENCE_N_MIN, CT_FENCE_N_MAX, &nc, &present)) {
            snprintf(why, sizeof(why), "n_confirm must be an integer %d-%d", CT_FENCE_N_MIN, CT_FENCE_N_MAX);
            s_fence_rej[k] = ver;
            reject(t, ver, why);
            return;
        }
        uint32_t w = CT_FENCE_W_DEF;
        if (!get_uint(o, "w_m", 0, CT_FENCE_W_MAX, &w, &present)) {
            snprintf(why, sizeof(why), "w_m must be an integer 0-%d", CT_FENCE_W_MAX);
            s_fence_rej[k] = ver;
            reject(t, ver, why);
            return;
        }
        /* ext_s：0.6.0 起去掉了延长定位，收到也忽略 */
        const cJSON *poly = cJSON_GetObjectItemCaseSensitive(o, "poly");
        int np = cJSON_IsArray(poly) ? cJSON_GetArraySize(poly) : -1;
        if (np < 3 || np > FENCE_MAX_PTS) {
            snprintf(why, sizeof(why), "poly must be an array of 3-%d [lat,lng]", FENCE_MAX_PTS);
            s_fence_rej[k] = ver;
            reject(t, ver, why);
            return;
        }
        for (int i = 0; i < np; ++i) {
            const cJSON *pt = cJSON_GetArrayItem(poly, i);
            double la, ln;
            if (!cJSON_IsArray(pt) || cJSON_GetArraySize(pt) != 2 ||
                !get_num(cJSON_GetArrayItem(pt, 0), &la) || !get_num(cJSON_GetArrayItem(pt, 1), &ln) ||
                la < -90 || la > 90 || ln < -180 || ln > 180) {
                snprintf(why, sizeof(why), "poly[%d] must be [lat,lng]", i);
                s_fence_rej[k] = ver;
                reject(t, ver, why);
                return;
            }
            n.pts[i].lat_e7 = (int32_t)llround(la * 1e7);
            n.pts[i].lng_e7 = (int32_t)llround(ln * 1e7);
        }
        const char *bad = fence_poly_check(n.pts, np);
        if (bad) {
            s_fence_rej[k] = ver;
            reject(t, ver, bad);
            return;
        }
        n.mode = CT_FENCE_POLY;
        n.npts = (uint8_t)np;
        n.u_m = (uint16_t)u;
        n.n_confirm = (uint8_t)nc;
        n.w_m = (uint16_t)w;
        n.ext_s = 0;
    }

    s_fence[k] = n;
    fence_save(k);
    clear_err_if(t);
    ESP_LOGW(TAG, "已应用 %s v%lu：%s（下一轮生效）", topic_name(t), (unsigned long)ver, fence_mode_str(n.mode));
    if (n.mode == CT_FENCE_POLY) {
        ESP_LOGW(TAG, "  %u 个顶点，U = %u m，连续 %u 点确认，警戒区 W = %u m",
                 n.npts, n.u_m, n.n_confirm, n.w_m);
    }
}

static uint32_t applied_ver(ct_dl_topic_t t)
{
    switch (t) {
        case CT_DL_CONFIG: return s_st.cfg.ver;
        case CT_DL_STIM:   return s_st.stim_ver;
        case CT_DL_DIAG:   return s_diag_ver;
        case CT_DL_FENCE:     return s_fence[0].ver;
        case CT_DL_ALL_FENCE: return s_fence[1].ver;
        case CT_DL_FENCE_VER:
        case CT_DL_ALL_FENCE_VER: return 0;    /* 每次都要记下宣告的版本 */
        default:           return s_st.astim_set ? s_st.astim_ver : 0;
    }
}

static void downlink_apply(ct_dl_topic_t t, const char *payload, int len)
{
    ct_cfg();

    /* diag 是一次性命令：retained 被清空什么都不用做。
     * 围栏也不接受「清空」：后台要关围栏发 {"enabled":false}，不清 retained（协议 §5.4） */
    if ((t == CT_DL_DIAG || t >= CT_DL_FENCE_VER) && len <= 0) return;

    /* retained 被清空：恢复默认（协议 §5 第 4 条） */
    if (len <= 0) {
        if (t == CT_DL_CONFIG && s_st.cfg.ver != 0) {
            cfg_defaults(&s_st.cfg);
            ESP_LOGW(TAG, "config 被清空 → 恢复固件默认值");
        } else if (t == CT_DL_STIM && (s_st.stim_ver || s_st.stim_en)) {
            s_st.stim_ver = 0;
            s_st.stim_en  = 0;
            stp_defaults(&s_stp);
            stp_save();
            ESP_LOGW(TAG, "stim 被清空 → 本机许可关闭，电击参数恢复默认");
        } else if (t == CT_DL_ALL_STIM && s_st.astim_set) {
            s_st.astim_set = s_st.astim_en = 0;
            s_st.astim_ver = 0;
            ESP_LOGW(TAG, "all/stim 被清空 → 总闸回到未设置（不拦截）");
        } else {
            return;
        }
        clear_err_if(t);
        state_save();
        return;
    }

    cJSON *o = cJSON_ParseWithLength(payload, (size_t)len);
    if (!cJSON_IsObject(o)) {
        reject(t, 0, "not a JSON object");
        cJSON_Delete(o);
        return;
    }
    uint32_t ver = 0;
    bool present = false;
    if (!get_uint(o, "ver", 1, 4294967295.0, &ver, &present) || !present) {
        reject(t, 0, "ver missing or not a positive integer");
        cJSON_Delete(o);
        return;
    }
    if (ver == applied_ver(t)) {
        ESP_LOGI(TAG, "%s v%lu 已在使用，忽略", topic_name(t), (unsigned long)ver);
        cJSON_Delete(o);
        return;
    }

    if (t == CT_DL_CONFIG)    apply_config(o, ver);
    else if (t == CT_DL_DIAG) apply_diag(o, ver);
    else if (t == CT_DL_FENCE_VER || t == CT_DL_ALL_FENCE_VER) apply_fence_ver(t, ver);
    else if (t == CT_DL_FENCE || t == CT_DL_ALL_FENCE)         apply_fence(t, o, ver);
    else                      apply_switch(t, o, ver);
    cJSON_Delete(o);
}

void ct_downlink_apply(ct_dl_topic_t t, const char *payload, int len)
{
    ct_fence_lock();
    downlink_apply(t, payload, len);
    ct_fence_unlock();
}
