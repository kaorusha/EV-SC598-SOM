#include <math.h>
#include <stddef.h>
#include "anc_fxnlms.h"
#include "anc_tach.h"

// 風扇轉速計 (tach) 參考的窄頻 FxLMS (anc_tach.h)。只在 ANC_TACH 建置裡編進去
#if ANC_TACH

#define TACH_FS         ((float)ANC_CORE_FS * (float)ANC_DECIM)        // tach 在 192 kHz 的 frame 上找邊緣
#define TACH_SPAN       (ANC_TACH_REVS * ANC_TACH_PPR)                 // f0 用的上升緣間隔數 (16 個半圈 = 8 圈)
#define TACH_RING       32u                                            // 上升緣環形緩衝，> TACH_SPAN，2 的次方
#define TACH_ENV_DECAY  (1.0f / (ANC_TACH_ENV_TAU_S * TACH_FS))         // 包絡每個 frame 往中間收的比例 (乘峰對峰值)
#define TACH_GAP_MIN    (TACH_FS / ((float)ANC_TACH_PPR * ANC_TACH_F0_MAX))   // 半圈的 frame 數範圍
#define TACH_GAP_MAX    (TACH_FS / ((float)ANC_TACH_PPR * ANC_TACH_F0_MIN))
#define TACH_FADE_STEP  (1000.0f / ((float)ANC_TACH_FADE_MS * (float)ANC_CORE_FS))   // 每個核心取樣的增益變化
#define TACH_TWO_PI     6.28318531f

#if (TACH_SPAN >= TACH_RING)
#error "TACH_RING must hold ANC_TACH_REVS revolutions of edges"
#endif

// ---- 192 kHz 的邊緣偵測: 峰值包絡 + 施密特觸發 (峰對峰值的 30% / 70%)，時間取往上穿過 50% 的位置 (frame 之間線性
//      內插)，和 FxNLMS 專案 NIDAQ.tach_edges 相同
static uint32_t frame;              // 下一個 frame 的編號 (開機起算；溢位無妨，只用差值)
static volatile float env_hi, env_lo;
static bool     sig_high;           // 施密特觸發的狀態
static float    in_prev;            // 上一個 frame 的輸入
static bool     cross_ok;           // 確認低態後，有過一次往上穿過中點
static uint32_t cross_i;            // 那次穿越的時間: frame cross_i 之後 cross_f 個 frame
static float    cross_f;

// ---- 鎖定: 連續 TACH_SPAN 個間隔合理的上升緣
static uint32_t edge_i[TACH_RING];  // 這次取得鎖定以來的上升緣，第 n 個在 [n % TACH_RING]
static float    edge_f[TACH_RING];
static uint32_t n_acq;              // 這次取得鎖定以來的上升緣數
static volatile bool locked;
static float    half_frames;        // 最近 ANC_TACH_REVS 圈平均的半圈 frame 數 (鎖定時有效)
static volatile float f0_hz;
static volatile uint32_t n_edges, n_lost, n_rejected;

// ---- 角度基準: 最後一個上升緣。失鎖後照舊外插，給淡出用
static bool     ph_ok;
static uint32_t ph_i;
static float    ph_f;
static float    ph_theta0;          // 那個上升緣的角度 (圈): 第 n 個上升緣是 n / 2 圈，只留小數 0 或 0.5
static float    ph_rate;            // 圈 / frame
static float    theta_now;          // 這個核心取樣的角度 (圈，0..1)
static float    in_last;            // 最後一個 frame 的輸入

// ---- 各階 (階數與 k 由步長表決定)
static uint32_t n_ord;
static uint32_t ord_k[ANC_TACH_MAX_ORDERS];
static float    w_re[ANC_TACH_MAX_ORDERS], w_im[ANC_TACH_MAX_ORDERS];   // 複數權重
static float    c_re[ANC_TACH_MAX_ORDERS], c_im[ANC_TACH_MAX_ORDERS];   // 目前轉速的 C_k (步長表內插)
static bool     c_on[ANC_TACH_MAX_ORDERS];                              // 目前轉速這一階有開 (C_k != 0)
static float    x_re[ANC_TACH_MAX_ORDERS], x_im[ANC_TACH_MAX_ORDERS];   // 這個核心取樣的 exp(j k phi)
static float    gain[ANC_TACH_MAX_ORDERS];                              // 淡入淡出 0..1
static volatile bool o_on[ANC_TACH_MAX_ORDERS];                         // 這個核心取樣這一階要開
static bool     need_zero;          // 失鎖過: 各階淡出完就把 w 歸零 (重新鎖定後奇數階的角度可能差半圈)
static float    leak16;             // (1 - ANC_LEAK)^ANC_LEAK_INTERVAL
static int      leak_n;

// ---- 步長表 (tools/tach_table.py)
#if defined(__ADSPSHARC__) || defined(__ADSP21000__)
#pragma section("seg_l2_bsz_data", ZERO_INIT)
#endif
static float    tab[ANC_TACH_TABLE_MAX];   // [列][階][實部, 虛部]
static volatile bool tab_ok;
static uint32_t tab_rows;
static float    tab_f0, tab_step;
static uint32_t tab_hash;
static ANC_Tach_Table_Info tab_info;
static uint32_t s_hash;             // 韌體正在用的 Ŝ 的雜湊

/** @brief FNV-1a 32 位元雜湊，對 n 個 float32 的 little-endian 位元組 (tools/tach_table.py 的 s_hat_hash) */
static uint32_t path_hash(const float *v, uint32_t n)
{
    uint32_t h = 2166136261u, i, b;
    for (i = 0u; i < n; i++)
    {
        union { float f; uint32_t u; } c;
        c.f = v[i];
        for (b = 0u; b < 4u; b++)
        {
            h ^= (c.u >> (8u * b)) & 0xFFu;
            h *= 16777619u;
        }
    }
    return h;
}

/** @brief 目前轉速的 C_k: 步長表在 f0 的線性內插。超出表的範圍或沒有表就全部關 */
static void table_lookup(float f0)
{
    uint32_t j;
    float r = (tab_ok && (tab_step > 0.0f)) ? (f0 - tab_f0) / tab_step : -1.0f;
    if ((r >= 0.0f) && (r <= (float)(tab_rows - 1u)))
    {
        uint32_t i = (uint32_t)r;
        float t = r - (float)i;
        const float *a, *b;
        if (i >= tab_rows - 1u)
        {
            i = tab_rows - 2u;
            t = 1.0f;
        }
        a = &tab[i * n_ord * 2u];
        b = a + n_ord * 2u;
        for (j = 0u; j < n_ord; j++)
        {
            c_re[j] = a[2u * j]      + t * (b[2u * j]      - a[2u * j]);
            c_im[j] = a[2u * j + 1u] + t * (b[2u * j + 1u] - a[2u * j + 1u]);
            c_on[j] = (c_re[j] != 0.0f) || (c_im[j] != 0.0f);
        }
    }
    else
    {
        for (j = 0u; j < n_ord; j++)
        {
            c_re[j] = 0.0f;
            c_im[j] = 0.0f;
            c_on[j] = false;
        }
    }
}

/** @brief 失鎖: 重新找 TACH_SPAN 個合理的上升緣。各階淡出 (角度照舊外插)，淡出完 w 歸零 */
static void lose(void)
{
    if (locked)
    {
        n_lost++;
    }
    locked    = false;
    n_acq     = 0u;
    need_zero = true;
}

/** @brief 一個上升緣 (時間: frame ei 之後 ef 個 frame) */
static void edge(uint32_t ei, float ef)
{
    if (n_acq > 0u)
    {
        uint32_t p = (n_acq - 1u) % TACH_RING;
        float gap = (float)(ei - edge_i[p]) + (ef - edge_f[p]);
        if (locked)
        {
            if (gap < 0.5f * half_frames)
            {
                n_rejected++;   // 比預期的半圈早太多: 雜訊，丟掉
                return;
            }
            if (gap > 1.5f * half_frames)
            {
                lose();         // 漏了上升緣，或轉速跳了: 這個上升緣起重新鎖定
            }
        }
        else if ((gap < TACH_GAP_MIN) || (gap > TACH_GAP_MAX))
        {
            n_acq = 0u;         // 轉速範圍外 (或停了很久): 這個上升緣起重新算
        }
        else if (n_acq >= 2u)
        {
            uint32_t q = (n_acq - 2u) % TACH_RING;
            float prev_gap = (float)(edge_i[p] - edge_i[q]) + (edge_f[p] - edge_f[q]);
            if ((gap < 0.7f * prev_gap) || (gap > 1.3f * prev_gap))
            {
                n_acq = 0u;     // 鎖定前間隔忽大忽小: 重新算
            }
        }
    }
    edge_i[n_acq % TACH_RING] = ei;
    edge_f[n_acq % TACH_RING] = ef;
    n_acq++;
    n_edges++;
    if (n_acq > (uint32_t)TACH_SPAN)
    {
        uint32_t o = (n_acq - 1u - (uint32_t)TACH_SPAN) % TACH_RING;
        float span = (float)(ei - edge_i[o]) + (ef - edge_f[o]);   // TACH_SPAN 個半圈的 frame 數
        float f0 = (float)ANC_TACH_REVS * TACH_FS / span;
        if ((f0 < ANC_TACH_F0_MIN) || (f0 > ANC_TACH_F0_MAX))
        {
            lose();
            return;
        }
        locked      = true;
        half_frames = span / (float)TACH_SPAN;
        f0_hz       = f0;
        ph_i        = ei;
        ph_f        = ef;
        ph_theta0   = ((n_acq - 1u) & 1u) ? 0.5f : 0.0f;
        ph_rate     = (float)ANC_TACH_REVS / span;
        ph_ok       = true;
        table_lookup(f0);
    }
}

void anc_tach_frames(const int *pf)
{
    int k;
    for (k = 0; k < ANC_DECIM; k++)
    {
        float v  = (float)pf[4 * k + ANC_TACH_SLOT] * (1.0f / 2147483648.0f);
        float hi = env_hi, lo = env_lo;
        float pp = hi - lo;
        hi = hi - TACH_ENV_DECAY * pp;      // 包絡往中間收，新的極值馬上更新
        lo = lo + TACH_ENV_DECAY * pp;
        if (v > hi) hi = v;
        if (v < lo) lo = v;
        env_hi = hi;
        env_lo = lo;
        pp = hi - lo;
        if (!sig_high)
        {
            float mid = 0.5f * (hi + lo);
            if ((in_prev < mid) && (v >= mid))
            {
                cross_i  = frame - 1u;
                cross_f  = (mid - in_prev) / (v - in_prev);
                cross_ok = true;
            }
            if ((pp > ANC_TACH_MIN_PP) && (v > lo + 0.7f * pp))
            {
                sig_high = true;
                if (cross_ok)
                {
                    edge(cross_i, cross_f);
                }
                cross_ok = false;
            }
        }
        else if (v < lo + 0.3f * pp)
        {
            sig_high = false;
            cross_ok = false;
        }
        in_prev = v;
        frame++;
    }
    in_last = in_prev;
}

float anc_tach_output(void)
{
    uint32_t m = frame - 1u;   // 這個核心取樣 = 這組最後一個 frame (anc_fxnlms.c 的降頻也取這個 frame)
    float y = 0.0f;
    bool any = false;
    uint32_t j;

    if (locked && ((float)(m - ph_i) - ph_f > 3.0f * half_frames))
    {
        lose();   // 三個半圈沒有上升緣: 風扇停了或線鬆了
    }
    if (ph_ok)
    {
        float th = ph_theta0 + ((float)(m - ph_i) - ph_f) * ph_rate;
        theta_now = th - floorf(th);
        for (j = 0u; j < n_ord; j++)
        {
            bool on = locked && tab_ok && !need_zero && c_on[j];
            o_on[j] = on;
            if (on)
            {
                gain[j] = (gain[j] < 1.0f - TACH_FADE_STEP) ? (gain[j] + TACH_FADE_STEP) : 1.0f;
            }
            else if (gain[j] > 0.0f)
            {
                gain[j] = (gain[j] > TACH_FADE_STEP) ? (gain[j] - TACH_FADE_STEP) : 0.0f;
            }
            if (gain[j] > 0.0f)
            {
                float p = (float)ord_k[j] * th;
                float a = TACH_TWO_PI * (p - floorf(p));
                x_re[j] = cosf(a);
                x_im[j] = sinf(a);
                y += gain[j] * (w_re[j] * x_re[j] - w_im[j] * x_im[j]);
                any = true;
            }
        }
    }
    if (need_zero && !any)
    {
        for (j = 0u; j < ANC_TACH_MAX_ORDERS; j++)
        {
            w_re[j] = 0.0f;
            w_im[j] = 0.0f;
        }
        need_zero = false;
    }
    return y;
}

void anc_tach_scale(float g)
{
    uint32_t j;
    for (j = 0u; j < n_ord; j++)
    {
        w_re[j] *= g;
        w_im[j] *= g;
    }
}

void anc_tach_update(float e)
{
    uint32_t j;
    for (j = 0u; j < n_ord; j++)
    {
        if (o_on[j] && (gain[j] >= 1.0f))
        {
            // w -= e C conj(x)，C conj(x) = (cr xr + ci xi) + j (ci xr - cr xi)
            w_re[j] -= e * (c_re[j] * x_re[j] + c_im[j] * x_im[j]);
            w_im[j] -= e * (c_im[j] * x_re[j] - c_re[j] * x_im[j]);
        }
    }
    if (++leak_n >= ANC_LEAK_INTERVAL)
    {
        leak_n = 0;
        for (j = 0u; j < n_ord; j++)
        {
            w_re[j] *= leak16;
            w_im[j] *= leak16;
        }
    }
}

void anc_tach_restart(void)
{
    uint32_t j;
    for (j = 0u; j < ANC_TACH_MAX_ORDERS; j++)
    {
        w_re[j] = 0.0f;
        w_im[j] = 0.0f;
    }
    leak_n = 0;
}

float anc_tach_w2(void)
{
    float s = 0.0f;
    uint32_t j;
    for (j = 0u; j < n_ord; j++)
    {
        s += w_re[j] * w_re[j] + w_im[j] * w_im[j];
    }
    return s;
}

float anc_tach_input(void)
{
    return in_last;
}

float anc_tach_angle(void)
{
    return theta_now;
}

float anc_tach_f0(void)
{
    return locked ? f0_hz : 0.0f;
}

void anc_tach_init(const float *s_hat)
{
    uint32_t j;
    frame      = 0u;
    env_hi     = 0.0f;
    env_lo     = 0.0f;
    sig_high   = false;
    in_prev    = 0.0f;
    cross_ok   = false;
    cross_i    = 0u;
    cross_f    = 0.0f;
    n_acq      = 0u;
    locked     = false;
    half_frames = 0.0f;
    f0_hz      = 0.0f;
    n_edges    = 0u;
    n_lost     = 0u;
    n_rejected = 0u;
    ph_ok      = false;
    ph_i       = 0u;
    ph_f       = 0.0f;
    ph_theta0  = 0.0f;
    ph_rate    = 0.0f;
    theta_now  = 0.0f;
    in_last    = 0.0f;
    for (j = 0u; j < ANC_TACH_MAX_ORDERS; j++)
    {
        w_re[j] = 0.0f;
        w_im[j] = 0.0f;
        c_re[j] = 0.0f;
        c_im[j] = 0.0f;
        c_on[j] = false;
        x_re[j] = 0.0f;
        x_im[j] = 0.0f;
        gain[j] = 0.0f;
        o_on[j] = false;
    }
    need_zero = false;
    leak16    = powf(1.0f - ANC_LEAK, (float)ANC_LEAK_INTERVAL);
    leak_n    = 0;
    n_ord     = 0u;
    tab_ok    = false;
    tab_rows  = 0u;
    s_hash    = path_hash(s_hat, (uint32_t)ANC_S_TAPS);
}

void anc_tach_set_s_hat(const float *s_hat)
{
    s_hash = path_hash(s_hat, (uint32_t)ANC_S_TAPS);
    if (tab_ok && (tab_hash != s_hash))
    {
        tab_ok = false;   // 表是用別的 Ŝ 算的
    }
}

static uint32_t le32(const unsigned char *b)
{
    return (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
}

static float lef32(const unsigned char *b)
{
    union { uint32_t u; float f; } c;
    c.u = le32(b);
    return c.f;
}

/** @brief 讀步長表 (格式見 anc_tach.h)。只在 SPORT 開始之前呼叫: 中斷正在用這些變數 */
ANC_Tach_Table_Result ANC_Tach_Load_Table(ANC_Tach_Read rd, void *ctx)
{
    unsigned char h[ANC_TACH_TABLE_HEAD];
    uint32_t n, rows, i, nf;
    float f0, step;

    tab_ok = false;
    n_ord  = 0u;
    if ((rd(h, ANC_TACH_TABLE_HEAD, ctx) != ANC_TACH_TABLE_HEAD)
        || (h[0] != 'A') || (h[1] != 'N') || (h[2] != 'C') || (h[3] != 'T')
        || (le32(&h[4]) != 1u) || (le32(&h[8]) != ANC_CORE_FS))
    {
        return ANC_TACH_TABLE_FORMAT;
    }
    n    = le32(&h[12]);
    rows = le32(&h[16]);
    f0   = lef32(&h[20]);
    step = lef32(&h[24]);
    if ((n < 1u) || (n > ANC_TACH_MAX_ORDERS))
    {
        return ANC_TACH_TABLE_FORMAT;
    }
    for (i = 0u; i < n; i++)
    {
        uint32_t k = le32(&h[32u + 4u * i]);
        if ((k < 1u) || (k > ANC_TACH_MAX_K))
        {
            return ANC_TACH_TABLE_FORMAT;
        }
        tab_info.orders[i] = k;
    }
    if ((rows < 2u) || (rows > ANC_TACH_TABLE_MAX / (2u * n)) || !(f0 > 0.0f) || !(step > 0.0f)
        || !(f0 < 1e5f) || !(step < 1e4f))
    {
        return ANC_TACH_TABLE_SIZE;
    }
    if (le32(&h[28]) != s_hash)
    {
        return ANC_TACH_TABLE_S_HAT;
    }
    nf = rows * n * 2u;
    if (rd(tab, nf * (uint32_t)sizeof(float), ctx) != nf * (uint32_t)sizeof(float))
    {
        return ANC_TACH_TABLE_SIZE;
    }
    for (i = 0u; i < nf; i++)
    {
        if (!(tab[i] == tab[i]) || (fabsf(tab[i]) > 1e6f))
        {
            return ANC_TACH_TABLE_VALUES;
        }
    }
    tab_info.n_orders = n;
    for (i = n; i < ANC_TACH_MAX_ORDERS; i++)
    {
        tab_info.orders[i] = 0u;
    }
    tab_info.f0_first = f0;
    tab_info.f0_last  = f0 + step * (float)(rows - 1u);
    tab_info.tau      = lef32(&h[64]);
    tab_info.max_db   = lef32(&h[68]);
    tab_info.band_lo  = lef32(&h[72]);
    tab_info.band_hi  = lef32(&h[76]);
    for (i = 0u; i < ANC_TACH_TABLE_NOTE; i++)
    {
        unsigned char c = h[80u + i];
        tab_info.note[i] = ((c >= 32u) && (c < 127u)) ? (char)c : '\0';
    }
    tab_info.note[ANC_TACH_TABLE_NOTE] = '\0';
    for (i = 0u; i < n; i++)
    {
        ord_k[i] = tab_info.orders[i];
        w_re[i]  = 0.0f;
        w_im[i]  = 0.0f;
        gain[i]  = 0.0f;
        o_on[i]  = false;
    }
    tab_rows = rows;
    tab_f0   = f0;
    tab_step = step;
    tab_hash = s_hash;
    n_ord    = n;
    tab_ok   = true;
    table_lookup(f0_hz);
    return ANC_TACH_TABLE_OK;
}

const char *ANC_Tach_Table_Text(ANC_Tach_Table_Result r)
{
    switch (r)
    {
    case ANC_TACH_TABLE_OK:     return "ok";
    case ANC_TACH_TABLE_NONE:   return "no table";
    case ANC_TACH_TABLE_FORMAT: return "not a tach step table (header)";
    case ANC_TACH_TABLE_SIZE:   return "wrong size";
    case ANC_TACH_TABLE_VALUES: return "NaN or huge values";
    case ANC_TACH_TABLE_S_HAT:  return "made for another S-hat";
    default:                    return "?";
    }
}

bool ANC_Tach_Get_Table(ANC_Tach_Table_Info *ti)
{
    if (!tab_ok)
    {
        return false;
    }
    *ti = tab_info;
    return true;
}

void ANC_Tach_Get_Status(ANC_Tach_Status *st)
{
    float half_pp = 0.5f * (env_hi - env_lo);
    uint32_t j, a = 0u;
    for (j = 0u; j < n_ord; j++)
    {
        if (o_on[j])
        {
            a++;
        }
    }
    st->locked   = locked;
    st->table_ok = tab_ok;
    st->f0       = locked ? f0_hz : 0.0f;
    st->level_db = (half_pp > 1e-9f) ? 20.0f * log10f(half_pp) : -180.0f;
    st->edges    = n_edges;
    st->lost     = n_lost;
    st->rejected = n_rejected;
    st->active   = a;
}

#else
typedef int anc_tach_not_built;   // ANC_TACH = 0: 空的編譯單元
#endif
