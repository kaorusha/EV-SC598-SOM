#include <math.h>
#include <stddef.h>
#include "anc_fxnlms.h"
#include "anc_ref_band.h"
#if ANC_TACH
#include "anc_tach.h"
#endif

// 卷積函式固定 2048 次迴圈，路徑長度改變時必須同步修改
#if (ANC_S_TAPS != 2048) || (ANC_F_TAPS != 2048) || (ANC_W_TAPS != 2048)
#error "fir_conv_2048 / lms_update_2048 / lms_leak_2048 assume S = F = W = 2048 taps"
#endif
// Ŝ / F̂ 標頭必須是 48 kHz 核心取樣 (tools/export_paths.py)。_FS 含 (uint32_t) 轉型無法放進 #if，改用陣列大小檢查:
// 不符時陣列大小為 -1，編譯失敗
typedef char anc_path_headers_must_be_48k[((SECOND_PATH_TAPS_FS == ANC_CORE_FS) && (FEEDBACK_PATH_TAPS_FS == ANC_CORE_FS)) ? 1 : -1];

// SHARC+ L1 雙匯流排記憶體配置: 係數放 PM、歷史延遲線放 DM，卷積時每 cycle 可同時讀取兩者
// 使用標準 #pragma section 語法，兼具 CCES 硬體記憶體映射與 Eclipse CDT / IDE 語法解析相容性
//
// 所有係數一律「反轉存放」: h_rev[k] = h[N-1-k]
// 卷積 sum_j h[j] * x(n-j) 改寫為 sum_k h_rev[k] * x(n-N+1+k)，係數與歷史指標同向遞增，
// SIMD 的 PEy 才能取到相鄰位址 (+1)，編譯器得以向量化 (原本歷史指標遞減，無法 SIMD)
//
// ANC_PM: SHARC 的 pm 型別限定字，告訴編譯器係數走 PM 匯流排，卷積迴圈才能同一 cycle 同時讀係數與歷史
// (實測 cc21k -annotate: 未加 pm 為 1 cycle/tap，加 pm 為 0.5 cycle/tap)
#if defined(__ADSPSHARC__) || defined(__ADSP21000__)
#define ANC_PM pm
#else
#define ANC_PM
#endif

#pragma section("seg_pmda")
static float ANC_PM w_coeffs[ANC_W_TAPS];   // W(z) 自適應權重 (反轉存放)

#pragma section("seg_pmda")
static float ANC_PM s_hat_rev[ANC_S_TAPS];  // Ŝ(z) 次級路徑模型 (SECOND_PATH 反轉副本)

#pragma section("seg_pmda")
static float ANC_PM f_hat_rev[ANC_F_TAPS];  // F̂(z) 反饋路徑模型 (FEEDBACK_PATH 反轉副本)

// 採用雙倍鏡像緩衝區 (Mirror Buffer: 2 * HIST_SIZE)
// 徹底消除環狀折返與分支判斷，保證迴圈固定 1024/2048 次，永不下溢越界
#pragma section("seg_dmda")
static float x_history[2 * ANC_X_HIST_SIZE];

#pragma section("seg_dmda")
static float x_filt_history[2 * ANC_X_HIST_SIZE];

#pragma section("seg_dmda")
static float y_history[2 * ANC_Y_HIST_SIZE];

static float px_power    = 0.01f;
static int   anc_buf_idx = 0;
static int   y_buf_idx   = 0;
static float leak_acc    = 1.0f;   // 尚未套用的累積漏洩 (1 - ANC_LEAK)^n
static int   leak_count  = 0;

// 192 kHz <-> 48 kHz 邊界 (anc_rate.h): 誤差麥與參考麥各一個降頻器，抗噪波一個升頻器
static ANC_Rate_State dec_err, dec_ref, int_y;

// 迴路內參考帶通 (anc_ref_band.h)
static ANC_Ref_Band_State ref_band;
#if ANC_UPDATE_BAND_ON
static ANC_Ref_Band_State xf_band;   // x' 經同一個帶通，只給 W 的更新 (anc_fxnlms.h 的 ANC_UPDATE_BAND)
#endif

// 延遲啟動: wait_samples 數到 0 之前 y = 0、W 不更新 (中斷裡遞減，main loop 經 ANC_Get_Status 讀)
static volatile uint32_t wait_samples = 0u;
static volatile uint32_t run_samples  = 0u;   // 啟動後的核心取樣數

// 狀態統計: 中斷裡累加，ANC_Get_Status 讀出後清除。和 cycle meter 一樣不關中斷，
// 讀與清之間進來的一兩個取樣可能算到下一段或遺漏，對 ~2 s 的統計可忽略
static volatile uint32_t st_samples = 0u, st_clipped = 0u;
static volatile float    st_ref_sum = 0.0f, st_err_sum = 0.0f, st_y_peak = 0.0f;

// 發散保護 (anc_fxnlms.h 的 ANC_TRIP_*): 中斷裡更新；判定當時的數值由 main loop 經 ANC_Get_Trip 讀
#define ANC_TRIP_ALPHA      (1.0f / (ANC_TRIP_TAU_S * (float)ANC_CORE_FS))               // 指數平均的新值權重
#define ANC_TRIP_FADE_STEP  (1000.0f / ((float)ANC_TRIP_FADE_MS * (float)ANC_CORE_FS))  // 每個核心取樣的淡出量
#define ANC_TRIP_QUIET_SAMPLES ((ANC_TRIP_QUIET_MS * ANC_CORE_FS) / 1000u)              // 淡出完再等這麼多取樣才回報
static float clip_avg = 0.0f;   // 截斷比例
static float zc_avg   = 0.0f;   // 過零率 (每個核心取樣)
static float zc_wt    = 0.0f;   // 同樣平均的 1。zc_avg / zc_wt 補正從 0 起算的偏低 (啟動後不久就判定時)
static float y_hold   = 0.0f;   // 限幅前 |y| 的峰值，以 ANC_TRIP_TAU_S 衰減
static bool  y_neg    = false;  // 上一個 y 為負 (過零偵測)
static float out_gain = 1.0f;   // 判定後從 1 線性降到 0
static volatile uint32_t quiet_samples = 0u;   // 淡出完後的取樣數 (數到 ANC_TRIP_QUIET_SAMPLES 為止)
static volatile ANC_Trip_Reason trip_reason = ANC_TRIP_NONE;
static volatile float trip_seconds = 0.0f, trip_clip = 0.0f, trip_peak = 0.0f, trip_hz = 0.0f;

// 發散保護之二 (anc_fxnlms.h 的 ANC_TRIP_ERR_*): 誤差麥經參考帶通後的均方
#define ANC_ERR_ALPHA     (1.0f / (ANC_TRIP_ERR_TAU_S * (float)ANC_CORE_FS))
#define ANC_ERR_REF_ALPHA (1.0f / (ANC_TRIP_ERR_REF_TAU_S * (float)ANC_CORE_FS))
static ANC_Ref_Band_State err_band;
static float err_ref     = 0.0f;    // 基準: 喇叭沒出聲時的平均 ...
static float err_ref_wt  = 0.0f;    // ... 和同樣平均的 1 (err_ref / err_ref_wt 補正從 0 起算的偏低)
static float err_on      = 0.0f;    // ANC 全開時的平均，每次 (重新) 開始從基準起算
static bool  err_on_init = false;
static float err_lim     = 1.0f;    // 10^(ANC_TRIP_ERR_DB / 10)，ANC_Init 算
static volatile float trip_err   = 0.0f;   // 判定當時 err_on / 基準 (ANC_TRIP_ERR_F0 時是放大後的基準)
static volatile float trip_scale = 1.0f;   // 判定當時基準放大的倍數 (ANC_TRIP_ERR_F0；沒有時 1)

// 保護之二的基準跟著轉速 (anc_fxnlms.h 的 ANC_TRIP_ERR_F0): q = (f0 / ANC_ERR_F0_REF_HZ)^ANC_TRIP_ERR_F0_EXP。
// 基準期間和 err_ref 同樣平均 (q_ref / q_ref_wt = 量基準時的 q)，ANC 全開時和 err_on 同樣平均 (q_on)。
// tach 沒鎖定 (f0 = 0，q = 0) 時兩個都不更新
#if ANC_TRIP_ERR_F0
#if !ANC_TACH
#error "ANC_TRIP_ERR_F0 needs the tach f0 (ANC_TACH 1)"
#endif
#define ANC_ERR_F0_REF_HZ 600.0f   // 只為了讓 q 在 1 附近
static float q_ref = 0.0f, q_ref_wt = 0.0f, q_on = 0.0f;
static volatile float trip_q_on = 0.0f, trip_q_ref = 0.0f;   // 判定當時的 q_on、量基準時的 q
static float q_last_f0 = -1.0f, q_last = 0.0f;                // 上次算 q 的 f0 和 q (powf 只在 f0 變了時算)

/** @brief 轉速代理 q = (f0 / ANC_ERR_F0_REF_HZ)^ANC_TRIP_ERR_F0_EXP；tach 沒鎖定 (f0 = 0) 時 0。
 *         anc_tach_f0 只在 tach 的上升緣更新 (100% 每秒約 1200 次)，其他取樣沿用上次的 q */
static inline float err_f0_q(void)
{
    float f0 = anc_tach_f0();
    if (f0 != q_last_f0)
    {
        q_last_f0 = f0;
        q_last    = (f0 > 0.0f) ? powf(f0 * (1.0f / ANC_ERR_F0_REF_HZ), ANC_TRIP_ERR_F0_EXP) : 0.0f;
    }
    return q_last;
}
#endif

/** @brief 保護之二: 帶通內誤差麥的平均比基準大 ANC_TRIP_ERR_DB。ANC_TRIP_ERR_F0 時基準乘上
 *         max(q_on / 量基準時的 q, 1) (交叉相乘，不用除法)；基準期間 tach 鎖定的時間不夠 (q_ref_wt <= 0.5) 時不放大 */
static inline bool err_over(void)
{
#if ANC_TRIP_ERR_F0
    if ((q_ref_wt > 0.5f) && (q_ref > 0.0f))
    {
        float qn = q_on * q_ref_wt;               // q_on / 量基準時的 q = qn / q_ref
        float qm = (qn > q_ref) ? qn : q_ref;     // 只往上
        return err_on * err_ref_wt * q_ref > err_lim * err_ref * qm;
    }
#endif
    return err_on * err_ref_wt > err_lim * err_ref;
}

/** @brief 基準放大的倍數 max(q_on / 量基準時的 q, 1)，判定時記下 (沒有 ANC_TRIP_ERR_F0 時 1) */
static float err_scale(void)
{
#if ANC_TRIP_ERR_F0
    if ((q_ref_wt > 0.5f) && (q_ref > 0.0f))
    {
        float s = q_on * q_ref_wt / q_ref;
        return (s > 1.0f) ? s : 1.0f;
    }
#endif
    return 1.0f;
}

// 發散保護之三 (anc_fxnlms.h 的 ANC_TRIP_LOW_*): 實際送出的 y 經 4 階 Butterworth 低通後的均方。
// 低通每個取樣都跑 (關閉、淡出時輸入是 0)，平均只在輸出完全打開時累計
#define ANC_LOW_SECTIONS 2
static ANC_Biquad low_sos[ANC_LOW_SECTIONS];   // ANC_Init 由 ANC_TRIP_LOW_HZ 算 (low_design)
static float low_s1[ANC_LOW_SECTIONS], low_s2[ANC_LOW_SECTIONS];
static float low_avg = 0.0f;                   // 低通後 y 的均方，以 ANC_TRIP_TAU_S 平均
static float low_lim = 1.0f;                   // 10^(ANC_TRIP_LOW_DBFS / 10)，ANC_Init 算
static volatile float trip_low = 0.0f;         // 判定當時的 low_avg

// 發散保護之四 (anc_fxnlms.h 的 ANC_TRIP_W2): W 的能量 sum w^2。輸出完全打開時每個取樣加 ANC_TRIP_W2_CHUNK 個係數的平方，
// 一輪 ANC_W_TAPS 個加完就比一次門檻 (tach 版沒有 W，這些只留著讓 ANC_Get_Trip 回 0)
static float    w2_acc  = 0.0f;                // 這一輪的部分和
static uint32_t w2_pos  = 0u;                  // 下一個要加的係數
static float    w2_last = 0.0f;                // 上一輪算完的 W2
static volatile float trip_w2 = 0.0f;          // 判定當時的 w2_last

// 突發聲閘門 (anc_fxnlms.h 的 ANC_GATE_*): 帶通內誤差麥均方的快平均比保護之二的平均大 ANC_GATE_DB 時，保護之二的平均
// 不算這些取樣，ANC_GATE_W 時 W 也停住。只在保護之二累計時 (輸出完全打開) 判斷
#if ANC_GATE
#define ANC_GATE_FAST_ALPHA (1.0f / (ANC_GATE_FAST_TAU_S * (float)ANC_CORE_FS))
#define ANC_GATE_HOLD_N     ((uint32_t)ANC_GATE_HOLD_MS * (uint32_t)ANC_CORE_FS / 1000u)
#define ANC_GATE_MAX_N      ((uint32_t)ANC_GATE_MAX_MS * (uint32_t)ANC_CORE_FS / 1000u)
static float    gate_fast  = 0.0f;   // 快平均 (每個取樣都跑，等待期間也是)
static float    gate_lim   = 1.0f;   // 10^(ANC_GATE_DB / 10)，ANC_Init 算
static uint32_t gate_hold  = 0u;     // 快平均回到門檻下之後還要關的取樣數
static uint32_t gate_len   = 0u;     // 這次已經連續關了幾個取樣 (到 ANC_GATE_MAX_N 就放開)
static bool     gate_armed = true;   // 到上限放開後是 false，等快平均回到門檻下才重新啟用
#endif
static volatile uint32_t gate_events  = 0u;   // 這次 (重新) 開始後關過幾次 (ANC_Get_Gate)
static volatile uint32_t gate_samples = 0u;   // 一共關了幾個取樣

/** @brief 4 階 Butterworth 低通 = 兩節二階，雙線性轉換、在 ANC_TRIP_LOW_HZ 預扭曲 (與 scipy butter 相同)。
 *         兩節的 Q 是 4 階 Butterworth 的極點: 1 / (2 cos(pi/8))、1 / (2 cos(3 pi/8)) */
static void low_design(void)
{
    static const float q[ANC_LOW_SECTIONS] = {0.5411961f, 1.3065630f};
    float w0 = 2.0f * 3.14159265f * ANC_TRIP_LOW_HZ / (float)ANC_CORE_FS;
    float c  = cosf(w0);
    float h  = sinf(0.5f * w0);
    float one_minus_c = 2.0f * h * h;   // 1 - cos(w0)，w0 很小時比直接相減準
    int k;
    for (k = 0; k < ANC_LOW_SECTIONS; k++)
    {
        float alpha = sinf(w0) / (2.0f * q[k]);
        float a0    = 1.0f + alpha;
        low_sos[k].b0 = 0.5f * one_minus_c / a0;
        low_sos[k].b1 = one_minus_c / a0;
        low_sos[k].b2 = 0.5f * one_minus_c / a0;
        low_sos[k].a1 = -2.0f * c / a0;
        low_sos[k].a2 = (1.0f - alpha) / a0;
        low_s1[k] = 0.0f;
        low_s2[k] = 0.0f;
    }
}

/** @brief 一個 48 kHz 核心取樣通過低通 (Transposed Direct Form II，與 anc_ref_band_filter 相同寫法) */
static inline float low_filter(float x)
{
    int k;
    for (k = 0; k < ANC_LOW_SECTIONS; k++)
    {
        const ANC_Biquad *c = &low_sos[k];
        float y = c->b0 * x + low_s1[k];
        low_s1[k] = c->b1 * x - c->a1 * y + low_s2[k];
        low_s2[k] = c->b2 * x - c->a2 * y;
        x = y;
    }
    return x;
}

// 喇叭輸出開關 (anc_fxnlms.h 的 ANC_SWITCH_FADE_MS / ANC_AUTO_OFF_S): out_req 由 ANC_Set_Output 或定時關閉寫入，
// 其餘只在中斷裡改
#define ANC_SWITCH_STEP (1000.0f / ((float)ANC_SWITCH_FADE_MS * (float)ANC_CORE_FS))   // 每個核心取樣的增益變化
static volatile bool  out_req  = true;          // 要求的狀態: true = 開
static bool           out_prev = true;          // 中斷上一個取樣看到的 out_req (偵測切換)
static volatile float sw_gain  = 1.0f;          // 開關的淡入淡出增益 0..1
static volatile uint32_t off_quiet = 0u;        // 完全關上後的取樣數 (數到 ANC_TRIP_QUIET_SAMPLES 為止)，切換時歸零
static volatile float off_seconds  = 0.0f;      // 最近一次關閉時，ANC 啟動後的秒數
static volatile bool  auto_off_done = false;    // ANC_AUTO_OFF_S 已經關過
static volatile bool  restart_req   = false;    // ANC_Restart 的要求，中斷在下一個區塊開頭做完後清掉

#if ANC_DIAG
// 診斷紀錄 (anc_fxnlms.h 的 ANC_DIAG): ANC 運轉中在中斷裡記錄，判定發散時凍結。放 L2，L1 留給延遲線與係數
#define ANC_DIAG_TICK ((ANC_DIAG_TICK_MS * ANC_CORE_FS) / 1000u)   // 每筆的核心取樣數
#pragma section("seg_l2_bsz_data", ZERO_INIT)
static float diag_snap[ANC_DIAG_SIGNALS * ANC_DIAG_SNAP];   // 訊號 s 的第 j 個在 [s * ANC_DIAG_SNAP + j]
#pragma section("seg_l2_bsz_data", ZERO_INIT)
static ANC_Diag_Rec diag_hist[ANC_DIAG_HIST];
static volatile uint32_t diag_snap_idx = 0u, diag_snap_n = 0u;   // 下一個寫入位置、有效取樣數 (最多 ANC_DIAG_SNAP)
static volatile uint32_t diag_hist_n = 0u;                       // 已記錄的筆數
static uint32_t dg_n = 0u, dg_clip = 0u;                         // 這一筆的取樣數、被限幅的取樣數
static float dg_ypk = 0.0f, dg_x = 0.0f, dg_fy = 0.0f, dg_u = 0.0f, dg_y = 0.0f, dg_e = 0.0f;

/** @brief 結束目前這一筆 (每 ANC_DIAG_TICK 個取樣，或判定發散時)。W2 的 2048 次乘加只在這裡做，每 0.25 s 一次 */
static void diag_store(void)
{
    ANC_Diag_Rec *r = &diag_hist[diag_hist_n % ANC_DIAG_HIST];
    float n = (dg_n > 0u) ? (float)dg_n : 1.0f;
    float w2 = 0.0f;
#if ANC_TACH
    w2    = anc_tach_w2();
    r->f0 = anc_tach_f0();
#else
    int j;
    for (j = 0; j < ANC_W_TAPS; j++)
    {
        w2 += w_coeffs[j] * w_coeffs[j];
    }
#endif
    r->t     = (float)run_samples / (float)ANC_CORE_FS;
    r->y_pk  = dg_ypk;
    r->clip  = (float)dg_clip / n;
    r->x_ms  = dg_x / n;
    r->fy_ms = dg_fy / n;
    r->u_ms  = dg_u / n;
    r->y_ms  = dg_y / n;
    r->e_ms  = dg_e / n;
    r->w2    = w2;
    diag_hist_n++;
    dg_n    = 0u;
    dg_clip = 0u;
    dg_ypk  = 0.0f;
    dg_x    = 0.0f;
    dg_fy   = 0.0f;
    dg_u    = 0.0f;
    dg_y    = 0.0f;
    dg_e    = 0.0f;
}
#endif

/** @brief 判定發散，記下當時的數值。trip_reason 最後寫：main loop 看到它時，其他欄位已經寫好 */
static void anc_trip(ANC_Trip_Reason reason)
{
#if ANC_DIAG
    if (dg_n > 0u) diag_store();   // 判定前不滿一筆的最後一段
#endif
    trip_seconds = (float)run_samples / (float)ANC_CORE_FS;
    trip_clip    = clip_avg;
    trip_peak    = y_hold;
    trip_hz      = (zc_wt > 0.0f) ? (zc_avg / zc_wt) * (float)ANC_CORE_FS * 0.5f : 0.0f;
    trip_scale   = err_on_init ? err_scale() : 1.0f;
    trip_err     = (err_on_init && (err_ref > 0.0f)) ? err_on * err_ref_wt / (err_ref * trip_scale) : 0.0f;
#if ANC_TRIP_ERR_F0
    trip_q_on    = err_on_init ? q_on : 0.0f;
    trip_q_ref   = (q_ref_wt > 0.0f) ? q_ref / q_ref_wt : 0.0f;
#endif
    trip_low     = low_avg;
    trip_w2      = w2_last;
    trip_reason  = reason;
}

/** @brief 重新開始 (中斷裡、區塊開頭): W 歸零，發散保護與開關回到剛啟動的狀態，輸出從 0 淡入。
 *         延遲線、回授歷史與功率估計照常延續 (它們記錄的是實際的訊號)。trip_reason 最後清: main loop 看到時其他欄位已歸位 */
static void anc_restart(void)
{
    int i;
    for (i = 0; i < ANC_W_TAPS; i++)
    {
        w_coeffs[i] = 0.0f;
    }
#if ANC_TACH
    anc_tach_restart();   // tach 的各階權重也歸零
#endif
    leak_acc      = 1.0f;
    leak_count    = 0;
    run_samples   = 0u;
    clip_avg      = 0.0f;
    zc_avg        = 0.0f;
    zc_wt         = 0.0f;
    y_hold        = 0.0f;
    y_neg         = false;
    low_avg       = 0.0f;   // 低通本身照常延續 (它記錄的是實際送出的 y)
    w2_acc        = 0.0f;   // W = 0: 保護之四從頭算
    w2_pos        = 0u;
    w2_last       = 0.0f;
    out_gain      = 1.0f;
    quiet_samples = 0u;
    out_req       = true;
    out_prev      = true;
    sw_gain       = 0.0f;   // 從 0 淡入 (W = 0，y 本來就從 0 開始，淡入只是保險)
    off_quiet     = 0u;
    off_seconds   = 0.0f;
    auto_off_done = false;
    err_on_init   = false;  // 誤差麥的平均從基準重新起算 (基準本身保留: 它只在喇叭沒出聲時更新)
#if ANC_GATE
    gate_hold     = 0u;     // 突發聲閘門打開；快平均照常延續 (它記錄的是實際的誤差麥)
    gate_len      = 0u;
    gate_armed    = true;
#endif
    gate_events   = 0u;
    gate_samples  = 0u;
#if ANC_DIAG
    diag_snap_idx = 0u;
    diag_snap_n   = 0u;
    diag_hist_n   = 0u;
    dg_n    = 0u;
    dg_clip = 0u;
    dg_ypk  = 0.0f;
    dg_x    = 0.0f;
    dg_fy   = 0.0f;
    dg_u    = 0.0f;
    dg_y    = 0.0f;
    dg_e    = 0.0f;
#endif
    trip_reason   = ANC_TRIP_NONE;
}

// 初始化函式
void ANC_Init(void)
{
    int i;
    for (i = 0; i < ANC_W_TAPS; i++)
    {
        w_coeffs[i] = 0.0f;
    }
    for (i = 0; i < ANC_S_TAPS; i++)
    {
        s_hat_rev[i] = SECOND_PATH[ANC_S_TAPS - 1 - i];
    }
#if ANC_TACH
    anc_tach_init(SECOND_PATH);   // tach 的狀態，和編進來的 Ŝ 的雜湊 (步長表要相符)
#endif
    for (i = 0; i < ANC_F_TAPS; i++)
    {
        f_hat_rev[i] = FEEDBACK_PATH[ANC_F_TAPS - 1 - i];
    }
    for (i = 0; i < 2 * ANC_X_HIST_SIZE; i++)
    {
        x_history[i] = 0.0f;
        x_filt_history[i] = 0.0f;
    }
    for (i = 0; i < 2 * ANC_Y_HIST_SIZE; i++)
    {
        y_history[i] = 0.0f;
    }
    px_power    = 0.01f;
    anc_buf_idx = 0;
    y_buf_idx   = 0;
    leak_acc    = 1.0f;
    leak_count  = 0;
    anc_rate_reset(&dec_err);
    anc_rate_reset(&dec_ref);
    anc_rate_reset(&int_y);
    anc_ref_band_reset(&ref_band);
    anc_ref_band_reset(&err_band);
#if ANC_UPDATE_BAND_ON
    anc_ref_band_reset(&xf_band);
#endif
    err_ref      = 0.0f;
    err_ref_wt   = 0.0f;
    err_on       = 0.0f;
    err_on_init  = false;
    err_lim      = powf(10.0f, 0.1f * ANC_TRIP_ERR_DB);
    trip_err     = 0.0f;
    trip_scale   = 1.0f;
#if ANC_TRIP_ERR_F0
    q_ref        = 0.0f;
    q_ref_wt     = 0.0f;
    q_on         = 0.0f;
    trip_q_on    = 0.0f;
    trip_q_ref   = 0.0f;
    q_last_f0    = -1.0f;
    q_last       = 0.0f;
#endif
    low_design();
    low_avg      = 0.0f;
    low_lim      = powf(10.0f, 0.1f * ANC_TRIP_LOW_DBFS);
    trip_low     = 0.0f;
    w2_acc       = 0.0f;
    w2_pos       = 0u;
    w2_last      = 0.0f;
    trip_w2      = 0.0f;
#if ANC_GATE
    gate_fast    = 0.0f;
    gate_lim     = powf(10.0f, 0.1f * ANC_GATE_DB);
    gate_hold    = 0u;
    gate_len     = 0u;
    gate_armed   = true;
#endif
    gate_events  = 0u;
    gate_samples = 0u;
    wait_samples = ANC_START_DELAY_S * ANC_CORE_FS;
    run_samples  = 0u;
    st_samples   = 0u;
    st_clipped   = 0u;
    st_ref_sum   = 0.0f;
    st_err_sum   = 0.0f;
    st_y_peak    = 0.0f;
    clip_avg     = 0.0f;
    zc_avg       = 0.0f;
    zc_wt        = 0.0f;
    y_hold       = 0.0f;
    y_neg        = false;
    out_gain     = 1.0f;
    quiet_samples = 0u;
    trip_reason  = ANC_TRIP_NONE;
    out_req      = true;
    out_prev     = true;
    sw_gain      = 1.0f;
    off_quiet    = 0u;
    off_seconds  = 0.0f;
    auto_off_done = false;
    restart_req  = false;
#if ANC_DIAG
    diag_snap_idx = 0u;
    diag_snap_n   = 0u;
    diag_hist_n   = 0u;
    dg_n    = 0u;
    dg_clip = 0u;
    dg_ypk  = 0.0f;
    dg_x    = 0.0f;
    dg_fy   = 0.0f;
    dg_u    = 0.0f;
    dg_y    = 0.0f;
    dg_e    = 0.0f;
#endif
}

/** @brief 換掉編進來的 Ŝ / F̂ (例如現場量的，Audio_Talkthrough_I2S.c 開機時從電腦讀)。NULL 保留原本的。
 *         只在 SPORT 開始之前呼叫: 中斷正在用這兩組係數 */
void ANC_Set_Paths(const float *s_hat, const float *f_hat)
{
    int i;
    if (s_hat != NULL)
    {
        for (i = 0; i < ANC_S_TAPS; i++)
        {
            s_hat_rev[i] = s_hat[ANC_S_TAPS - 1 - i];
        }
#if ANC_TACH
        anc_tach_set_s_hat(s_hat);   // 換了 Ŝ: 不是用它算的步長表作廢
#endif
    }
    if (f_hat != NULL)
    {
        for (i = 0; i < ANC_F_TAPS; i++)
        {
            f_hat_rev[i] = f_hat[ANC_F_TAPS - 1 - i];
        }
    }
}

/**
 * @brief 2048 階 FIR 卷積 (固定 2048 次，兩指標同向遞增，供編譯器 SIMD 向量化)
 * @param h_rev       反轉係數 (h_rev[k] = h[2047-k])
 * @param hist_oldest 指向 x(n-2047)，hist_oldest[2047] = x(n)
 */
static inline float fir_conv_2048(const float ANC_PM * restrict h_rev, const float * restrict hist_oldest)
{
    float sum = 0.0f;
    int j;
#if defined(__ADSPSHARC__) || defined(__ADSP21000__)
    #pragma loop_count(2048, 2048, 2)
#endif
    for (j = 0; j < 2048; j++)
    {
        sum += h_rev[j] * hist_oldest[j];
    }
    return sum;
}

/**
 * @brief 2048 階 LMS 權重更新 w += grad_step * x' (固定 2048 次，兩指標同向遞增，供編譯器 SIMD 向量化)
 *        梯度下降的負號由呼叫端放進 grad_step
 *        漏洩不在此處逐點相乘 (會讓迴圈從 1.0 變 1.5 cycle/tap)，改由 lms_leak_2048 每 ANC_LEAK_INTERVAL 個取樣套用一次
 * @param w_rev       反轉權重 (w_rev[k] = w[2047-k])
 * @param hist_oldest 指向 x'(n-2047)，hist_oldest[2047] = x'(n)
 */
static inline void lms_update_2048(float ANC_PM * restrict w_rev, const float * restrict hist_oldest, float grad_step)
{
    int j;
#if defined(__ADSPSHARC__) || defined(__ADSP21000__)
    #pragma loop_count(2048, 2048, 2)
#endif
    for (j = 0; j < 2048; j++)
    {
        w_rev[j] += grad_step * hist_oldest[j];
    }
}

/**
 * @brief 累積漏洩: w *= (1 - ANC_LEAK)^n，等效於逐取樣漏洩 (差異為 ANC_LEAK * grad_step 的二階項)
 */
static inline void lms_leak_2048(float ANC_PM * restrict w_rev, float leak)
{
    int j;
#if defined(__ADSPSHARC__) || defined(__ADSP21000__)
    #pragma loop_count(2048, 2048, 2)
#endif
    for (j = 0; j < 2048; j++)
    {
        w_rev[j] *= leak;
    }
}

/** @brief float 轉 int32 並飽和 (升頻濾波器的漣波會讓輸出略超過 ANC_SAFE_OUTPUT_LIMIT；限幅 0.9 時，一直被截斷的波形
 *         可能超過滿刻度，在這裡飽和) */
static inline int float_to_q31(float v)
{
    if (v >  0.9999999f) v =  0.9999999f;
    if (v < -1.0f)       v = -1.0f;
    return (int)(v * 2147483647.0f);
}

// 區塊級即時處理函式 (直接處理 SPORT DMA TDM4 四聲道數據)
// 每 ANC_DECIM 個 192 kHz frame 為一個 48 kHz 核心取樣: 降頻 -> FxNLMS -> 升頻
void ANC_Process_Block(const int *pRxBuf, int *pTxBuf, int count)
{
    int i, k;
    uint32_t n_core = 0u, n_clip = 0u;
    float ref_sum = 0.0f, err_sum = 0.0f, y_peak = 0.0f;

    if (restart_req)   // ANC_Restart (main loop): 在區塊開頭做，同一個區塊內狀態一致
    {
        anc_restart();
        restart_req = false;
    }

    for (i = 0; i < count; i += 4 * ANC_DECIM)
    {
        // 1. 降頻 (TDM 輸入映射: Slot 0 為誤差麥 d; Slot 1 為參考麥 x)
        //    每個 192 kHz frame 都經過抗混疊濾波，取這組最後一個 frame 的輸出當核心取樣 (延遲最小)
        float d_n = 0.0f, x_n = 0.0f;
        for (k = 0; k < ANC_DECIM; k++)
        {
            const int *pf = &pRxBuf[i + 4 * k];
            d_n = anc_rate_filter(&dec_err, (float)pf[0] * (1.0f / 2147483648.0f)); // 誤差麥克風 (Error Mic，Slot 0)
            x_n = anc_rate_filter(&dec_ref, (float)pf[1] * (1.0f / 2147483648.0f)); // 參考麥克風 (Reference Mic，Slot 1)
        }
#if ANC_TACH
        // 1b. tach (anc_tach.h 的 ANC_TACH_SLOT): 這 ANC_DECIM 個 192 kHz frame 裡的上升緣 -> 轉速與轉子角度
        anc_tach_frames(&pRxBuf[i]);
#endif

#if !ANC_TACH   // 2.-3. 只給參考麥的 FxNLMS: tach 版沒有回授中和、參考帶通和 W
        // 2. 【反饋中和 (Feedback Neutralization)】 f_leak = F̂ * y，從 y(n-1) 往回 2048 點
        int k_y = (y_buf_idx > 0) ? (y_buf_idx - 1) : (ANC_Y_HIST_SIZE - 1);
        const float *py_oldest = &y_history[k_y + ANC_Y_HIST_SIZE - (ANC_F_TAPS - 1)];
        float f_leak  = fir_conv_2048(f_hat_rev, py_oldest);
        float u_hat_n = x_n - f_leak;
#if (ANC_REF_BAND != ANC_REF_BAND_NONE)
        // 2b. 迴路內參考帶通 (anc_ref_band.h): 只讓要消的音調進 W 與 Ŝ (誤差麥見 2c)
        u_hat_n = anc_ref_band_filter(&ref_band, u_hat_n);
#endif
#endif
        // 2c. 誤差麥經同一個參考帶通，給發散保護之二 (4b、4d) 和 W 的更新 (7.，ANC_UPDATE_BAND) 用
#if (ANC_REF_BAND != ANC_REF_BAND_NONE)
        float e_band = anc_ref_band_filter(&err_band, d_n);
#else
        float e_band = d_n;
#endif
        float e2_band = e_band * e_band;
#if ANC_TRIP_ERR_F0
        float q_n = err_f0_q();   // 轉速代理，給保護之二的平均 (4b) 和基準 (4d)；tach 沒鎖定時 0 (不更新)
#endif
#if ANC_GATE
        gate_fast += ANC_GATE_FAST_ALPHA * (e2_band - gate_fast);   // 突發聲閘門的快平均 (4b 比)
        bool gated = false;   // 突發聲閘門關著: 保護之二的平均不算這個取樣 (4b)，ANC_GATE_W 時 W 也不更新 (9.)
#endif

#if !ANC_TACH
        // 3. 雙鏡像更新參考訊號歷史緩衝區
        x_history[anc_buf_idx] = u_hat_n;
        x_history[anc_buf_idx + ANC_X_HIST_SIZE] = u_hat_n;
#endif

        // 3b. 喇叭輸出開關的切換 (ANC_Set_Output / ANC_AUTO_OFF_S)。這個取樣一律用 on_req，main loop 中途改寫也一致
        bool on_req = out_req;
        if (on_req != out_prev)
        {
            out_prev  = on_req;
            off_quiet = 0u;
            if (!on_req)
            {
                off_seconds = (float)run_samples / (float)ANC_CORE_FS;
#if ANC_DIAG
                if (dg_n > 0u) diag_store();   // 關閉前不滿一筆的最後一段
#endif
            }
        }

        // 4. 【抗噪波卷積】y(n) = W * X。發散保護淡出完，或開關關上且淡出完，y = 0 (不必算)
        bool live = (out_gain > 0.0f) && (on_req || (sw_gain > 0.0f));
#if ANC_TACH
        //    tach 版: y = sum_k Re(w_k exp(j k phi)) (anc_tach.c)。每個取樣都要呼叫: 失鎖判斷、各階淡入淡出
        float y_n = anc_tach_output();
        if (!live) y_n = 0.0f;
#else
        const float *px = &x_history[anc_buf_idx + ANC_X_HIST_SIZE]; // 指向 x(n)
        float y_n = live ? fir_conv_2048(w_coeffs, px - (ANC_W_TAPS - 1)) : 0.0f;
#endif

        // [P0 修正]: 必須先限幅，才能寫入反饋歷史。否則估計的反饋波形與實際喇叭播出的波形會產生致命偏差！
        if (y_n != y_n)   // NaN 熔斷保護: W 已經壞了，交給發散保護
        {
            y_n = 0.0f;
            if (trip_reason == ANC_TRIP_NONE) anc_trip(ANC_TRIP_NAN);
        }
#if ANC_DIAG
        if ((wait_samples == 0u) && (trip_reason == ANC_TRIP_NONE) && on_req)   // 快照: 輸出開著時一直覆寫，判定或關閉時凍結
        {
            uint32_t j = diag_snap_idx;
            diag_snap[0u * ANC_DIAG_SNAP + j] = x_n;       // 參考麥 (回授中和前)
#if ANC_TACH
            diag_snap[1u * ANC_DIAG_SNAP + j] = anc_tach_input();   // tach 輸入 (Slot 3)
            diag_snap[2u * ANC_DIAG_SNAP + j] = anc_tach_angle();   // 轉子角度 (圈，0..1)
#else
            diag_snap[1u * ANC_DIAG_SNAP + j] = f_leak;    // 回授估計 F̂y
            diag_snap[2u * ANC_DIAG_SNAP + j] = u_hat_n;   // 帶通後、送進 W 的參考
#endif
            diag_snap[3u * ANC_DIAG_SNAP + j] = y_n;       // 限幅前的 y
            diag_snap[4u * ANC_DIAG_SNAP + j] = d_n;       // 誤差麥
            diag_snap_idx = (j + 1u < ANC_DIAG_SNAP) ? (j + 1u) : 0u;
            if (diag_snap_n < ANC_DIAG_SNAP) diag_snap_n++;
        }
#endif
        float y_abs = (y_n < 0.0f) ? -y_n : y_n;
        if (y_abs > y_peak) y_peak = y_abs;
        bool rescaled = false;
#if ANC_RESCALE
        // 4a. 防飽和 (anc_fxnlms.h 的 ANC_RESCALE): W 正在更新時 |y| 超過限幅，把 W 乘上 限幅 / |y|，這個 y 剛好等於
        //     限幅，W 不再越積越大。連同還沒套用的累積漏洩一起立刻套用 (2048 次乘法)。y 停在限幅後，大約每個
        //     主音週期才再縮一次
        if ((wait_samples == 0u) && (trip_reason == ANC_TRIP_NONE) && on_req && (sw_gain >= 1.0f)
            && (y_abs > ANC_SAFE_OUTPUT_LIMIT))
        {
            float g = ANC_SAFE_OUTPUT_LIMIT / y_abs;
#if ANC_TACH
            anc_tach_scale(g);
#else
            lms_leak_2048(w_coeffs, leak_acc * g);
            leak_acc   = 1.0f;
            leak_count = 0;
#endif
            y_n *= g;
            rescaled = true;
        }
#endif
        bool clipped = !rescaled && (y_abs > ANC_SAFE_OUTPUT_LIMIT);
        if (clipped)
        {
            y_n = (y_n > 0.0f) ? ANC_SAFE_OUTPUT_LIMIT : -ANC_SAFE_OUTPUT_LIMIT;
            n_clip++;
        }
#if ANC_DIAG
        if ((wait_samples == 0u) && (trip_reason == ANC_TRIP_NONE) && on_req)   // 每 ANC_DIAG_TICK_MS 一筆的統計
        {
            dg_n++;
            if (clipped || rescaled) dg_clip++;   // 到限幅的取樣: 截斷或防飽和縮放
            if (y_abs > dg_ypk) dg_ypk = y_abs;
            dg_x  += x_n * x_n;
#if ANC_TACH
            {
                float tin = anc_tach_input();
                dg_fy += tin * tin;   // tach 輸入；u 不用，留 0
            }
#else
            dg_fy += f_leak * f_leak;
            dg_u  += u_hat_n * u_hat_n;
#endif
            dg_y  += y_n * y_n;   // 限幅後
            dg_e  += d_n * d_n;
            if (dg_n >= ANC_DIAG_TICK) diag_store();
        }
#endif

        // 4b. 發散保護 (anc_fxnlms.h 的 ANC_TRIP_*): ANC 啟動後追蹤截斷比例、過零率與 |y| 峰值；判定後 y 淡出到 0。
        //     只在輸出完全打開時累計 (關閉與淡入淡出期間 W 停住，平均值保留)
        bool guard_on = (trip_reason == ANC_TRIP_NONE) && (wait_samples == 0u) && on_req && (sw_gain >= 1.0f);
        if (guard_on)
        {
            bool neg = (y_n < 0.0f);
            clip_avg += ANC_TRIP_ALPHA * ((clipped ? 1.0f : 0.0f) - clip_avg);
            zc_avg   += ANC_TRIP_ALPHA * (((neg != y_neg) ? 1.0f : 0.0f) - zc_avg);
            zc_wt    += ANC_TRIP_ALPHA * (1.0f - zc_wt);
            y_hold    = (y_abs > y_hold) ? y_abs : y_hold * (1.0f - ANC_TRIP_ALPHA);
            y_neg     = neg;
            // 發散保護之二: 帶通內誤差麥的平均，(重新) 開始時從基準起算；比基準大 ANC_TRIP_ERR_DB 就判定
            if (!err_on_init)
            {
                err_on      = (err_ref_wt > 0.0f) ? err_ref / err_ref_wt : e2_band;
#if ANC_TRIP_ERR_F0
                q_on        = (q_ref_wt > 0.0f) ? q_ref / q_ref_wt : q_n;   // 轉速代理也從量基準時的值起算
#endif
                err_on_init = true;
            }
#if ANC_GATE
            // 突發聲閘門 (anc_fxnlms.h 的 ANC_GATE_*): 快平均比這裡的平均大 ANC_GATE_DB 就關上，回到門檻下再關
            // ANC_GATE_HOLD_MS；連續關到 ANC_GATE_MAX_MS 就放開 (一直很大，不是突發聲)，等回到門檻下才重新啟用
            {
                bool loud = (gate_fast > gate_lim * err_on);
                if (!gate_armed)
                {
                    gate_armed = !loud;
                }
                else if (loud || (gate_hold > 0u))
                {
                    if (gate_len == 0u) gate_events++;
                    gate_hold = loud ? ANC_GATE_HOLD_N : (gate_hold - 1u);
                    gated     = true;
                    gate_samples++;
                    if (++gate_len >= ANC_GATE_MAX_N)
                    {
                        gate_armed = false;
                        gate_hold  = 0u;
                        gate_len   = 0u;
                    }
                }
                else
                {
                    gate_len = 0u;
                }
            }
            if (!gated)
#endif
            {
                err_on += ANC_ERR_ALPHA * (e2_band - err_on);
#if ANC_TRIP_ERR_F0
                if (q_n > 0.0f)
                {
                    q_on += ANC_ERR_ALPHA * (q_n - q_on);   // 同樣的平均，基準才能照風扇聲的變化放大
                }
#endif
            }
            if (clip_avg > ANC_TRIP_CLIP_FRACTION)
            {
                anc_trip(ANC_TRIP_CLIP);
            }
            else if ((err_ref_wt > 0.5f) && err_over())
            {
                anc_trip(ANC_TRIP_ERR);
            }
#if !ANC_TACH
            // 發散保護之四: W 的能量。W 每個取樣都在更新，一輪 (0.33 ms) 裡混了不同時間的係數，對門檻判斷沒有影響
            {
                const float ANC_PM *wp = &w_coeffs[w2_pos];
                float acc = 0.0f;
                int j;
                for (j = 0; j < ANC_TRIP_W2_CHUNK; j++)
                {
                    acc += wp[j] * wp[j];
                }
                w2_acc += acc;
                w2_pos += (uint32_t)ANC_TRIP_W2_CHUNK;
                if (w2_pos >= (uint32_t)ANC_W_TAPS)
                {
                    w2_last = w2_acc;
                    w2_acc  = 0.0f;
                    w2_pos  = 0u;
                    if ((w2_last > ANC_TRIP_W2) && (trip_reason == ANC_TRIP_NONE))
                    {
                        anc_trip(ANC_TRIP_W);
                    }
                }
            }
#endif
        }
        if (trip_reason != ANC_TRIP_NONE)
        {
            y_n *= out_gain;
            if (out_gain > 0.0f)
            {
                out_gain = (out_gain > ANC_TRIP_FADE_STEP) ? (out_gain - ANC_TRIP_FADE_STEP) : 0.0f;
            }
            else if (quiet_samples < ANC_TRIP_QUIET_SAMPLES)
            {
                quiet_samples++;   // 升頻濾波器的拖尾和 DMA 緩衝都歸零後，main loop 才印 log
            }
        }

        // 4c. 喇叭輸出開關: sw_gain 在 ANC_SWITCH_FADE_MS 內線性淡入 / 淡出
        y_n *= sw_gain;
        if (on_req)
        {
            sw_gain = (sw_gain < 1.0f - ANC_SWITCH_STEP) ? (sw_gain + ANC_SWITCH_STEP) : 1.0f;
        }
        else if (sw_gain > 0.0f)
        {
            sw_gain = (sw_gain > ANC_SWITCH_STEP) ? (sw_gain - ANC_SWITCH_STEP) : 0.0f;
        }
        else if (off_quiet < ANC_TRIP_QUIET_SAMPLES)
        {
            off_quiet++;   // 升頻濾波器的拖尾和 DMA 緩衝都歸零後，main loop 才印
        }

        // 4d. 發散保護之二的基準: 喇叭沒出聲時 (開機等待、判定後淡出完、輸出關上淡出完) 帶通內誤差麥的均方
        if ((wait_samples != 0u) || ((trip_reason != ANC_TRIP_NONE) && (quiet_samples >= ANC_TRIP_QUIET_SAMPLES))
            || (!on_req && (off_quiet >= ANC_TRIP_QUIET_SAMPLES)))
        {
            err_ref    += ANC_ERR_REF_ALPHA * (e2_band - err_ref);
            err_ref_wt += ANC_ERR_REF_ALPHA * (1.0f - err_ref_wt);
#if ANC_TRIP_ERR_F0
            if (q_n > 0.0f)   // 量基準時的轉速 (ANC_TRIP_ERR_F0)
            {
                q_ref    += ANC_ERR_REF_ALPHA * (q_n - q_ref);
                q_ref_wt += ANC_ERR_REF_ALPHA * (1.0f - q_ref_wt);
            }
#endif
        }

        // 4e. 發散保護之三 (anc_fxnlms.h 的 ANC_TRIP_LOW_*): 實際送出的 y 經低通後的均方。低通每個取樣都跑，
        //     平均和 4b 一樣只在輸出完全打開時累計；超過門檻就判定，下一個取樣起淡出
        float y_low = low_filter(y_n);
        if (guard_on && (trip_reason == ANC_TRIP_NONE))
        {
            low_avg += ANC_TRIP_ALPHA * (y_low * y_low - low_avg);
            if (low_avg > low_lim)
            {
                anc_trip(ANC_TRIP_LOW);
            }
        }

#if !ANC_TACH   // 5.-6. 只給參考麥的 FxNLMS: 回授中和用的 y 歷史、x'
        // 5. 雙鏡像更新抗噪輸出歷史 (寫入限幅、乘過保護與開關增益後實際送出的 y_n)
        y_history[y_buf_idx] = y_n;
        y_history[y_buf_idx + ANC_Y_HIST_SIZE] = y_n;
        if (++y_buf_idx >= ANC_Y_HIST_SIZE) y_buf_idx = 0;

        // 6. 【次級路徑濾波】計算濾波參考訊號 x'(n) = Ŝ * X
        float x_prime_n = fir_conv_2048(s_hat_rev, px - (ANC_S_TAPS - 1));
#if ANC_UPDATE_BAND_ON
        // 6b. x' 再經同一個參考帶通 (anc_fxnlms.h 的 ANC_UPDATE_BAND)，和 7. 的 e 一致。每個取樣都跑 (等待期間也是)
        x_prime_n = anc_ref_band_filter(&xf_band, x_prime_n);
#endif
        x_filt_history[anc_buf_idx] = x_prime_n;
        x_filt_history[anc_buf_idx + ANC_X_HIST_SIZE] = x_prime_n;
#endif

        // 7. 誤差訊號。ANC_UPDATE_BAND: 用 2c 帶通後的誤差麥，W 只往降低帶通內誤差的方向更新
        //    tach 版不經帶通 (ANC_UPDATE_BAND_ON 是 0): 窄頻更新本身只對 k f0 解調，帶通只會在那裡多加相位
#if ANC_UPDATE_BAND_ON
        float e_n = e_band;
#else
        float e_n = d_n;
#endif

        // 8. 功率追蹤: IIR 平滑的 x' 短期平均功率 (等待期間照常更新，ANC 啟動時已收斂)。ANC_UPDATE_BAND 時是帶通後的 x'
#if !ANC_TACH
        px_power = ANC_PWR_SMOOTH_ALPHA * px_power + ANC_PWR_SMOOTH_BETA * (x_prime_n * x_prime_n);
#endif

        // 9. NLMS 權重更新，梯度下降: e = d + S*y，e 對 w 的梯度是 x'，所以
        //    w -= mu * e * x' / (ANC_W_TAPS * Px' + eps)
        //    ANC_UPDATE_BAND: e、x' 都經過同一個帶通 BP，BP*e 對 w 的梯度就是 BP*x'
        //    (舊版是 w += ...，y 送出時又不反相，等於往誤差變大的方向更新；Ŝ 與 S 同極性，負號必須在這裡)
        //    漏洩累積後每 ANC_LEAK_INTERVAL 個取樣統一套用，防止阻帶發散
        if (wait_samples == 0u)
        {
            // 判定發散後 W 停住，保留當時的值；輸出關閉與淡入淡出期間也停住 (誤差麥聽不到完整的輸出)。
            // ANC_GATE_W: 突發聲閘門關著時也停住 (4b)
#if ANC_GATE && ANC_GATE_W
            bool learn = !gated;
#else
            bool learn = true;
#endif
            if ((trip_reason == ANC_TRIP_NONE) && on_req && (sw_gain >= 1.0f) && learn)
            {
#if ANC_TACH
                anc_tach_update(e_n);   // tach 版: 各階 w_k -= e C_k exp(-j k phi)，漏洩也在裡面 (anc_tach.c)
#else
                float p_eff = px_power * (float)ANC_W_TAPS + ANC_EPSILON;
                float grad_step = -(ANC_MU / p_eff) * e_n;
                const float *pxf = &x_filt_history[anc_buf_idx + ANC_X_HIST_SIZE]; // 指向 x'(n)
                lms_update_2048(w_coeffs, pxf - (ANC_W_TAPS - 1), grad_step);
                leak_acc *= (1.0f - ANC_LEAK);
                if (++leak_count >= ANC_LEAK_INTERVAL)
                {
                    lms_leak_2048(w_coeffs, leak_acc);
                    leak_acc   = 1.0f;
                    leak_count = 0;
                }
#endif
            }
            if (run_samples != 0xFFFFFFFFu) run_samples++;
#if (ANC_AUTO_OFF_S > 0u)
            if (!auto_off_done && (run_samples >= ANC_AUTO_OFF_S * ANC_CORE_FS))
            {
                auto_off_done = true;
                out_req = false;   // 下一個取樣開始淡出 (3b)
            }
#endif
        }
        else
        {
            wait_samples--;   // 延遲啟動中: W 維持 0，y = 0
        }

        // 10. 循環指標自增
        if (++anc_buf_idx >= ANC_X_HIST_SIZE) anc_buf_idx = 0;

        // 11. 升頻: y(n) 補零 (乘 ANC_DECIM 補回通帶增益) 後經同一濾波器去鏡像，寫入 ANC_DECIM 個 TDM4 frame
        //   - 喇叭端 (J18): 左聲道(Tip)靜音=0，右聲道(Ring)輸出抗噪波
        //   - 監聽端 (J4/J17): 左聲道(Tip)=Error Mic, 右聲道(Ring)=Ref Mic (192 kHz 原始訊號)
        for (k = 0; k < ANC_DECIM; k++)
        {
            float y_hi = anc_rate_filter(&int_y, (k == 0) ? (float)ANC_DECIM * y_n : 0.0f);
            int  *pt   = &pTxBuf[i + 4 * k];
            const int *pf = &pRxBuf[i + 4 * k];
            pt[0] = 0;                  // J18 左聲道 (Tip): 自動靜音 = 0
            pt[1] = float_to_q31(y_hi); // J18 右聲道 (Ring): 抗噪波 y (不另外反相，見 anc_fxnlms.h)
            pt[2] = pf[0];              // J17 左聲道 (Tip): 原始 Error Mic
            pt[3] = pf[1];              // J17 右聲道 (Ring): 原始 Reference Mic
        }

        n_core++;
        ref_sum += x_n * x_n;
        err_sum += d_n * d_n;
    }

    // 狀態統計，main loop 由 ANC_Get_Status 讀出
    st_samples += n_core;
    st_clipped += n_clip;
    st_ref_sum += ref_sum;
    st_err_sum += err_sum;
    if (y_peak > st_y_peak) st_y_peak = y_peak;
}

bool ANC_Is_Running(void)
{
    return wait_samples == 0u;
}

void ANC_Get_Status(ANC_Status *st)
{
    uint32_t n = st_samples;
    float w2 = 0.0f;
#if !ANC_TACH
    int j;
#endif

    st->samples = n;
    st->clipped = st_clipped;
    st->ref_ms  = (n > 0u) ? st_ref_sum / (float)n : 0.0f;
    st->err_ms  = (n > 0u) ? st_err_sum / (float)n : 0.0f;
    st->y_peak  = st_y_peak;
    st_samples  = 0u;
    st_clipped  = 0u;
    st_ref_sum  = 0.0f;
    st_err_sum  = 0.0f;
    st_y_peak   = 0.0f;

    st->running = (wait_samples == 0u);
    st->tripped = (trip_reason != ANC_TRIP_NONE);
    st->output_on = out_req;
    st->seconds = st->running ? (float)run_samples / (float)ANC_CORE_FS
                              : -(float)wait_samples / (float)ANC_CORE_FS;
#if ANC_TACH
    st->p_x     = 0.0f;   // tach 版沒有 x'
    w2          = anc_tach_w2();
#else
    st->p_x     = px_power * (float)ANC_W_TAPS;
    for (j = 0; j < ANC_W_TAPS; j++)
    {
        w2 += w_coeffs[j] * w_coeffs[j];
    }
#endif
    st->w_energy = w2;
}

bool ANC_Get_Trip(ANC_Trip *t)
{
    ANC_Trip_Reason r = trip_reason;
    if ((r == ANC_TRIP_NONE) || (quiet_samples < ANC_TRIP_QUIET_SAMPLES))
    {
        return false;   // 淡出中也回 false: printf 會讓核心暫停，DMA 重播最後的緩衝，輸出卡在當時的值
    }
    t->reason    = r;
    t->seconds   = trip_seconds;
    t->clip_frac = trip_clip;
    t->y_peak    = trip_peak;
    t->freq_hz   = trip_hz;
    t->err_db    = (trip_err > 0.0f) ? 10.0f * log10f(trip_err) : -99.0f;
    t->err_base_db = (trip_scale > 1.0f) ? 10.0f * log10f(trip_scale) : 0.0f;
#if ANC_TRIP_ERR_F0
    t->f0_hz      = (trip_q_on > 0.0f) ? ANC_ERR_F0_REF_HZ * powf(trip_q_on, 1.0f / (float)ANC_TRIP_ERR_F0_EXP) : 0.0f;
    t->f0_base_hz = (trip_q_ref > 0.0f) ? ANC_ERR_F0_REF_HZ * powf(trip_q_ref, 1.0f / (float)ANC_TRIP_ERR_F0_EXP) : 0.0f;
#else
    t->f0_hz      = 0.0f;
    t->f0_base_hz = 0.0f;
#endif
    t->low_dbfs  = (trip_low > 0.0f) ? 10.0f * log10f(trip_low) : -199.0f;
    t->w2        = trip_w2;
    return true;
}

/** @brief 已判定發散、輸出還沒完全靜音 (淡出中，或等升頻濾波器與 DMA 緩衝歸零)。這時 printf 會讓輸出卡住 */
bool ANC_Trip_Pending(void)
{
    return (trip_reason != ANC_TRIP_NONE) && (quiet_samples < ANC_TRIP_QUIET_SAMPLES);
}

/** @brief 打開 / 關閉喇叭輸出。中斷在下一個取樣看到後淡入或淡出 (ANC_SWITCH_FADE_MS)，關閉期間 W 停住 */
void ANC_Set_Output(bool on)
{
    out_req = on;
}

bool ANC_Output_Requested(void)
{
    return out_req;
}

/** @brief 要求中斷重新開始，等它做完 (下一個區塊開頭，約 21 us)。約 0.1 s 內沒做完 (中斷沒在跑) 就回 false */
bool ANC_Restart(void)
{
    uint32_t n;
    restart_req = true;
    for (n = 0u; restart_req && (n < 20000000u); n++)
    {
    }
    return !restart_req;
}

ANC_State ANC_Get_State(void)
{
    if (trip_reason != ANC_TRIP_NONE) return ANC_STATE_TRIPPED;
    if (wait_samples != 0u)           return ANC_STATE_WAIT;
    return out_req ? ANC_STATE_ON : ANC_STATE_OFF;
}

/** @brief 輸出已關、淡出完並維持 0 ANC_TRIP_QUIET_MS。off_quiet 在每次切換時歸零，剛要求關閉時不會誤報 */
bool ANC_Output_Quiet(void)
{
    return !out_req && (off_quiet >= ANC_TRIP_QUIET_SAMPLES);
}

bool ANC_Get_Auto_Off(float *seconds)
{
    if (!auto_off_done || !ANC_Output_Quiet()) return false;
    *seconds = off_seconds;
    return true;
}

/** @brief 突發聲閘門 (ANC_GATE) 這次 (重新) 開始後關過幾次、一共幾 ms。判定或關閉後保護之二不再累計，數字就停住 */
void ANC_Get_Gate(uint32_t *events, float *ms)
{
    *events = gate_events;
    *ms     = (float)gate_samples * (1000.0f / (float)ANC_CORE_FS);
}

#if ANC_DIAG
/** @brief 診斷紀錄的狀態歷史 (main loop 在判定、輸出歸零後讀；那時中斷已經不再寫入) */
uint32_t ANC_Diag_History(const ANC_Diag_Rec **ring)
{
    *ring = diag_hist;
    return diag_hist_n;
}

/** @brief 判定前最後 ANC_DIAG_SNAP 個核心取樣的快照 */
uint32_t ANC_Diag_Snapshot(const float **sig, uint32_t *oldest)
{
    *sig    = diag_snap;
    *oldest = (diag_snap_n < ANC_DIAG_SNAP) ? 0u : diag_snap_idx;
    return diag_snap_n;
}
#endif
