#ifndef _ANC_TACH_H_
#define _ANC_TACH_H_

#include <stdint.h>
#include <stdbool.h>

// 風扇轉速計 (tach) 當參考的窄頻 FxLMS，ANC_TACH 建置用 (anc_fxnlms.h)。2026-12-03 加。
// 演算法和 FxNLMS 專案 tach_sim.py 的 run_tach 相同 (逐階發散保護除外，見下):
//   - 轉子角度: tach 每轉 2 個脈衝，兩個脈衝相隔 180 度 (2026-11-25 量)，所以每個上升緣是半圈。核心取樣時的角度
//     由最後一個上升緣，以最近 ANC_TACH_REVS 圈的平均轉速外插 (tach_sim.causal_rotor)。
//   - 每一階 k 一個複數權重 w_k，y = sum_k Re(w_k exp(j k phi))。
//   - 更新 w_k -= e C_k exp(-j k phi)，C_k = s mu conj(Ŝ_k) / (|Ŝ_k|^2 + 底)，Ŝ_k = Ŝ(k f0)。
//     C_k 由 tools/tach_table.py 依 Ŝ 算好 (f0 每 0.5 Hz 一列，用時線性內插)，開機時從電腦讀進來
//     (Audio_Talkthrough_I2S.c 的 ANC_TACH_TABLE_FILE)。s 是依轉速的步長縮放，讓等效迴路的最大放大量不超過
//     3 dB (tach_sim.step_schedule)；只照 1/|Ŝ_k|^2 正規化，30%、50% duty 在模擬裡會發散。
//     表裡記著算表用的 Ŝ 的雜湊，和韌體正在用的 Ŝ 不同就不用 (輸出一直是 0，開機訊息會說)。
//   - 漏洩、輸出限幅、防飽和、發散保護、輸出開關都和 FxNLMS 共用 (anc_fxnlms.c)。
//   - 參考麥、F̂ 的回授中和和 2048 階的 W 都不用。
// 沒做的: tach_sim 的逐階發散保護 (某一階的殘差比 ANC 關大 3 dB 就關掉那一階)。它要 ANC 關時各轉速的準位，
// 韌體沒有；只開 1、6 階時，模擬的 S 誤差情況都沒有一階發散 (2026-11-26)。1、5、6 階 (2026-12-11 10:58 起):
// 100%、50%、30% 和 50→100% 切換的模擬都沒有一階要關 (2026-12-10，沒加 S 誤差)，100% 上板也穩 (2026-12-11)。
// 1、5、6、12 階 (2026-12-11 16:48 起的預設，f0 125-625 Hz；12 f0 在 150-4000 Hz 內才開，即 f0 <= 333 Hz): 50% 時帶通內
// 最強的 12 f0 原本沒消。模擬 (50%、30%、50→100% 切換，Ŝ = S 加 6 種 S 誤差) 都沒發散；上板 50%<->100% 換轉速和 30%
// 都穩 (2026-12-11)，12 f0 在 50% 降 13-18 dB、30% 降 18 dB，其他階不變。
//
// tach 接法 (2026-12-03): J16 Tip 經 100 kohm 串聯電阻接風扇 tach，Sleeve 接風扇 GND，Ring 不接；轉速計留在線上當
// 提升電阻。J16 的輸入級約 9.9 kohm、AC 耦合 1.45 Hz，所以 5.1 V 峰對峰的 tach 到 ADC 約 0.46 V 峰對峰。
// 量 S / F 時 (APP_MODE_PATH_MEASURE) J16 要換回 US205 的線。

#define ANC_TACH_SLOT        3       // J16 Tip = AIN3 = TDM Slot 3 (Audio_Talkthrough_I2S.c 的 J16_CHIRP_SLOT)
#define ANC_TACH_PPR         2       // 每轉幾個脈衝
#define ANC_TACH_REVS        8       // f0 用最近幾圈的平均 (tach_sim.causal_rotor)
#define ANC_TACH_F0_MIN      50.0f   // 鎖定的轉速範圍 (Hz)；超出就當作沒有 tach
#define ANC_TACH_F0_MAX      1000.0f
#define ANC_TACH_MIN_PP      0.004f  // 峰對峰值 (ADC 滿刻度 = 1) 小於這個不找邊緣。預計約 0.14
#define ANC_TACH_ENV_TAU_S   0.1f    // 峰值包絡的衰減時間常數
#define ANC_TACH_FADE_MS     10u     // 一階開或關 (失鎖、轉速出了表的範圍) 時的淡入淡出
#define ANC_TACH_MAX_ORDERS  8u      // 表最多幾階
#define ANC_TACH_MAX_K       64u     // 階數上限
#define ANC_TACH_TABLE_MAX   8192u   // 表的 float 數上限 (列數 x 階數 x 2)，放 L2

// 步長表檔 (tools/tach_table.py 寫，measurements/anc_paths/tach_table.bin)，little-endian:
//   0   "ANCT"
//   4   uint32  版本 1
//   8   uint32  核心取樣率 (48000)
//   12  uint32  階數 n (1..ANC_TACH_MAX_ORDERS)
//   16  uint32  列數 r (>= 2)
//   20  float32 第 0 列的 f0 (Hz)
//   24  float32 列與列的 f0 間隔 (Hz)
//   28  uint32  算表用的 Ŝ 的雜湊: FNV-1a 32 位元，對 2048 個 float32 係數 (自然順序) 的 little-endian 位元組
//   32  uint32  各階的 k，8 個 (沒用的填 0)
//   64  float32 tau (s)、最大放大量 (dB)、開階的頻帶下限、上限 (Hz)，只供列印
//   80  48 bytes ASCII 註記
//   128 float32 [r][n][2]: 每列每階 C_k 的實部、虛部；0 = 這一階在這個轉速不開
#define ANC_TACH_TABLE_HEAD  128u
#define ANC_TACH_TABLE_NOTE  48u

typedef enum
{
    ANC_TACH_TABLE_OK = 0,
    ANC_TACH_TABLE_NONE,      // 沒有檔案 (呼叫端判斷) 或還沒載入
    ANC_TACH_TABLE_FORMAT,    // 表頭不對 (不是 ANCT、版本、取樣率、階數)
    ANC_TACH_TABLE_SIZE,      // 列數或資料長度不對
    ANC_TACH_TABLE_VALUES,    // 有 NaN 或大得不合理的值
    ANC_TACH_TABLE_S_HAT      // 算表用的 Ŝ 不是韌體正在用的 Ŝ
} ANC_Tach_Table_Result;

typedef struct
{
    uint32_t n_orders;
    uint32_t orders[ANC_TACH_MAX_ORDERS];
    float    f0_first, f0_last;   // 表的轉速範圍 (Hz)
    float    tau, max_db, band_lo, band_hi;
    char     note[ANC_TACH_TABLE_NOTE + 1u];
} ANC_Tach_Table_Info;

// main loop 讀的狀態 (ANC_Tach_Get_Status)
typedef struct
{
    bool     locked;      // 轉速已鎖定 (連續 ANC_TACH_REVS 圈的上升緣，間隔合理)
    bool     table_ok;    // 步長表已載入，而且是用正在用的 Ŝ 算的
    float    f0;          // 轉速 (Hz)，最近 ANC_TACH_REVS 圈的平均；沒鎖定時 0
    float    level_db;    // tach 方波的半峰對峰值，dB re ADC 滿刻度 (峰值包絡)
    uint32_t edges;       // 開機以來接受的上升緣數
    uint32_t lost;        // 失鎖次數 (上升緣間隔不合理或逾時)
    uint32_t rejected;    // 太早到、當成雜訊丟掉的上升緣數
    uint32_t active;      // 目前開著的階數
} ANC_Tach_Status;

// 讀檔函式 (Audio_Talkthrough_I2S.c 包 fread): 讀 bytes 個位元組到 dst，回傳讀到幾個
typedef uint32_t (*ANC_Tach_Read)(void *dst, uint32_t bytes, void *ctx);

// main loop / 開機用
ANC_Tach_Table_Result ANC_Tach_Load_Table(ANC_Tach_Read rd, void *ctx);   // ANC_Set_Paths 之後、SPORT 開始之前
const char *ANC_Tach_Table_Text(ANC_Tach_Table_Result r);
bool ANC_Tach_Get_Table(ANC_Tach_Table_Info *ti);    // 表的內容 (開機訊息)；沒有有效的表時回 false
void ANC_Tach_Get_Status(ANC_Tach_Status *st);

// anc_fxnlms.c 用 (中斷裡，ANC_Process_Block 的各步)
void  anc_tach_init(const float *s_hat);      // ANC_Init: 狀態歸零，記下編進來的 Ŝ 的雜湊 (自然順序，ANC_S_TAPS 個)
void  anc_tach_set_s_hat(const float *s_hat); // ANC_Set_Paths 換了 Ŝ: 重算雜湊，不符的表作廢
void  anc_tach_frames(const int *pf);         // 1. 一個核心取樣的 ANC_DECIM 個 TDM4 frame (pf[4 k + ANC_TACH_SLOT])
float anc_tach_output(void);                  // 4. 這個核心取樣的 y (限幅前)
void  anc_tach_scale(float g);                // 4a. 防飽和: 所有 w 乘上 g
void  anc_tach_update(float e);               // 9. 用誤差麥 e 更新 w (呼叫端判斷能不能更新)
void  anc_tach_restart(void);                 // anc_restart: w = 0
float anc_tach_w2(void);                      // sum |w_k|^2
float anc_tach_input(void);                   // 最後一個 frame 的 tach 輸入 (ANC_DIAG 快照)
float anc_tach_angle(void);                   // 這個核心取樣的轉子角度，圈 (0..1) (ANC_DIAG 快照)
float anc_tach_f0(void);                      // 目前的 f0 (Hz)；沒鎖定時 0

#endif /* _ANC_TACH_H_ */
