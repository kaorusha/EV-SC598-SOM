#ifndef _ANC_FXNLMS_H_
#define _ANC_FXNLMS_H_

#include <stdint.h>
#include <stdbool.h>
#include "second_path.h"
#include "feedback_path.h"
#include "anc_rate.h"

// 取樣率: codec 192 kHz，ANC 核心 48 kHz (192 kHz 每 ANC_DECIM 個 frame 算一次，降頻 / 升頻濾波見 anc_rate.h)
#define ANC_CORE_FS         48000u

// 參考訊號 (2026-12-03 加): 0 = 參考麥的 FxNLMS (Release 建置)。1 = 風扇轉速計 (tach) 的窄頻 FxLMS (anc_tach.h)，
// CCES 的 Tach 建置組態 (Release 加 ANC_TACH=1) 用。tach 版不用參考麥、F̂ 的回授中和和 W；限幅、防飽和、發散保護、
// 輸出開關、按鍵和 ANC_DIAG 都一樣。它的步長表 (tools/tach_table.py) 要用正在用的 Ŝ 算，否則輸出一直是 0
#ifndef ANC_TACH   // 建置組態可以設定
#define ANC_TACH            0
#endif

// 演算法配置常數 (以下取樣數、步長、時間常數皆以 48 kHz 核心取樣為單位)
#define ANC_W_TAPS          2048    // 主自適應濾波器階數 W(z)，42.7 ms (192 kHz 核心時 1024 階僅 5.3 ms)

// 次級路徑與反饋路徑長度直接對齊標頭檔定義 (單一真實來源，不重複定義)
#define ANC_S_TAPS          (SECOND_PATH_TAPS)
#define ANC_F_TAPS          (FEEDBACK_PATH_TAPS)

// 歷史緩衝區容量自動推導 (編譯期自動取 max，對齊 Python 邏輯)
#define ANC_X_HIST_SIZE     ((ANC_W_TAPS > SECOND_PATH_TAPS) ? (ANC_W_TAPS) : (SECOND_PATH_TAPS))
#define ANC_Y_HIST_SIZE     (FEEDBACK_PATH_TAPS)

// 迴路內參考帶通 (anc_ref_band.h): 回授中和後、送進 W 與 Ŝ 之前。誤差麥只在 W 的更新 (ANC_UPDATE_BAND) 與
// 發散保護之二裡經過同一個帶通
#define ANC_REF_BAND_NONE       0   // 不濾波
#define ANC_REF_BAND_400_1500   1   // 100% duty 只消 600 Hz。第一次 ANC 實測先用這個
#define ANC_REF_BAND_400_5000   2   // 30-100% duty 的轉速音與 BPF (100% duty 的 BPF 要 y 約 0.7，限幅 0.9 夠用)
#define ANC_REF_BAND_400_4000   3   // 400-5000 的上緣降到 4 kHz: 10.8 kHz 從 -34.6 降到 -43.7 dB，3.6 kHz -1.3 dB
#define ANC_REF_BAND            ANC_REF_BAND_400_4000   // 2026-11-18 實驗室: 每個音調都比 400-5000 消得多

// 正規化步長 mu: w -= mu * e * x' / (ANC_W_TAPS * x' 功率 + ANC_EPSILON)，不另設上限
// (舊的步長上限 0.005 加上 ANC_EPSILON 0.005，讓步長固定在 0.005、W 幾乎不動，已移除)
#if (ANC_REF_BAND == ANC_REF_BAND_NONE)
#define ANC_REF_BAND_NAME   "none"
#define ANC_MU              0.002f   // 不濾波: x' 幾乎都是 Ŝ 共振附近的低頻，300 Hz 單音穩定上限 0.0064；FxNLMS.py 模擬 0.01 會在低頻發散
#elif (ANC_REF_BAND == ANC_REF_BAND_400_1500)
#define ANC_REF_BAND_NAME   "400-1500 Hz"
#define ANC_MU              0.01f    // 2026-11-09 模擬 100% duty、限幅 0.2: 穩定，602 Hz 降 20.8 dB
#elif (ANC_REF_BAND == ANC_REF_BAND_400_5000)
#define ANC_REF_BAND_NAME   "400-5000 Hz"
#define ANC_MU              0.01f    // 各音調的穩定上限最小約 0.033 (30% duty 的 1132 Hz)；FxNLMS.py 模擬 30-100% duty 都穩定
#elif (ANC_REF_BAND == ANC_REF_BAND_400_4000)
#define ANC_REF_BAND_NAME   "400-4000 Hz"
#define ANC_MU              0.01f    // 2026-12-07 從 0.02 改回 0.01 (使用者決定，比較保險)。0.02 時:
                                     //   - 開著 ANC 從 100% 降到 50%: 12/07 兩次都在約 0.3 s 內發散 (W2 4-10 倍，y 到 0.78，
                                     //     保護之二擋下)；12/02 兩次中一次在 150-300 Hz 發散 (保護之三的起因)。12/01 μ 0.01 兩次都沒事
                                     //   - 12/07 50% 時外面有人測風扇，SW4 一開 W2 在 0.25 s 內從 220 變成 44 000 (保護之四的起因)
                                     // 0.02 的好處 (12/02 加倍時，同一天和 0.01 比): 100% (596 Hz) f0 多降 2.7、6 f0 多降 3.1 dB，
                                     // 總量 +0.8 dB(A)；50% 6 f0 殘量低 2.6 dB；模擬 100% duty f0 19.0 -> 21.9 dB。改回 0.01 就沒有這些。
                                     // 0.02 的其他代價: f0 旁約 20 Hz 被抬高的雜訊多約 2 dB；帶通外 7-9 kHz 的音大 1.5-3 dB。
                                     // 400-5000 時 W 從帶通上緣學到 10.8 kHz (18 f0)；4 kHz 上緣讓 y 的 18 f0 少 22 dB (2026-11-18
                                     // 實測)。誤差麥 7-12 kHz 的變大不是它造成的，是風扇 18 f0 自己的起伏 (見 ANC_UPDATE_BAND)
#else
#error "unknown ANC_REF_BAND"
#endif
#define ANC_LEAK            0.00001f // 每個核心取樣的漏洩係數 (防止阻帶發散，時間常數 2.1 s)
#define ANC_LEAK_INTERVAL   16       // 每 16 個核心取樣套用一次累積漏洩 (逐取樣套用每 tap 多 1 cycle)
#define ANC_EPSILON         1e-11f   // 正規化分母底限，板子單位 (ADC 滿刻度 = 1)。暫定值，由 8/4 錄音換算:
                                     // 帶通後的 ANC_W_TAPS * x' 功率在 20% duty 約 8e-12、100% 約 1.4e-8。
                                     // 該設為風扇關閉時的量級: 看 ANC 狀態列印的 Px' (Audio_Talkthrough_I2S.c)
#define ANC_PWR_SMOOTH_ALPHA 0.999f  // 功率估計 IIR 平滑常數 (歷史權重，時間常數 1000 取樣 = 20.8 ms)
#define ANC_PWR_SMOOTH_BETA  0.001f  // 功率估計 IIR 平滑常數 (新值權重，與 ALPHA 相加為 1)
#define ANC_SAFE_OUTPUT_LIMIT 0.90f  // 輸出限幅 (約 -0.9 dBFS)。2026-11-16 喇叭測試 (APP_MODE_SPEAKER_TEST): 3614 Hz 0.72 加
                                     // 602 Hz 0.20 (峰值 0.92) 連放 5 分鐘、單音到 1.0 都沒有失真或壓縮。100% duty 約需
                                     // 0.24 (600 Hz) + 0.65-0.92 (3.6 kHz，隨出風口前方的環境變)；30%、50% duty 都在 0.08 以下。
                                     // 測過的只是兩個純音 (RMS 0.53)；發散時持續截斷會接近 RMS 0.9，要看狀態列的 clip
#define ANC_START_DELAY_S   15u      // 開機後 ANC 先關閉這麼多秒 (y = 0、W 不更新，功率估計照常)，
                                     // 同一段錄音前段是關、後段是開；也留時間離開出風口前方

// 發散保護: ANC 啟動後，限幅前 |y| 超過 ANC_SAFE_OUTPUT_LIMIT 的取樣比例 (指數平均，時間常數 ANC_TRIP_TAU_S)
// 超過 ANC_TRIP_CLIP_FRACTION，或 y 變成 NaN，就判定發散:
//   - 喇叭輸出在 ANC_TRIP_FADE_MS 內淡出到 0 (直接切 0 會爆音)，之後一直是 0，重開機才會再跑 ANC
//   - W 停止更新，保留判定當時的值 (可用除錯器讀 w_coeffs)
//   - main loop 印 [ANC TRIP]: 啟動後幾秒、截斷比例、限幅前 |y| 的峰值、y 的頻率 (過零率估計)。過零率的平均
//     在 ANC 啟動時從 0 起算，除以同樣平均的 1 補正；否則啟動後不久就判定會偏低 (模擬: 0.4 s 判定的
//     1130 Hz 會印成 904 Hz；最快的 0.17 s 判定只剩一半)
//   - log 等淡出完、輸出再維持 0 ANC_TRIP_QUIET_MS 之後才印，這段期間狀態列也不印: JTAG printf 會讓核心暫停，
//     DMA 重播最後幾個緩衝，輸出卡在當時的值。2026-11-17 自我測試 (J18 R 錄音) 在判定當下就印，輸出卡在
//     限幅值 0.5 s，淡出延到暫停之後
// 起因: 2026-11-16 開機測試後 CCES_runner 結束，核心繼續跑，ANC 在沒人看著、風扇關的情況下發散，
// 喇叭持續發出中音並破音，直到板子斷電
// 門檻 (2026-11-16 模擬): 400-1500 Hz 正常約需 y 0.24，不會截斷；400-5000 Hz 在 100% duty 的兩音 0.24 + 0.92
// 截斷比例 0.20，3.6 kHz 加到 1.10 也只有 0.34。發散的單音撞到限幅後 0.3-0.8 s 判定
#define ANC_TRIP_CLIP_FRACTION  0.5f
#define ANC_TRIP_TAU_S          0.25f
#define ANC_TRIP_FADE_MS        5u
#define ANC_TRIP_QUIET_MS       10u      // 升頻濾波器拖尾約 1 ms、DMA 緩衝 4 個取樣，這個值留足餘裕

// 防飽和 (rescaling，Qiu & Hansen 2001)。2026-11-19 加。
// 做法: W 正在更新時，限幅前 |y| 一超過 ANC_SAFE_OUTPUT_LIMIT，就把整個 W 乘上 限幅 / |y|，讓這個 y 剛好等於限幅。
// 不加時的問題: 需求超過限幅的音 (100% duty 的 3.6 kHz，隨出風口前方的環境變，有時要 1.0 以上) 被截成方波。
//   W 為了多擠出一點基頻越積越大 (windup)，限幅前 y 到 2-4，截斷比例超過 ANC_TRIP_CLIP_FRACTION 就觸發保護，
//   誤差麥上卻看不到發散。2026-11-17 的 400-5000 和 2026-11-19 的 400-4000 按鍵測試都是這樣。
// 加了之後: 輸出保持正弦、不削波，那個音只消到限幅做得到的程度。
// y_pk (狀態列、[DIAG]) 仍是縮小前的需求: 超過限幅就表示正在縮。
#define ANC_RESCALE             1

// W 的更新只看參考帶通內。2026-12-03 加。
// 做法: 誤差 e 和濾波參考 x' 先經過同一個參考帶通 (anc_ref_band.h)，再拿來更新 W；正規化也用帶通後的 x' 功率。
// 梯度變成帶通內誤差功率的梯度，W 學不到帶通外的頻率。e 用發散保護之二本來就算的 e_band，x' 多一個帶通 (4 節 biquad)。
// 不加時的問題: u 在帶通外只剩一點殘量 (帶通的漏、回授中和的誤差)，e 在那裡卻不小，W 會在帶通外學出很大的增益:
//   - 2026-12-03 自我測試 (在 y 加 190 Hz): W2 在 1.8 s 內變成 14 倍，W 在 193 Hz 的增益 63.6 dB。
//     2026-12-02 17:31 降速後 150-300 Hz 的發散 (發散保護之三的起因) 應該就是這樣長出來的。
//   - 帶通上緣外: W 也學出風扇的 18 f0 (10.7 kHz)，2026-12-03 的 y 快照裡 3.4e-3 (增益 41 dB)；加了之後少 36 dB。
//     它到誤差麥很弱 (Ŝ 在 10.7 kHz -67 dB，3.6 kHz -54 dB)，比風扇自己的 18 f0 低 46 dB：ANC 開著時誤差麥 18 f0
//     的變大 (2026-11-17 到 12-03 有時 3-12 dB) 是風扇本身的起伏，ANC 開關那一刻它不跟著跳 (2026-12-03 查)。
// 每個濾波器的響應: 190 Hz -28.7 dB、595 Hz -0.1、3616 Hz -1.3、7144 Hz -24.6、10715 Hz -43.1 dB。梯度是 e 和 x'
// 相乘，兩個都乘上這個響應: 190 Hz 的步長只剩約 1/600。
// 對帶內的音 (2026-12-02、12-03 的 ANC_DIAG 快照估計): 帶通後的 x' 功率少約 1 dB，100% duty 的 f0 有效步長約 1.2 倍、
// 6 f0 約 0.95 倍。代價: 帶通下緣外的 f0 步長只剩約 0.1 倍 (50% duty 的 305 Hz)，少降約 4 dB: 模擬 (FxNLMS repo 的
// tach_sim.py，μ 0.02) 50% 的 f0 8.4 -> 4.9 dB、30% 的 f0 (191 Hz) 5.9 -> 1.5 dB；帶通內的音相差約 ±1 dB，總量不變。
// 0 = 舊的做法 (e 不濾波，x' 只經過 u 的帶通)。ANC_REF_BAND_NONE 時沒有作用
#define ANC_UPDATE_BAND         1
#define ANC_UPDATE_BAND_ON      (ANC_UPDATE_BAND && (ANC_REF_BAND != ANC_REF_BAND_NONE) && !ANC_TACH)   // tach 版沒有 W

// 發散保護之二。2026-11-19 加，因為防飽和讓上面的截斷比例幾乎不會超過門檻。
// 問題: W 往錯的方向長時 (例如 Ŝ 相位錯)，防飽和把輸出擋在限幅，喇叭一直送一個不削波的音，截斷比例看不出來。
// 改看誤差麥經參考帶通後的均方:
//   - 基準: 喇叭沒出聲時 (開機等待、輸出關上、判定後) 以 ANC_TRIP_ERR_REF_TAU_S 平均。
//   - ANC 全開時以 ANC_TRIP_ERR_TAU_S 平均，比基準大 ANC_TRIP_ERR_DB 就判定: ANC 在加噪音，不是在消。
// 參考值: 正常時帶通內的音被消掉，比基準小 5-15 dB。2026-11-17 的 447 Hz 發散若被擋在限幅，估計比基準大約 3.4 dB。
#define ANC_TRIP_ERR_DB         2.0f
#define ANC_TRIP_ERR_TAU_S      1.0f
#define ANC_TRIP_ERR_REF_TAU_S  2.0f

// 發散保護之二的基準跟著轉速，只往上 (tach 版)。2026-12-11 加。
// 問題: 基準是喇叭沒出聲時 (開機等待、SW4 關、判定後) 量的；之後風扇升速，帶通內的風扇聲變大，保護之二就誤判。
//   FxNLMS 模擬 (tach_sim.py，11/25 NI 錄音，50% 開始、31 s 切到 100%): 切換後 0.66 s 判定，靜音 5 s (f0 是突出音)。
//   實驗室錄音重播 (tools/guard_replay.py，12/01、12/02、12/08 的 100<->50% 錄音，基準用同一天 50% 那次的等待期):
//   每次升速後 0.6 s 內判定。
// 做法: q = (f0 / 600 Hz)^ANC_TRIP_ERR_F0_EXP，f0 = anc_tach_f0 (最近 ANC_TACH_REVS 圈)。基準期間 (4d) 和基準同樣平均，
//   ANC 全開時 (4b) 和之二的平均同樣平均 (閘門關著時一樣不算)，tach 沒鎖定時兩個都不更新。判定時基準乘上
//   max(q 的平均 / 量基準時的 q, 1)。
// 只往上: 轉速比量基準時低就用原來的基準 (和以前一樣)。50%<->30% 的帶通內 Err (ANC 關) 只有 f0^2.3 (房間的底噪)，
//   往下縮到 30% 會少算 5 dB 以上而誤判。代價: 在 30% 量的基準升到 50%、100% 時多算約 5-6 dB，之二的靈敏度少這麼多
//   (實際上很少從 30% 升速)。
// 次方 5.5 (2026-12-11，原本 5): 帶通內 Err (ANC 關) 100% 對 50%: 11/25 NI 14.4 dB，實驗室同一天 12/01 15.6、12/08 17.4、
//   12/11 16.7、12/02 19.8 dB (中位數 16.7，約 f0^5.6)；f0^5 是 14.8、f0^5.5 是 16.3 dB。風扇 100% 有 596 Hz 和 603 Hz
//   兩種狀態，603 Hz 的帶通內比較大聲。f0^5 時 12/11 16:54 (Tach 1、5、6、12 階) 升速進到 603 Hz 那一刻之二到 +1.5 dB
//   (門檻 +2)，同一段重播用 5.5 是 +0.4、用 6 是 -0.4 dB。5.5 時 100% 的判定門檻約在 ANC 關的大小 +2 dB (±2 dB)。
// 重播結果 (5.5): 100% 開始時和以前完全一樣 (7 次換轉速都沒判定)；50% 開始時升速都不判定，100% 段比基準小 4.3-7.0 dB。
// 0 = 基準固定 (2026-12-11 以前)。要 tach 的 f0，只有 tach 版能開。q 用 powf，只在 anc_tach_f0 變了 (tach 的上升緣) 時重算
#define ANC_TRIP_ERR_F0         ANC_TACH
#define ANC_TRIP_ERR_F0_EXP     5.5f

// 發散保護之三。2026-12-02 加，因為上面兩項都沒看到一次低頻發散:
// 2026-12-02 17:31 風扇從 100% 降到 50% duty (μ 0.02、W 在 100% 學過)，約 1 s 後 ANC 在 150-300 Hz (峰 190 Hz，
// Ŝ 的共振附近: Ŝ 在 190 Hz -30.9 dB、596 Hz -46.8 dB) 大力推喇叭 36 s，y 約 -8 dBFS rms，直到按 SW3 把 W 歸零。
// 帶內誤差麥一直低於 100% 時學的基準，防飽和讓樣本不削波，所以都沒判定。同樣的流程重跑一次沒有發生；
// 12/01 μ 0.01 的兩次也沒有。
// 做法: 實際送出的 y 經 4 階 Butterworth 低通 (ANC_TRIP_LOW_HZ)，均方以 ANC_TRIP_TAU_S 平均，超過 ANC_TRIP_LOW_DBFS
// 就判定。和轉速、基準無關。
// 參考值 (同樣的低通，ANC_DIAG 快照): 正常 ANC 時 -54 到 -62 dBFS (2026-11-18 到 12-02 的 7 個，100%、50% duty)；
// 那次發散約 -10 dBFS。100% 的 596 Hz 經低通少 38 dB (y 0.3 也只到 -51 dBFS)，190 Hz 少 2.2 dB。
#define ANC_TRIP_LOW_HZ         200.0f
#define ANC_TRIP_LOW_DBFS       -30.0f

// 發散保護之四。2026-12-07 加，因為保護之二會被外面的噪音蒙住:
// 2026-12-07 15:26 風扇 50% 時旁邊有人在測別的風扇。SW4 關著時保護之二的基準跟著誤差麥升到外面噪音的大小；
// SW4 一開，0.25 s 內 W2 從 220 變成 44 000，y 頂在限幅約 5 s (防飽和讓樣本不削波)，是經參考麥的回授迴路在 2.66 kHz
// 自己振盪 (快照 |y/u| 75 dB，x 幾乎等於 F̂y)。外面安靜後保護之二才判定。
// 做法: W 的能量 sum w^2 (W2，和狀態列、[DIAG] 同一個量) 超過 ANC_TRIP_W2 就判定。和誤差麥的基準、轉速都無關。
// 每個取樣加 ANC_TRIP_W2_CHUNK 個係數的平方，ANC_W_TAPS / ANC_TRIP_W2_CHUNK 個取樣 (0.33 ms) 比一次。
// 參考值 ([DIAG] 的 W2，2026-11-30 喇叭旋鈕 +6.5 dB 之後): 正常時 100% 87-293、50% 約 230 (12/02 有外面噪音時到 930)；
// 30% 還沒有資料 (估計最多約 3000)。發散: 12/04、12/07 降速時判定當下 370-2500 (都是保護之二先判定)，12/07 外面噪音
// 那次 44 000 (W2 每 0.1 s 約大 10 倍，這個門檻在 SW4 開後約 0.2 s 就會判定)。
// 只看 2048 階的 W: tach 版 (ANC_TACH) 沒有 W，這項不作用
// 2026-12-07 自我測試 (門檻暫時 50，100%，旁邊有人測別的風扇): ANC 開始後 6.3 ms 判定，W2 50.1 ([DIAG] 由凍結的 W
// 算 49.9)。這麼快是因為誤差麥帶通內比平常大 18 dB (別的風扇)，步長跟著變大
#define ANC_TRIP_W2             10000.0f   // 正常最大 (30% 估計 3000) 的約 3 倍，外面噪音那次 (44 000) 的約 1/4
#define ANC_TRIP_W2_CHUNK       128

// 突發聲閘門。2026-12-09 加，因為拍手會讓發散保護之二誤判:
// 2026-12-09 14:29 開放空間事件測試 (1209 ANC fan100 event sounds) 第一下拍手就判定: 帶通內誤差麥 10-20 ms 大了 28 dB，
// 1 s 平均一下子超過基準 +2 dB。當時 W2 87 (正常)、y 只有風扇音，是誤判；自動重來前靜音約 21 s。同一天的說話、0.5 m 的
// 手機音樂，人從 0.5 m 走過、站在 0.3 / 0.1 m 都沒有判定，W 也沒有變大。
// 做法: 帶通內誤差麥的均方另以 ANC_GATE_FAST_TAU_S 平均 (快)，比保護之二的 1 s 平均 (慢) 大 ANC_GATE_DB 以上時閘門關上，
// 回到門檻下之後再關 ANC_GATE_HOLD_MS。關著時保護之二的平均不算這些取樣；ANC_GATE_W 1 時 W 也停止更新 (不學拍手)。
// 門檻 (12/09 的錄音，快 5 ms 對慢 1 s): 拍手 +22.7 dB (超過 12 dB 的時間 15 ms)；說話 +7.3、手機音樂 +7.4、人走動 +8.1、
// 沒有開關門的那次 +6.1，平常 +3.5..+5.3 dB。12 dB 兩邊都留 4 dB 以上。拍手後的殘響那次看不到 (判定後錄音凍住)，
// ANC_GATE_HOLD_MS 是估計。2026-12-09 15:10 實測 (1209 ANC fan100 event claps / door3，門離誤差麥 2 m): 拍手、拍桌子、
// 關門都沒有判定，閘門每次關 103-226 ms (用錄音重算)，風扇音 0.2-0.3 s 內回到原來的大小。
// 一直很大的就不是突發聲 (例如旁邊突然開了一台大聲的機器): 閘門連續關 ANC_GATE_MAX_MS 就放開，照常更新，等快平均回到
// 門檻下才重新啟用；還是太大的話由保護之二判斷。
// 代價: W 停住 20 ms 內就失去大半的消音 (FxNLMS 模擬，2026-12-09)，所以關的時間要短；拍手後會短暫聽到風扇音。
// 為什麼只和保護之二的 1 s 平均比，不和喇叭沒出聲時的基準取大的 (2026-12-09 評估過，不改):
//   - 只和 1 s 平均比時，ANC 消得越多 (帶通內平常比基準小 3-5 dB)，越小的聲音就會關上閘門: FxNLMS 模擬 100% 的穩定錄音
//     裡，一個只比 ANC 關時大 6 dB 的聲音關過一次 (120 ms，整段 f0 只少降 0.2 dB)。和基準取大的就不會。
//   - 但取大的之後，閘門要比基準大 12 dB 才關，擋不住會讓保護之二誤判的中等長度聲音。保護之二 (平均從約 -4 dB 到 +2 dB)
//     會被一段長 T、比基準大 P 的聲音觸發: 15 ms 要 +19 dB 以上、0.1 s +11.2、0.2 s +8.6、0.3 s +7.1、0.5 s +5.4 dB。
//     現在的閘門約從比基準大 +8 dB 起就關，0.1-0.2 s 的都擋得住；取大的之後 0.1-0.5 s、+7..+12 dB 的聲音 (喊一聲、咳嗽、
//     東西掉在桌上) 擋不住，可能換來 5 s 靜音 (接著除錯器時約 20 s)。
//   - 多關一次的代價只是 0.1-0.2 s 聽得到風扇音，大多被觸發閘門的那個聲音本身蓋住；所以寧可多關。
//   - 12/09 的錄音用取大的重算: 都沒有判定，三連拍的第一下和第二次快速開關不再關 (那些聲音剛好都不在上面的空檔裡)。
// main loop 在 [ANC TRIP]、[ANC OFF] 印這次 (重新) 開始後閘門關過幾次、一共幾 ms (ANC_Get_Gate)。
// ANC_GATE_W 0 = W 照常更新，閘門只管保護之二 (實驗室 A/B 用)。ANC_GATE 0 = 沒有閘門 (2026-12-09 以前的做法)
#define ANC_GATE                1
#define ANC_GATE_DB             12.0f
#define ANC_GATE_FAST_TAU_S     0.005f
#define ANC_GATE_HOLD_MS        100u
#define ANC_GATE_MAX_MS         500u
#define ANC_GATE_W              1

// 喇叭輸出開關 (ANC_Set_Output；按鍵與 ANC_AUTO_OFF_S 都經過它):
//   - 關: y 在 ANC_SWITCH_FADE_MS 內線性淡出到 0，之後不再算 W 的卷積
//   - 開: 用停住的 W 淡入，已收斂的音調馬上消掉，不必重新收斂
//   - 只有完全打開時 W 才更新、發散保護才累計。關閉與淡入淡出期間 W 停住: 這時誤差麥聽不到 (或聽不完整) 輸出，
//     繼續更新 W 只會一直變大。拔喇叭功放的電源當開關就是這種情形，接回時會以限幅大小輸出
//   - 回授歷史記錄實際送出的 y (乘過開關增益)，F̂ 的回授中和在開關前後都正確
#define ANC_SWITCH_FADE_MS  50u

// 定時關閉 (診斷用): ANC 啟動後這麼多秒把輸出關掉 (淡出、W 停住)。main loop 等輸出歸零後印 [ANC OFF]；ANC_DIAG 開著
// 時接著印狀態歷史，並寫出關閉前最後 ANC_DIAG_SNAP 個取樣，不必等發散判定就看得到 y。之後輸出一直是關的，
// CCES_runner 結束後核心照跑也不會無人看管地繼續 ANC。0 = 不關
#define ANC_AUTO_OFF_S      0u

// 判定後自動重新開始 (2026-12-08 加，給開放空間的 demo: 關門、拍手、旁邊的機器讓發散保護判定後，不必等人按 SW3)。
// main loop (Audio_Talkthrough_I2S.c) 印完 [ANC TRIP] 與 [DIAG] 之後，喇叭再靜音 ANC_AUTO_RESTART_S 秒，然後做和 SW3
// 一樣的事 (ANC_Restart: W = 0、發散保護重新啟用、輸出淡入)。這段等待只算核心在跑的時間 (JTAG 印字暫停核心時不算)；
// 接著除錯器時，[DIAG] 寫快照檔的時間另外加上去。靜音期間發散保護之二的基準照常更新 (ANC_TRIP_ERR_REF_TAU_S 平均)，
// 所以重新開始時比的是當下的環境。
// 連續重來的上限: 上次 (重新) 開始後不到 ANC_AUTO_RESTART_GOOD_S 秒又判定，算連續；連續重來 ANC_AUTO_RESTART_MAX 次
// 之後再判定就維持靜音，要按 SW3 (例如 2026-12-07 那種一直在的外來噪音，每次重來約 0.2 s 就又被保護之四擋下)。
// 按 SW3 次數歸零。等待自動重來時 LED10 (判定) 閃爍，不再自動重來時恆亮。
// 0 = 關: 判定後一直靜音到按 SW3 (2026-12-08 以前的做法)
#define ANC_AUTO_RESTART_S       5u
#define ANC_AUTO_RESTART_MAX     3u
#define ANC_AUTO_RESTART_GOOD_S  60u

typedef enum
{
    ANC_STATE_WAIT = 0, // ANC_START_DELAY_S 的等待期間
    ANC_STATE_ON,       // 輸出打開 (或正在淡入)
    ANC_STATE_OFF,      // 輸出關閉 (或正在淡出)，W 停住
    ANC_STATE_TRIPPED   // 發散保護已判定
} ANC_State;

typedef enum
{
    ANC_TRIP_NONE = 0,
    ANC_TRIP_CLIP,      // 持續截斷
    ANC_TRIP_NAN,       // y 變成 NaN (W 已經壞了)
    ANC_TRIP_ERR,       // 參考帶通內的誤差麥比喇叭沒出聲時大 ANC_TRIP_ERR_DB
    ANC_TRIP_LOW,       // 送出的 y 在 ANC_TRIP_LOW_HZ 以下超過 ANC_TRIP_LOW_DBFS
    ANC_TRIP_W          // W 的能量 sum w^2 超過 ANC_TRIP_W2 (tach 版沒有)
} ANC_Trip_Reason;

// 判定發散當時的數值 (ANC_Get_Trip)
typedef struct
{
    ANC_Trip_Reason reason;
    float seconds;      // ANC 啟動後幾秒判定
    float clip_frac;    // 平滑後的截斷比例
    float y_peak;       // 限幅前 |y| 的峰值 (以 ANC_TRIP_TAU_S 衰減)
    float freq_hz;      // 限幅前 y 的過零率換算的頻率 (發散時 y 幾乎是單音)
    float err_db;       // 參考帶通內的誤差麥比喇叭沒出聲時大幾 dB (ANC_TRIP_ERR 的判定量，對放大後的基準；-99 = 還沒有基準)
    float err_base_db;  // 保護之二的基準放大了幾 dB (ANC_TRIP_ERR_F0；0 = 沒有放大)
    float f0_hz;        // 判定當時之二平均裡的 f0 (ANC_TRIP_ERR_F0；0 = 沒有 tach)
    float f0_base_hz;   // 量基準時的 f0 (同上)
    float low_dbfs;     // 送出的 y 在 ANC_TRIP_LOW_HZ 以下的均方，dBFS (ANC_TRIP_LOW 的判定量)
    float w2;           // 判定前最後算完的 W 能量 sum w^2 (ANC_TRIP_W 的判定量；tach 版 0)
} ANC_Trip;

// TDM4 雙端子獨立輸出 (Slot 0,1 -> J18 喇叭端子; Slot 2,3 -> J4/J17 電腦/NI-9234 監聽端子, J4 = J17 經耳機放大):
//     - J18    (絲印 DAC 3/4, SPORT Slot 0/1): 左喇叭靜音(0), 右喇叭輸出抗噪波 y(n)
//       (y 送出時不另外反相: Ŝ 量測時 y 的極性與此相同，W 以梯度下降自己學成與噪音反相)
//     - J4/J17 (絲印 DAC 1/2, SPORT Slot 2/3): Tip(左) = Error Mic 殘留誤差, Ring(右) = Ref Mic
//     (DAC_CTRL1 預設 LRCLK 50% duty + 正常極性，DAC frame 起點與 SPORT 差半個 TDM4 frame，
//      故 DAC1/2 收到 Slot 2/3；以 APP_MODE_DIAG_DAC_ID 實測，刻意維持不改 register)
// (麥克風直通驗證請改用 Audio_Talkthrough_I2S.c 的 APP_MODE_DIAG_MIC)

// ANC 狀態，main loop 每 ~2 s 讀一次並印出 (Audio_Talkthrough_I2S.c 的 ENABLE_ANC_STATUS)
typedef struct
{
    bool     tripped;   // 發散保護已判定，喇叭靜音 (ANC_TRIP_*)
    bool     running;   // false: 還在 ANC_START_DELAY_S 的等待期間 (y = 0)
    bool     output_on; // false: 輸出被開關關掉 (ANC_Set_Output / ANC_AUTO_OFF_S)，W 停住
    float    seconds;   // 啟動後的秒數 (等待中為負值: 距離啟動還有幾秒)
    uint32_t samples;   // 這段期間的核心取樣數
    uint32_t clipped;   // 其中 y 被限幅的取樣數
    float    ref_ms;    // 參考麥原始訊號的均方值 (回授中和、帶通之前)
    float    err_ms;    // 誤差麥的均方值
    float    y_peak;    // 限幅前的最大 |y|
    float    p_x;       // ANC_W_TAPS * x' 功率 = 正規化分母扣掉 ANC_EPSILON (tach 版: 0)
    float    w_energy;  // sum w^2 (持續變大 = 發散；tach 版: sum |w_k|^2)
} ANC_Status;

// 診斷紀錄 (ANC_DIAG): ANC 運轉時不能 printf (JTAG 暫停會讓輸出卡住)，所以先存在 L2，判定發散或定時關閉
// (ANC_AUTO_OFF_S)、輸出歸零之後才由 main loop 印出並經 JTAG 寫檔 (Audio_Talkthrough_I2S.c 的 Diag_Report)。
// 兩者都沒發生就不輸出
//   - 每 ANC_DIAG_TICK_MS 一筆: 限幅前 |y| 的峰值、被限幅的比例、x / F̂y / u / y / e 的均方值、W2，保留最近 ANC_DIAG_HIST 筆
//   - 最近 ANC_DIAG_SNAP 個核心取樣的 x (參考麥)、F̂y (回授估計)、u (帶通後、送進 W 的參考)、限幅前的 y、e (誤差麥)，
//     判定或關閉輸出時凍結 (輸出關著時不記錄)
//   - tach 版 (ANC_TACH): F̂y 的位置記 tach 輸入 (Slot 3)，u 的位置記轉子角度 (圈，0..1)；每筆另記 tach 的 f0
// 起因: 2026-11-17 實驗室 400-5000 Hz 實測 17.5 s 後判定 (一半取樣被限幅，約 3573 Hz)，誤差麥上卻看不到任何頻率
// 變大。要看到 y 本身，才分得出是輸出不夠 (W 越加越大) 還是 y 裡有誤差麥聽不到的成分
#define ANC_DIAG             1
#define ANC_DIAG_TICK_MS     250u
#define ANC_DIAG_HIST        128u     // 32 s
#define ANC_DIAG_SNAP        8192u    // 171 ms
#define ANC_DIAG_SIGNALS     5u       // x, F̂y, u, 限幅前的 y, e
#define ANC_DIAG_FILE        "measurements/anc_diag/anc_diag_snapshot.txt"   // repo 相對路徑 (Host_Path)，資料夾要先建好

typedef struct
{
    float t;        // 這一筆結束時，ANC 啟動後的秒數
    float y_pk;     // 限幅前 |y| 的最大值
    float clip;     // 被限幅的取樣比例
    float x_ms;     // 參考麥 (回授中和前) 的均方值
    float fy_ms;    // 回授估計 F̂y 的均方值
    float u_ms;     // 帶通後、送進 W 的參考的均方值
    float y_ms;     // 限幅後 y 的均方值
    float e_ms;     // 誤差麥的均方值
    float w2;       // 這一筆結束時的 sum w^2 (tach 版: sum |w_k|^2)
#if ANC_TACH
    float f0;       // 這一筆結束時 tach 的 f0 (Hz)；沒鎖定時 0
#endif
} ANC_Diag_Rec;

// 對外 API 函式宣告
void ANC_Init(void);
void ANC_Set_Paths(const float *s_hat, const float *f_hat);   // 換掉編進來的 Ŝ / F̂ (自然順序，各 2048 taps；NULL = 不換)。
                                                              // ANC_Init 之後、SPORT 開始之前呼叫
void ANC_Process_Block(const int *pRxBuf, int *pTxBuf, int count);  // count 須為 4 * ANC_DECIM 的倍數
bool ANC_Is_Running(void);              // ANC_START_DELAY_S 過了沒
void ANC_Get_Status(ANC_Status *st);    // 讀出並清除這段期間的統計 (main loop 呼叫，非中斷)
bool ANC_Get_Trip(ANC_Trip *t);         // 已判定發散且輸出已靜音時回傳 true，並填入判定當時的數值 (main loop 呼叫)
bool ANC_Trip_Pending(void);            // 已判定、輸出還沒靜音 (淡出中): 這時不要 printf
void ANC_Set_Output(bool on);           // 打開 / 關閉喇叭輸出 (main loop 呼叫；淡入淡出在中斷裡做)
bool ANC_Output_Requested(void);        // 目前要求的開關狀態 (ANC_AUTO_OFF_S 關掉後是 false)
bool ANC_Restart(void);                 // 重新開始: W 歸零、解除發散保護、輸出淡入、計時從 0 起算。中斷做完才回傳，
                                        // 逾時 (中斷沒在跑) 回 false。main loop 呼叫
ANC_State ANC_Get_State(void);
bool ANC_Output_Quiet(void);            // 輸出已關、淡出完並維持 0 ANC_TRIP_QUIET_MS: 這時 printf 不會讓輸出卡住
bool ANC_Get_Auto_Off(float *seconds);  // ANC_AUTO_OFF_S 已關掉輸出且已歸零時回傳 true，並填入關閉時 ANC 啟動後的秒數
void ANC_Get_Gate(uint32_t *events, float *ms);   // 突發聲閘門 (ANC_GATE) 這次 (重新) 開始後關過幾次、一共幾 ms；
                                                  // ANC_GATE 0 時都是 0 (main loop 呼叫)
#if ANC_DIAG
uint32_t ANC_Diag_History(const ANC_Diag_Rec **ring);             // 已記錄的筆數；第 i 筆在 ring[i % ANC_DIAG_HIST]
uint32_t ANC_Diag_Snapshot(const float **sig, uint32_t *oldest);  // 快照的有效取樣數；訊號 s 的第 j 個在
                                                                  // sig[s * ANC_DIAG_SNAP + j]，最舊的在 j = oldest
#endif

#endif /* _ANC_FXNLMS_H_ */
