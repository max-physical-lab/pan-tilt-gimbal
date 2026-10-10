# 指令整形與前饋：同時提升「速度」與「穩定度」（不靠降低加速度）

> 日期脈絡：2026-10-09。標記：**[計算]** = 本機以同資料夾腳本重現（`uv run --with numpy --with scipy python shaping_shapers.py`、`shaping_follower.py`（以 `--no-project` + `PYTHONPATH` 唯讀匯入 repo 正式碼）、`shaping_frontier.py`）；**[文獻]** = 讀過原文／原始碼；**[文獻-摘要]** = 只讀到搜尋摘要或頁面摘要；**[專案]** = repo 原始碼／文件；**[推論]** = 我由上述事實推出、未在 Lyra 實測。
> 已先讀並**不重複**同資料夾 `motion_profiles.md`（運動律係數、殘餘振動包絡、ZV/ZVD 疊 7 次律）、`drive_noise_mechanisms.md`（幀率音調、acc 欄位、驅動器旋鈕）、`measurement_protocol.md`（四層量測、`audio_analyze.py`／`drive_metrics.py`／`ab_stats.py`、AB/BA 統計）、`rate_and_mcu.md`（MCU/step-dir 路線）；本檔只補它們沒有的：整形器全家族與延遲、時間最優／LP 上界、F5 前饋對指令頻譜的**實際轉移函數**、識別流程、整合點與排名。
> 殘餘振動模型沿用 `profile_compare.py`：無阻尼彈簧負載跟隨命令，運動後殘餘振幅 = |FT(命令速度)|（度，Tilt d=180°；Pan d=40° 乘 0.222）。**模型量，非量測值**。物理上限（cap）一律取專案現用 7 次律在 Tilt、T_ref=0.5 s 的峰值：a=5409 °/s²、jerk=75,600 °/s³、v 上限 960 °/s——即「不比現在更粗暴、不降低加速度預算」的約束。
> **重要更正**：`drive_noise_mechanisms.md` Q2 把「每 2 ms 幀 +7 rpm（3500 rpm/s）」記為 Pan 峰值；用正式 planner 重算（T_ref=0.5 s）是 **Tilt 7.21 rpm/幀、Pan 2.40 rpm/幀**（`shaping_follower.py` §4）。其餘以該數為前提的 Pan 量級推算需下調 3 倍。

## Q1. 輸入整形（ZV/MZV/ZVD/EI/2HUMP_EI/3HUMP_EI）：機制、延遲成本、強健性、Klipper 實作與數字、相對梯形的速度增益、對固定 T_ref 與連續路徑的適用性

### Takeaway
整形器 = 與指令摺積的短脈衝串，在 f_r 附近放零點／低谷；代價是整段指令延長一個「整形器長度」（ZV 0.5 週期、MZV 0.75、ZVD／EI 1、2HUMP 1.5、3HUMP 2），強健帶寬隨長度近似線性增加。相對**梯形／拋物線**基線，等殘餘下可容許的加速度乘數 G=1/max|S|：±10% 頻率誤差下 ZV 6.4×、MZV 9.3×、EI 20×、ZVD 42×；±20% 下 ZV 3.2×、MZV 4.3×、ZVD 10.5×、EI 19.6×——對 Klipper 這類「梯形＋短 jerk」基線是巨大紅利；**但對本專案現用的 7 次多項式基線，紅利小得多**（見 Q2 表：f_r≥20 Hz 實用方案僅 −0…−8% 時間、理論上界 −10%；f_r≈12 Hz 實用 −26%、上界 −35%）。整形器是線性時不變的，因此對固定 T_ref 的 rest-to-rest 與連續／追蹤路徑都適用；rest-to-rest 靠「基底律壓縮到 T_ref−T_n」維持總時長，追蹤則必須接受 ≈ 質心延遲（ZV 0.21 週期、ZVD／EI 0.42 週期）的因果延遲。

### Cited Findings
- **ZV**：兩脈衝 [A_i; t_i] = [1/(1+K), K/(1+K); 0, 0.5T_d]，K=exp(−ζπ/√(1−ζ²))；脈衝串與**任意**指令摺積，所得指令的上升時間增加整形器長度；ZVD 加上 ∂V/∂ω=0，長度為 ZV 的 2 倍、強健性顯著提高；「any amount of robustness」可由 Specified-Insensitivity（頻率取樣法）達成，且穩健性越高 rise time 增加呈非線性；另有以感測回授線上調參的自適應整形（Tzes–Yurkovich、Khorrami；Bodson 遞迴最小平方）與依構型調整的整形（Magee–Book）— [Singh & Singhose, ACC 2002 tutorial](https://code.eng.buffalo.edu/tdf/papers/acc_tut.pdf)
- **Klipper 表**（shaper 長度與可達 20×／10× 抑制的頻率誤差帶，阻尼約 0.075–0.15）：ZV 0.5/f｜N/A｜±5%；MZV 0.75/f｜±4%｜−10…+15%；ZVD 1/f｜±15%｜±22%；EI 1/f｜±20%｜±25%；2HUMP_EI 1.5/f｜−40…+45%｜−45…+50%；3HUMP_EI 2/f｜−50…+60%｜−55…+65%。平滑（smoothing）排序 ZV < MZV < ZVD ≈ EI < 2HUMP_EI < 3HUMP_EI；預設阻尼比 0.1；多數機器推薦 MZV 或 EI，f_r 低（≲25 Hz）時 MZV 也可能過度平滑而改用 ZV；EI/2HUMP/3HUMP 以 5% 殘餘為設計容限 — [Klipper Resonance_Compensation.md](https://github.com/Klipper3d/klipper/blob/master/docs/Resonance_Compensation.md)
- **Klipper 原始碼定義**：ZV `A=[1,K], T=[0,0.5t_d]`；ZVD `A=[1,2K,K²], T=[0,0.5t_d,t_d]`（t_d=1/(f√(1−ζ²))）；MZV 預設 n=3、t=0.75（總長 0.75 T_d，介於 ZV 與 ZVD）；EI 為阻尼比多項式展開（v_tol=0.05 即 `SHAPER_VIBRATION_REDUCTION=20`）；2HUMP_EI（4 脈衝, 1.5 T）、3HUMP_EI（5 脈衝, 2 T）為係數表；`DEFAULT_DAMPING_RATIO=0.1`；各型最小頻率 ZV 21、MZV 23、ZVD 29、EI 29、2HUMP 39、3HUMP 48 Hz（防止過長）— [shaper_defs.py](https://github.com/Klipper3d/klipper/blob/master/klippy/extras/shaper_defs.py)
- **Klipper 如何選型與算 max_accel**：`_get_shaper_smoothing(shaper, accel=5000, scv=5)` 以脈衝時刻對質心 t_s 的二階矩算「平滑」（mm），`TARGET_SMOOTHING = 0.12`、二分搜尋 accel 使平滑 ≤0.12 即 `max_accel`；選型分數 `smoothing × (vibr^1.5 + vibr×0.2 + 0.01)`；`TEST_DAMPING_RATIOS=[0.075,0.1,0.15]`、`MIN_FREQ=5, MAX_FREQ=200 Hz`、PSD 窗 0.5 s — [shaper_calibrate.py](https://github.com/Klipper3d/klipper/blob/master/klippy/extras/shaper_calibrate.py)
- **Klipper 的整形發生在 stepper 運動學層**（`stepper.set_stepper_kinematics(is_sk)` 包裝各軸），不是高階軌跡規劃之後的位置序列；motion queue 因此需要額外前瞻視窗 — [input_shaper.py](https://github.com/Klipper3d/klipper/blob/master/klippy/extras/input_shaper.py)（僅讀到摘要，前瞻毫秒值未取得）
- **Klipper 量測**：ADXL345 以 3200 Hz 取樣；SPI 接 Pi 的 GPIO8–11（CS/MISO/MOSI/SCLK）；掃頻由 `TEST_RESONANCES` 產生 CSV 再由 `calibrate_shaper.py` 選型，範例輸出 `mzv 34.6 Hz (vibrations 0.0%, smoothing ≈0.170) → max_accel ≤3500`；量測時須關風扇、加速度計剛性固定 — [Measuring_Resonances.md](https://github.com/Klipper3d/klipper/blob/master/docs/Measuring_Resonances.md)
- **ADXL345**：ODR 最高 3200 Hz（頻寬=ODR/2=1600 Hz）、SPI 最高 5 MHz、**3200／1600 Hz 僅建議 SPI ≥2 MHz**、FIFO 32 筆、噪音 0.75 LSB rms（X/Y）／1.1（Z）@100 Hz ODR、解析度 3.9 mg/LSB — [ADXL345 datasheet Rev E](https://people.ece.ubc.ca/edc/7660.jan2018/ADXL345.pdf)
- **鬆弛／產業比較**：Mikroniek 2024-1（van der Kruk & van Noorden）：拋物線 T_m=2T_acc；+ZV：2T_acc+T_d/2；+EI 或 jerk-limited(JL)：2T_acc+T_d；JL 軌跡可視為 FIR 整形的拋物線，性能**不及 ZV**但能減少高頻模態激發；負向（negative）整形可大幅縮時但激發高頻模態且缺保證，不可靠；作者引用「一般的 notch／低通濾波從不比輸入整形器好」；頻率變動 <10% 用 ZV，10–20% 且軸控頻寬與振動頻率匹配時 ZV 仍最佳，長時間精準應用用 EI；取放實驗在 τ≈0.8 得殘餘振幅變異數降 70% — [Mikroniek 2024-1](https://www.dspe.nl/wp-content/uploads/2024/02/Mikroniek_2024-1_-_Vibration_reduction1.pdf)
- 搜尋摘要稱：取放移動時間約為振動週期的 60–80% 時，輸入整形可顯著降低過衝且不增加沉降時間；常 jerk 軌跡在阻尼不可忽略時無法保證完全抑制；指數 jerk／damped-jerk 軌跡在強健性、平滑度、含速度加速度限制的時長上優於輸入整形 — 搜尋結果摘要：[Unimore 指數 jerk](https://iris.unimore.it/handle/11380/1072756)、[HAL damped-jerk](https://hal.archives-ouvertes.fr/hal-01064647)（**[文獻-摘要]**，未讀全文）
- Marlin 官方 M593 頁僅描述 ZV（參數 F 頻率、D 阻尼）；「頻率越低延遲越大」 — [Marlin M593](https://marlinfw.org/docs/gcode/M593.html)（Duet 文件頁未能擷取）
- **[計算] 整形器目錄**（`shaping_shapers.py`；設計 ζ=0.1；T=1/f_s 為整形器頻率週期；質心 t_s=ΣA_iT_i，σ_t=脈衝時間標準差，決定 Klipper「平滑」= ½·a·σ_t²）：

| 整形器 | 脈衝數 | 長度 /T | 質心 t_s /T | σ_t /T | 脈衝振幅（f=50 Hz 例） |
|---|---|---|---|---|---|
| ZV | 2 | 0.503 | 0.212 | 0.248 | .578 .422 |
| MZV | 3 | 0.754 | 0.325 | 0.286 | .365 .408 .227 |
| ZVD | 3 | 1.005 | 0.424 | 0.351 | .334 .488 .178 |
| EI | 3 | 1.005 | 0.423 | 0.363 | .355 .453 .192 |
| 2HUMP_EI | 4 | 1.489 | 0.623 | 0.476 | .259 .360 .273 .109 |
| 3HUMP_EI | 5 | 1.983 | 0.818 | 0.602 | .221 .277 .260 .167 .075 |

  絕對延遲（長度，ms）：f_r=10/15/20/30/50 Hz → ZV 50/33/25/17/10；MZV 75/50/38/25/15；ZVD、EI 100/67/50/33/20；2HUMP 150/100/75/50/30；3HUMP 200/133/100/67/40。
- **[計算] 重現 Klipper 表**：以 ζ=0.075/0.1/0.15 取交集，10% 容限帶 ZV ±6、MZV −11…+16、ZVD −23…+24、EI ±28、2HUMP −44…+50、3HUMP −55…+65（%）與文件表吻合至 1–3 個百分點；5% 帶 MZV −5…+6、ZVD ±16 也吻合；等漣波型（EI／2HUMP／3HUMP）的 5% 帶因漣波正好貼著 5% 而對 ζ 敏感，不可逐點比對。Klipper 文件範例（ZV 34.4 Hz→平滑 0.132／max_accel 4500；MZV 34.6 Hz→0.170／3500）**逐位重現**（我算 0.132／4455、0.170／3527，文件對 100 向下取整）；EI 41.4→0.192（文件 0.188）、2HUMP 51.8→0.211（0.201）、3HUMP 61.8→0.237（0.215）差 2–10%，疑為文件範例使用較舊係數表。
- **[計算] 無阻尼植物下最壞殘餘比例（相對單一脈衝）**，頻率誤差 ±δ：

| 整形器 | ±5% | ±10% | ±20% | ±30% | ±40% |
|---|---|---|---|---|---|
| ZV | 0.078 | 0.156 | 0.309 | 0.454 | 0.588 |
| MZV | 0.052 | 0.108 | 0.233 | 0.368 | 0.506 |
| ZVD | 0.006 | 0.024 | 0.095 | 0.206 | 0.345 |
| EI | 0.049 | 0.049 | 0.051 | 0.167 | 0.314 |
| 2HUMP_EI | 0.024 | 0.042 | 0.054 | 0.054 | 0.096 |
| 3HUMP_EI | 0.051 | 0.051 | 0.051 | 0.051 | 0.052 |

- **[計算] Klipper 式 max_accel（TARGET_SMOOTHING=0.12 mm、scv=5 mm/s、ζ=0.1）**——因脈衝時刻 ∝1/f，max_accel ≈ K·f²（K 單位 mm/s²/Hz²）：

| 整形器 | f=25 Hz | 35 | 50 | 70 | K=a/f² | 5000 mm/s² 時平滑（f=50） |
|---|---|---|---|---|---|---|
| ZV | 2118 | 4633 | 9743 | 19096 | 3.90 | 0.068 |
| MZV | 1781 | 3609 | 7365 | 14435 | 2.95 | 0.082 |
| ZVD | 1119 | 2387 | 4871 | 9548 | 1.95 | 0.123 |
| EI | 1003 | 2231 | 4552 | 8923 | 1.82 | 0.132 |
| 2HUMP_EI | 460 | 1130 | 2649 | 5192 | 1.06 | 0.227 |
| 3HUMP_EI | 216 | 611 | 1533 | 3252 | 0.61 | 0.362 |

  （Klipper 文件沒有這張表；上列由其程式碼算出。）平滑的物理意義是 ½·a·σ_t²——同一加速度下整形後的位置相對未整形偏差；搬到雲台：f_r=20 Hz、a=5409 °/s² 時 ZV 0.42°、MZV 0.55°、ZVD 0.83°、EI 0.89°（此為「命令被時間模糊」的量，兩軸若整形器不同會造成路徑時間偏斜，見 Q7）。
- **[計算] 「等殘餘速度增益」推導**（無阻尼彈簧負載，rest-to-rest，bang-bang 加速度＝三角速度）：未整形一次移動有 4 個加速度階躍，殘餘包絡上界 4a/ω²（每個階躍貢獻 a/ω²）；套整形器後乘以 |S(ω)|。令殘餘相同：a_s/a_u = G = 1/max_band|S|；時間 T_P=2√(d/a_u)（未整形）、T_S=2√(d/(a_u·G))+T_n。故 T_S/T_P = G^(−1/2) + T_n/T_P：只要 T_P(1−G^(−1/2)) > T_n 就賺，而當容限 ε 嚴格時 T_P=(4/2π)√(d/ε)/f_r 遠大於 T_n。Tilt d=180°、ε=0.05° 的例子（對**未整形 bang-bang**，不是對 7 次律）：f_r=20 Hz，未整形需 a≤197 °/s² → T=1.91 s；±10% 誤差下 ZV a=1262→0.78 s、MZV 0.67 s、ZVD 0.35 s、EI 0.47 s；±20% 誤差下 ZV 1.09 s、MZV 0.96 s、ZVD 0.64 s、EI 0.48 s；±30% 下 EI 0.83 s、ZVD 0.92 s。此表的加速度已超出馬達能力（>5409 °/s²）者無實務意義——**它只說明「對梯形基線的紅利有多大」，真正對現行系統的數字見 Q2**。

### Inferences
- **對固定 T_ref 的 rest-to-rest**：整形 = 對基底路徑做 FIR；基底律的持續時間縮為 T_ref − T_n（總時長不變），或接受 T_ref+T_n。既然 T_ref 是 Phase-1 研究的獨立變數，建議前者並把 T_n、質心記入 `time_scaling` 診斷。整形後的各階導數是基底導數的凸組合（ΣA=1，A_i>0）→ 峰值 v/a/jerk 不會超過基底，位置不越過基底路徑的凸包（軟限位安全），端點靜止由 clamp 後的 planner 自動保證。
- **對連續／追蹤路徑**：LTI 所以適用，但追蹤時無法「提前」（沒有未來參考），需承受質心延遲：20 Hz 下 ZV 10.6 ms、ZVD／EI 21 ms、2HUMP 31 ms；對視覺閉環（相機看目標）等於在外環加一個 ≈ 該延遲的純延遲，需重評外環相位裕度。預排路徑則可用解析 planner 取 t+t_s 做「零相位」補償，只在起點需提前 t_s（起點前不可動，所以改為把基底律整體後移，總長增加 t_s）。
- **對目標追蹤這類「命令由外部持續餵」的情境**，ZV 最低延遲；Mikroniek 結論（ZV 對 <10–20% 頻率變動最好）與 Klipper 表（ZV 的 10% 帶僅 ±5%）看似矛盾：前者比的是「整體移動時間內的過衝」且含軸控頻寬匹配，後者是單純殘餘帶寬；差異來自評準，不是互斥。
- 本專案與 Klipper 的關鍵差異：Klipper 在**步進脈衝層**對位置序列做時間域摺積，無量化、無幀率；本專案命令經 500 Hz F5 + 整數 rpm 欄位 + 驅動器內部位置環，整形必須在**規劃層**（解析 planner 的連續取樣）完成，且還要穿過 F5 前饋本身的低通（Q3）。
- 「2% smoothing」之類的百分比說法在 Klipper 文件中查無（只有 mm 平滑與 max_accel）；若使用者指的是其他來源，本次未找到。

### Gaps
- **UEI** 整形器：搜尋不到標準文獻定義（只找到 EI、SI、UM-negative 等），未納入計算；若指 Unity-magnitude／ultra-EI 請提供出處。EI 的出處年份：搜尋結果一說 Singhose–Derezinski–Singer 1996（JGCD 19(2)），另一說 Singhose & Mills 1999，**來源互相矛盾**，未能查證原文。
- Singhose & Pao 1997「A comparison of input shaping and time-optimal flexible-body control」只取得書目（Control Eng. Practice 5(4):459–467），無摘要與數字；Singhose 2009 回顧（IJPEM）被付費牆擋住。
- Klipper 步進層整形的前瞻毫秒值、MZV 係數函數 `get_mzv_coeffs` 原文未取得（MZV 的 3 脈衝振幅由零振動條件自行解出並驗證 C=S=0）。
- Duet RRF M593 文件頁未能擷取；Marlin 頁只寫 ZV。

## Q2. 零振動／時間最優替代方案：塑形多項式、FIR／陷波、平坦性前饋、ILC、含殘餘振動約束的軌跡最佳化；與 7 次多項式的定量比較

### Takeaway
在「不降低加速度／jerk 預算」的前提下，**理論上能省的時間有明確上界**：現用 7 次律在 T_ref=0.5 s 吃滿 a=5409、jerk=75,600；同樣兩個上限下，**任何軌跡的最短時間是 0.443 s（−11%）**（無殘餘約束的 S 曲線），拿掉 jerk 上限才到 0.37 s（−26%）。LP 最佳軌跡（含 ±15% 頻率不確定帶的殘餘 ≤ε）可達 0.45–0.47 s，實用的「cycloidal 基底 + ZV／MZV／EI」可達 0.48–0.50 s；對 f_r≈12 Hz 這種低頻共振，7 次律要 0.71 s 才達標，EI+cycloidal 0.53 s、LP 0.46 s。所以：**f_r≳25 Hz 時整形幾乎沒有時間紅利（現行 7 次律本身已把殘餘壓在 0.01° 級），紅利來自「換掉浪費加速度預算的基底律」；f_r≲15 Hz 時整形才是主要槓桿**。

### Cited Findings
- 時間最優控制（有限控制力）的解是 bang-bang／bang-off-bang；彈性結構的近最短時間做法包括 Junkins 等人用三次多項式參數化單切換 bang-bang（殘餘振動顯著降低而時間代價小）、Vadali 等人用 arctan 近似 signum 的平滑近最優剖面；精確時間最優剖面可表述為「由階躍驅動的時間延遲濾波器」— [Singh & Singhose tutorial](https://code.eng.buffalo.edu/tdf/papers/acc_tut.pdf)
- 廣義 S 曲線最佳化：Biagiotti & Melchiorri（IEEE/ASME TMECH 26(5):2724, 2020）提出演算法，保證「在運動學限制下、能抑制諧振植物殘餘振動的 generalized S-curve 的最短時長」，最小化軌跡階數（濾波器串中的平滑器數目），並在撓性連桿實驗驗證；搜尋摘要稱其在多數情況得到比輸入整形更短的信號 — [Unimore 書目／摘要](https://iris.unimore.it/handle/11380/1226815)（**[文獻-摘要]**，PDF 403）
- Mikroniek：jerk-limited 軌跡等價於「FIR 整形的拋物線」；作者結論「不需要受限加速度也能無擺動，用快速整形器、用最短加減速時間」；「jerk 與 snap 階段應避免，會比整形後的拋物線差」— [Mikroniek 2024-1](https://www.dspe.nl/wp-content/uploads/2024/02/Mikroniek_2024-1_-_Vibration_reduction1.pdf)
- 平坦性前饋：兩質量彈性關節（含背隙）以負載角為平坦輸出；「彈性模型控制器需要軌跡連續可微至 4 階（到 jerk 的導數），剛體模型控制器只需 2 階」；該研究需要負載端副編碼器做回授，並以自動微分在數微秒內算出前饋 — [Weigand et al., arXiv:2101.04992](https://arxiv.org/pdf/2101.04992)
- ILC：Bristow、Tharayil、Alleyne，IEEE Control Systems 26(3):96–114（2006），涵蓋穩定性、性能、學習暫態、魯棒性與四種主流設計法（本次未取得其內的量化改善係數）— [UIUC 書目](https://experts.illinois.edu/en/publications/survey-of-iterative-learning-control-a-learning-based-method-for-/)；搜尋摘要稱 ILC 在晶圓台等重複運動可達次微米追蹤、並可把學得的修正存成下一次的前饋（**[文獻-摘要]**）
- **[計算] 基底律在同一組 cap 下的最短時間**（Tilt d=180°；a≤5409、jerk≤75,600、v≤960）：7 次 0.500 s；cycloidal a-cap 0.457／jerk-cap 0.455 s；quintic a-cap 0.438／jerk-cap 0.522 s（jerk 才是限制）；S 曲線最優（LP，無殘餘約束）**0.443 s**；無 jerk 上限（純 bang-bang）0.370 s，閉式 2√(d/a)=0.365 s。即 7 次律只用到加速度預算的 4/7.51=53%。
- **[計算] 同 cap 下達到殘餘 ≤ε 的最短 T**（f_r=20 Hz、頻率不確定 ±15%，帶內最壞殘餘；T 網格 0.01 s；`*` 前綴已排除違反 cap 者；數字為度，Pan 乘 0.222）：

| 軌跡族 | T@ε=0.05° | T@0.02° | T@0.01° | 0.5 s 時殘餘 |
|---|---|---|---|---|
| 7 次（現行） | 0.50 | 0.54 | 0.66 | 0.031° |
| cycloidal | 0.58 | >0.80 | >0.80 | 0.095° |
| quintic | 0.69 | >0.80 | >0.80 | 0.141°（違 cap）|
| ZV＋7 次 | 0.53 | 0.53 | 0.53 | 0.010°（違 cap）|
| ZV＋cycloidal | 0.48 | 0.49 | 0.60 | 0.017° |
| MZV＋cycloidal | 0.50 | 0.50 | 0.50 | 0.009° |
| EI＋cycloidal | 0.50 | 0.50 | 0.50 | 0.004° |
| ZVD＋cycloidal | 0.51 | 0.51 | 0.51 | 0.006°（違 cap）|
| **LP 最佳（cap 內）** | **0.45** | **0.46** | **0.47** | ≈0 |

  （「違 cap」= 在 T=0.5 s 時基底律壓縮後峰值 a 或 jerk 超過 7 次律的；它們在表中的 T 欄已改取滿足 cap 的最小 T。）
- **[計算] 其他共振頻率／條件**（同 cap、±15% 帶、T 網格 0.01 s）：

| 情境 | 7 次（現行） | cycloidal 單用 | 最佳實用整形（基底 cycloidal） | LP 最佳 |
|---|---|---|---|---|
| f_r=12 Hz，ε=0.05° | 0.71 | >0.80 | ZV 0.52、EI 0.53、MZV 0.54 | **0.46** |
| f_r=12 Hz，ε=0.02° | >0.80 | >0.80 | EI 0.53、ZVD 0.56 | 0.47 |
| f_r=12 Hz，ε=0.01° | >0.80 | >0.80 | ZVD 0.57（ZVD＋7 次 0.59）| 0.48 |
| f_r=30 Hz，ε=0.05° | 0.50 | 0.46 | ZV 0.48、MZV／ZVD／EI 0.49 | 0.45 |
| f_r=30 Hz，ε=0.02° | 0.50 | 0.54 | ZV 0.48、ZVD／EI 0.49 | 0.45 |
| f_r=20 Hz，**名義（無頻率誤差）**，ε=0.05° | 0.50 | **0.46**（T=0.50 時 20 Hz 正好是 cycloid 零點 k/T，殘餘 0）| ZV 0.48 | 0.45 |
| f_r=20 Hz，jerk cap 提高到 200,000 | 0.50 | 0.58 | 同上（cap 非約束）| **0.41** |

  （f_r=30 Hz 時 7 次律已在 0.50 s 把殘餘壓到 0.007°，其下限 0.50 s 完全由 cap 決定，不是由振動決定。）
- **[計算] 峰值 jerk 的 Pareto（穩定度軸）**：固定殘餘 ≤0.02°（±15% 帶）、a≤5409、v≤960，LP 求**最小峰值 jerk**（`shaping_frontier.py` jerk_pareto）。同時比較 7 次律與 cycloidal 在同 T 的峰值 jerk／殘餘／峰值 a：

| f_r | T | LP 最小峰值 jerk | LP ∫a² 相對 7 次@T | 7 次：jerk／殘餘／a_pk | cycloidal：jerk／殘餘／a_pk |
|---|---|---|---|---|---|
| 20 Hz | 0.46 | 71,055 | 0.77 | 97,086／0.050°／6391（違 cap）| 73,006／0.095°／5345 |
| 20 Hz | 0.50 | **48,838**（−35%）| 0.83 | 75,600／0.031°／5409 | 56,849／0.095°／4524 |
| 20 Hz | 0.60 | 27,362 | 0.82 | 43,750／0.014°／3757 | 32,899／0.050°／3142 |
| 12 Hz | 0.50 | **56,116**（−26%）| 0.91 | 75,600／**0.224°**／5409 | 56,849／0.361°／4524 |
| 12 Hz | 0.46 | 77,981 | 0.81 | 97,086／0.361°／6391（違 cap）| 73,006／0.479°／5345 |
| 30 Hz | 0.50 | 46,302（−39%）| 0.83 | 75,600／0.007°／5409 | 56,849／0.023°／4524 |

  解讀：**同一個 T=0.5 s**，LP 軌跡在 f_r=20 Hz 帶內殘餘 ≈0.02°（現行 0.031°）而峰值 jerk 只要 48.8k（現行 75.6k，−35%）、∫a² −17%——速度不變、穩定度提高。f_r=12 Hz 時差距最大：現行殘餘 0.22°，LP 0.022°（−90%）且 jerk −26%。（LP 的 jerk 是 min-max 解，其餘時間 jerk 形狀未平滑，僅作上界。）

### Inferences
- **如何讀這張表（結論的邊界）**：模型是「f_r 已知到 ±15% 的無阻尼彈簧」。f_r=20 Hz 時，現行 7 次律在 0.5 s 就把殘餘壓到 0.03°（Pan 0.007°），所以時間紅利的主要來源**不是殘餘振動，而是 7 次律的低加速度效率與高 jerk**。若實機 f_r 實際 ≥30 Hz，整形對殘餘幾乎無貢獻（7 次律 0.007°），而 T 已被 cap（0.443 s）鎖住，整形只能提供 ≤10% 紅利；若 f_r≲15 Hz，7 次律的殘餘是真問題，整形（尤其 EI／ZVD 疊在低加速度基底上）可把可行 T 縮 25–35%。
- **「塑形多項式」的結論**：把基底換成**含加速度平台（cycloid／S 曲線）**而非 7 次律，再疊 ZV／MZV／EI，可在同 cap 下得 0.48–0.50 s；基底的選擇比整形器種類更重要（cycloidal 基底 vs 7 次基底在同整形器下差 0.04–0.05 s）。7 次律的優勢（端點 a=j=0、f⁻⁴ 衰減）在整形器已提供零點時是多餘的代價。
- **FIR／陷波的角色**：notch／低通濾波器在文獻中被視為不優於輸入整形器（Mikroniek 引 Singhose & Vaughan 的證明，未讀原文）；但本專案 F5 前饋本身**已經是一個 5.3 Hz 一階低通**（Q3），所以「再加低通」是重複。唯一合理的 FIR 是有零點的整形器。
- **ILC 的適用邊界**：Phase-1 研究對同一 T_ref 路徑重複 ≥30 次（`ab_stats.py` 規劃）正好是 ILC 的設定；但可學的是**馬達端編碼器可見的重複性誤差**（0x35 200 Hz、時基可疑，見 `measurement_protocol.md` Q3），學不到負載端振動（沒有負載端感測器）；學習濾波器截止需 <編碼器 Nyquist（100 Hz）的一部分；不可重複成分（整數 rpm 量化的相位、齒隙隨機、Pi 時序抖動）會被放大。**除非先加負載端加速度計，否則 ILC 只是在調驅動器的位置跟隨，與使用者要的穩定度（負載端）不是同一目標**。優先序低於前饋架構修正。
- **平坦性前饋**：本專案 7 次多項式已滿足「連續到 jerk、有界 snap」（接近 C⁴ 需求，只有端點 snap 階躍）；真正缺的是**平坦輸出的物理意義＝負載角**，沒有負載端感測就無法做回授，單做前饋需要可靠的兩質量模型（f_r、ζ、慣量比）——Q4 的識別是前提。含背隙的非線性前饋文獻（Weigand）要求副編碼器，本機沒有。
- **LP 上界的用法**：LP 解是 piecewise-constant jerk 的 bang-bang jerk 形狀（高頻內容與噪音未受約束），不可直接當產品軌跡；它的意義是「任何整形/塑形方案都無法在這些 cap 與這個模型下比它快」，用來判斷值不值得追：實用方案（cycloid＋MZV/EI）距離上界 0.03–0.05 s（6–10%）。

### Gaps
- 沒找到「含殘餘振動約束的時間最優 vs 7 次多項式」的**文獻數字**；上表為本機 LP 在我的簡化模型下的計算，不是文獻值。Biagiotti 2020 與 FIR 時間最佳化論文（Unimore）PDF 403，無法取得其內的時長公式（例如 T ≥ k·T_res）。
- Singhose & Pao 1997、Lau & Pao 2001 的量化比較（時間最優 vs 輸入整形）未取得。
- 阻尼、背隙、F5 前饋低通、驅動器位置環動態皆未進模型；實際殘餘將與表值不同。
- ILC 在小型閉環步進＋雲台的實證數字未找到。

## Q3. 驅動器側（速度欄位）平滑：F5 前饋的實際轉移函數、可做／不可做、量化抖動、位置命令介面 vs step/dir

### Takeaway
**本檔最重要的新發現**：現行 F5 前饋（目標＝規劃 t+30 ms 的位置、速度欄位＝(目標−模型位置)/30 ms）在連續極限下等於轉移函數 **X(s)/P(s) = e^{sL}/(1+sL)，L=30 ms**——一個角頻率 5.3 Hz 的一階低通＋同量時間提前。用正式 `F5FeedforwardFollower` 掃頻實測（500 Hz、16 細分）增益 10 Hz 0.48、20 Hz 0.27、40 Hz 0.14（模型 0.47/0.26/0.13）。含意：(1) 驅動器參考相對規劃在加速時**超前 ½·a·L²**（Tilt 峰值 2.1°、Pan 0.47°）、路徑結束後還需 34–76 ms 才進入 0.1／0.02° 內；(2) 規劃曲線上 >5 Hz 的任何刻意設計（整形零點除外；低通不破壞零點）都被衰減 2–10×，且**這個濾波器的轉角由前置時間決定，與 f_r 無關**；(3) 識別用的 chirp 經 F5 後振幅被這個濾波器改變，若不補償會把識別結果污染。可行的替代設計（速度欄位 ＝ 對規劃的有限差分，目標保持遠前置作為「圍欄」）在 sim 內把參考對規劃的誤差從 0.47° 降到 0.001°（Pan）、2.1° 降到 0.0015°（Tilt），並且**不增加** 40–240 Hz 的階梯內容。整數 rpm 量化不是主因（量化噪音 rms 0.29 rpm 只有每幀階梯高度的 4%（Tilt）–12%（Pan））；階梯主因是每幀零階保持。

### Cited Findings
- **[專案] 現行機制**：目標取規劃 max(2 週期, 30 ms) 之後的位置，speed 欄位＝|目標−驅動器內部參考模型|／前置時間、整數量化後由模型積分，acc=0；500 Hz 下 10–40 Hz 頓挫 Pan 約 2%、Tilt 3–5%；前置 ≥20 ms 時幀稍晚到也不掉速；acc=255 搭配前饋會卡 — [`f5_feedforward.py`](../../src/gimbalctl/f5_feedforward.py)、[`docs/gimbal-motion-control-design.md` §F5 串流](../../docs/gimbal-motion-control-design.md)
- **[專案] 定時子程序**：API 每次把 20 ms 內的格點全規劃好（`step(period, now=deadline)`），子程序在 SCHED_FIFO 30 下 spin 到 deadline 寫出（2 ms deadline 最大延遲 19 µs）；已排入的幀不丟棄，stop／retarget 最多多一個 horizon（20 ms）— [`f5_pacer.py`](../../src/gimbalctl/f5_pacer.py)、設計文件同上
- **[專案] 協調路徑每 tick 取樣兩次 planner**：`samples=planner.sample(t)` 與 `lead_samples=planner.sample(t+lead)`（終點 clamp）— [`position_controller.py` `advance`](../../src/gimbalctl/position_controller.py)；`CoordinatedWaypointPlanner.sample` 回傳每軸 (位置, 速度, 加速度, jerk) 的解析值 — [`coordinated_planner.py`](../../src/gimbalctl/coordinated_planner.py)
- **[專案] F5 欄位語意**：F5 絕對位置、speed 欄位 0–3000 RPM、acc 0–255（0=無斜坡）、運動中可再送 F5 立即改速與目標；F4／F6／FD／FE 為相對／連續速度／脈衝；`0x82` 僅 `SR_*` 接受匯流排命令；`CR_*` 為脈衝介面；內部三環（位置 10 kHz → 速度 10 kHz → 轉矩 20 kHz）— [`drive_noise_mechanisms.md` Q3/Q4 轉述手冊 05/02/04](./drive_noise_mechanisms.md)
- **[計算] 連續極限推導**：dx/dt=(p(t+L)−x)/L ⇒ X/P = e^{sL}/(1+sL)；低頻展開 X ≈ P + (L²/2)P̈，穩態等加速度下 x−p = a·L²/2。
- **[計算] 以 repo 正式 `F5FeedforwardFollower` 與 `CoordinatedWaypointPlanner` 驗證**（`shaping_follower.py`；T_ref=0.5 s、500 Hz、L=30 ms、16 細分）：
  - 峰值超前：Pan 0.468°（解析 aL²/2=0.541°）、Tilt 2.101°（2.434°）；
  - 規劃結束後驅動器參考進入目標 0.1／0.02／0.005° 內：Pan 0／36／50 ms，Tilt 34／76／86 ms；
  - 掃頻（Tilt, A=4°；增益量測／模型）：1 Hz 0.985/0.983、2 Hz 0.941/0.936、5 Hz 0.741/0.728、10 Hz 0.482/0.469、20 Hz 0.266/0.256、40 Hz 0.138/0.132、60 Hz 0.093/0.088；相位（參考超前規劃）10 Hz 43° vs 模型 46°、20 Hz 134° vs 141°；>30 Hz 相位因 500 Hz 取樣混疊不可比，增益仍吻合 ≤5%；
  - 轉角 1/(2πL)=5.31 Hz。
- **[計算] 替代設計（變體 B）**：速度欄位＝(p(t_k+Δ) − x_k)/Δ（Δ=一幀；deadbeat 有限差分，量化誤差進入下一幀的位置差，即一階誤差擴散），目標維持 p(t+L) 當不會被觸及的圍欄；或「變體 vff」：速度欄位＝規劃速度＋(p−x)/τ_c（τ_c=15 ms）。sim（含整數 rpm 量化）：最大|x−plan| fd 版 Pan 0.0010°／Tilt 0.0015°；vff 版 0.0029°／0.0052°；(參考速度−規劃速度) 的 10–40 Hz RMS（% 規劃峰速）：Pan 現行 0.146／fd 0.022／vff 0.046，Tilt 0.073／0.005／0.017；40–240 Hz：Pan 0.112／0.110／0.101，Tilt 0.041／0.038／0.034（即階梯＝高頻內容相同）。
- **[計算] 量化對階梯**：峰值規劃加速度 Pan 1202 °/s² → 每 2 ms 幀速度階梯 2.40 rpm；Tilt 5409 → 7.21 rpm；1 rpm 量化的均勻量化噪音 rms 0.29 rpm，佔階梯高度 12%（Pan）／4%（Tilt）。
- 速度欄位換算：field = RPM×subdivision/16；16 細分時 1 field = 1 馬達 rpm = 平台 Pan 1°/s、Tilt 1.5°/s（齒輪比 6:1／4:1，16384 counts/rev）— [`f5_feedforward.py`](../../src/gimbalctl/f5_feedforward.py)、[`docs/gimbal-can.md`](../../docs/gimbal-can.md)
- CSP 類驅動器在伺服環快於匯流排週期時由驅動器對目標值做線性內插 — [Motion Control Tips, CSP](https://www.motioncontroltips.com/what-is-cyclic-synchronous-control-position-velocity-torque)（轉引自 `drive_noise_mechanisms.md`）

### Inferences
- **前饋「速度」與「加速度」在此介面能做什麼**：F5 沒有力矩／加速度前饋入口（acc 欄位是 trapezoid 斜坡率，且實測與串流衝突）。可注入的只有（目標, 速度）序列，即**逐幀分段線性位置參考**——它本身就是「對規劃做線性內插」，階梯在速度域。要把速度前饋做得更準：用 (p(t_{k+1})−x_k)/Δ 取代 gap/L，使每個幀邊界上驅動器參考恰好落在規劃上（誤差 ~a·Δ²/8=2.7 mdeg，sim 實測 ≤1.5 mdeg）。加速度前饋無介面可用。
- **子幀內插／jerk-limited 速度欄位濾波**：不可行於 F5。對速度欄位序列做低通仍是階梯（階高 aΔ），主機端「平滑」無法移除（`drive_noise_mechanisms.md` 已指出）；真正連續化需要驅動器內部斜坡（acc≠0，已知與串流衝突）或更高幀率（階高 ∝Δ，但 CAN 載荷線性增加）。**需要 step/dir（CR_* 脈衝模式＋MCU）的功能**：µs 級子幀內插與 jerk 限制的脈衝列、Klipper 式在脈衝層整形（無量化、無幀率）、不受整數 rpm 影響的速度；不需要的功能：規劃層整形（任何 FIR／整形器，因為它只改位置序列）、速度前饋形式（變體 B）。MCU 路線細節見 `rate_and_mcu.md`；STEP/DIR 可行性（SERVO42D CR_OPEN/CR_CLOSE/CR_vFOC、160 kHz 上限、Tilt 800°/s 在 64 細分需 113.8 kpps、建議 M=32/64）見 `klipper_replication.md` Q3/Q4——該檔指出 Klipper 的 planner 只有恆加速度（無 jerk 限制），「靠 input shaping 而非平滑 planner」換高加速度，與本檔 Q1 一致：在脈衝層做整形時基底律可以回到含加速度平台的形狀。
- **dither／誤差擴散**：整數 rpm 本身是次要來源（≤12% 階梯），而變體 B 的有限差分已天然是一階誤差擴散（位置殘差回饋到下一幀），不需另加 dither；在 <1 rpm 的低速段（量化占主導）可考慮提高細分（field 單位 0.5／0.25 rpm）——這是 `drive_noise_mechanisms.md` Q3 的結論，不重複。
- **這個 5.3 Hz 低通是「無意的整形」**：它降低了規劃 >5 Hz 內容對驅動器的激發（可能是 2026-10-07 實測平順的一部分原因），但同時：加速時參考偏離規劃 ½aL²（Tilt 2.1°），兩軸因 d 比不同而偏離量不同（Tilt 是 Pan 的 4.5 倍，但沿同一關節空間直線，路徑幾何不變、只改參數化）；增加 34–76 ms 結束延遲（T_ref 的「完成」定義要加上它）；使 sine-sweep／chirp 識別在 20 Hz 衰減 4×。**若採用整形，建議同時換變體 B**，否則整形器的設計頻率落在已被衰減的區域，且識別／驗證混入未知濾波器。這會改變已驗證的硬體行為（2–5% 頓挫是在 L=30 ms 條件下量到的），所以必須 A/B 驗證（hp8_rms、LAeq）而不是直接採用。
- 變體 B 的風險：(1) 速度欄位每幀由有限差分決定，幀時序若不精確（pacer 已 µs 級）則位置誤差累積，需保留 gap 修正；(2) 失去「晚到幀只延長目前等速段」之外的什麼？沒有——目標圍欄仍在 t+L，驅動器行為（朝目標以 speed 欄位移動）不變；(3) 若驅動器實際並非「參考積分」模型（專案模型未直接驗證，只由 2–5% 結果間接支持），變體 B 的收益可能不成立。

### Gaps
- 驅動器對連續 F5 更新的真實行為（是否重啟規劃、速度欄位是否被當速度環參考的階躍）未在手冊中記載；上述 sim 以專案模型為前提，未在 Lyra 驗證。
- 驅動器位置環／速度環實際頻寬未知（`drive_noise_mechanisms.md` 同一缺口），因此無法判斷 ZOH 階梯在驅動器內被衰減多少。
- 沒有針對 SERVO42D 的 sub-frame 內插／dither 公開驗證。

## Q4. 以現有與新增硬體識別 Pan／Tilt 的 f_r 與阻尼：最小流程

### Takeaway
最小流程只需**兩個階段**：(A) 零新硬體、約 30 分鐘——用現有 0x35 編碼器（200 Hz）量「停止後的自由衰減」與「cycloidal 時長掃描 T-sweep」，可偵測 <100 Hz 且耦合到馬達端的模式；(B) 加一顆貼在 **Tilt 負載**上的加速度計（首選：同款 LSM6DS3 再裝一顆在 I²C 位址 0x6A，沿用現有驅動；Klipper 慣用 ADXL345 需 SPI，而 SPI0 已被 TFT 螢幕占用），做低振幅對數 chirp，取 PSD 峰與半功率帶寬得 f_r 與 ζ。兩者交叉驗證。沒有負載端感測就只能說「馬達端迴路看到什麼」。

### Cited Findings
- **[專案] 現有感測**：0x35 auto-return 5 ms（實測 ≈200.5/201 Hz 靜止，間隔 P95 6.9 ms、max 17.9 ms；時間戳為宿主 monotonic，Tilt 約 25% 路徑時基可疑）；LSM6DS3 只裝在 Pan 平台、52 Hz、輪詢；IMU 在 I²C1 位址 0x6B，INT1 接 GPIO27；ST7789 螢幕占用 SPI0（`spi0-2cs,no_miso`，GPIO9 被改作背光，SPI0 上其他裝置無法回讀）— [`measurement_protocol.md` Q2/Q3](./measurement_protocol.md)、[`docs/st7789-display.md`](../../docs/st7789-display.md)、[`tools/gimbal_imu_observer.py:70`](../../tools/gimbal_imu_observer.py)
- **LSM6DS3**：SA0 接地→位址 1101010b、接電源→1101011b，「可把兩顆慣性模組接在同一條 I²C 匯流排」；ODR 至 6.66 kHz，833 Hz 時類比頻寬 400 Hz，FIFO 8 kB — [LSM6DS3 datasheet](https://docs.arduino.cc/resources/datasheets/LSM6DS3-datasheet.pdf)（轉引 `motion_profiles.md` Q5 與本機取得的資料表文字）
- **ADXL345**（見 Q1）；**LIS2DW12**：ODR 1.6–1600 Hz、32 級 FIFO、低功耗模式噪音 1.3 mg rms — [ST LIS2DW12](https://www.st.com/en/mems-and-sensors/lis2dw12.html)（搜尋摘要）；ICM-42688-P 見 `measurement_protocol.md` Q2。Klipper 文件亦支援 LIS2DW 與 LIS3DH（SPI 或 I²C）— [Measuring_Resonances.md](https://github.com/Klipper3d/klipper/blob/master/docs/Measuring_Resonances.md)
- **Klipper 識別流程**：用加速度計記錄掃頻激發下的加速度，PSD 峰值即共振；要求加速度計剛性固定、關風扇、量測前確認噪音基線 — [同上](https://github.com/Klipper3d/klipper/blob/master/docs/Measuring_Resonances.md)
- 掃頻／chirp 識別伺服系統頻響：以交流掃描疊加到指令、由編碼器振幅峰值與反共振點判定共振 — [Kollmorgen Bode plots](https://www.kollmorgen.com/sites/default/files/Using%20Bode%20Plots%20to%20Improve%20Performance.pdf)（轉引 `motion_profiles.md`）
- 專案已有 Pan 正弦掃頻協議（固定頻率矩陣、封存、SHA256）— [`docs/gimbal-sine-sweep-protocol.md`](../../docs/gimbal-sine-sweep-protocol.md)

### Inferences（建議流程；皆未在 Lyra 驗證）
**階段 A（零硬體；Pan 與 Tilt 各做一次）**
1. **自由衰減**：F5 小步（Pan 3°、Tilt 5°；短 T 0.15 s）後，立刻以 `0x35` 5 ms 自動回傳記錄 0.5 s；對 enc − enc_final 做 FFT 與 Hilbert 包絡取 f_r（<100 Hz，更高會混疊）與對數衰減率 ζ=δ/√(4π²+δ²)。注意：編碼器是馬達端；若共振主要是齒輪／負載柔性且與馬達位置環耦合，會在馬達端以衰減振盪出現；純結構模態（<耦合）可能看不見。
2. **cycloidal T-sweep**：以 cycloidal 律固定距離、T 從 0.20 掃到 0.60 s（步長 0.01–0.02 s），量測停止後 0.1–0.4 s 的殘餘能量；零點在 T_k=k/f_r，間距 ΔT=1/f_r（`motion_profiles.md` Q5 已提出；本檔補充：T 的 2 ms 幀量化限制 f_r 解析度，f_r=40 Hz 時 ΔT=25 ms ≈ 12 幀）。
3. **經 F5 的 chirp 必須先補償前饋濾波**（Q3）：若繼續用現行 L=30 ms，驅動器參考振幅在 f 處被乘 1/√(1+(2πfL)²)＝20 Hz 0.26、40 Hz 0.13，且參考位置可由送出的 F5 幀與模型重建；估計 H_plant=Enc/x_ref（以重建的 x_ref 而非規劃做輸入）。
**階段 B（加一顆加速度計；約 1–2 小時）**
4. **感測器選擇**：首選第二顆 LSM6DS3（SA0 接 3V3→0x6B 已被占，新的接地→0x6A）貼 Tilt 負載，833 Hz～1.66 kHz ODR＋FIFO＋±2 g／±1000 dps，沿用現有 I²C 驅動；噪音密度 90 µg/√Hz 優於 ADXL345（由 0.75 LSB rms×3.9 mg ≈2.9 mg rms @100 Hz ODR 推算約 410 µg/√Hz）。ADXL345 只在需要 >400 Hz 頻寬時才有優勢，且需 SPI ≥2 MHz，**SPI0 已被 TFT 占用且 MISO 腳被改作背光**，需改走 SPI1（aux）或 I²C（800 Hz ODR 以下）。Klipper 的 ADXL345 3200 Hz 在 Pi 上靠其 Linux MCU 程序處理 32 筆 FIFO（3200 Hz 下 10 ms 內必須讀出）；Lyra 上若走 Python 讀取需評估與 CAN owner/pacer 的 GIL／排程競爭（pacer 已在獨立 SCHED_FIFO 子程序）。
5. **激發**：對數或線性掃頻 5→120 Hz，30–60 s，位置命令振幅隨頻率設 a(f)=α·f（Klipper 的 accel_per_hz 思路，Klipper 預設 75；雲台以 α≈50 °/s²/Hz 起試）→ 振幅 A=α/(4π²f)≈ 1.27/f 度（20 Hz 約 0.06°≈ Pan 17／Tilt 11 counts）；必須大於背隙死區與編碼器量化，否則量到的是非線性。
6. **估計**：H(f)=Pxy/Pxx（加速度計軸對規劃加速度，Welch、相干函數 >0.8 才採信）；f_r=|H| 峰；ζ=(f₂−f₁)/(2f_r)（半功率）或自由衰減對數衰減率；至少在 Tilt 3 個角度（−60°、0°、+60°）重複給 Pan（Q5）。
7. **聲學交叉驗證**：用 `audio_analyze.py`（`measurement_protocol.md`）在掃頻時錄音，水平線（與速度無關）＝結構共振或幀率線，斜脊＝換相階次；本次沒找到「以麥克風識別共振」的可引用文獻，屬 [推論]。
8. **最小驗收**：階段 A 與 B 的 f_r 相差 <10% → 採 B；相差大 → 馬達端迴路模式≠負載端模式，以 B（負載端）為整形設計，A 只能當位置環診斷。

### Gaps
- Tilt 負載慣量、齒輪背隙量、位置環頻寬均未知，無法預測 f_r 會落在 10 Hz 還是 80 Hz 級——整份排名因此是**條件式**（Q8）。
- 0x35 在動態負載下 5 ms 的實際抖動分布未知（只有靜止資料）；自由衰減的 FFT 相位不可信，只能用幅度／頻率。
- 雲台在 Pi 上同時跑 CAN owner、pacer、IMU observer 的 CPU／I²C 預算未量測，高速第二顆 IMU 的資料吞吐（833 Hz×12 B≈10 kB/s，I²C 400 kHz 約占 25–35% 估算）需實測。
- LIS2DW12／ICM-42688 完整資料表未讀（ICM 403）。

## Q5. Pan／Tilt 特性：f_r 隨姿態變化、耦合、齒隙與皮帶／齒輪柔性；如何排程或強健化整形器

### Takeaway
f_r 變動是整形器設計的主要風險，而**強健化比排程便宜**：EI（長度 1 週期）在 ±20% 頻率誤差內殘餘 ≤5%，覆蓋 f1…1.5·f1 的比值範圍；若頻率隨姿態變化超過約 ±25%，改用 2HUMP_EI（長度 1.5 週期，覆蓋比 ≈2.4）或在有限個姿態點上排程（查表內插）。Pan 的負載慣量隨 Tilt 角變化（機構事實），Tilt 軸的慣量近似固定但齒隙預壓隨重力力矩方向改變——兩者量級皆未量測。

### Cited Findings
- **[專案] 機構**：Pan 6:1、Tilt 15:60＝4:1 齒輪組；專案另有 herringbone gear 產生器；文件載明「Encoder 位置精度仍受齒隙與安裝影響」「不能消除齒隙」— [`docs/gimbal-can.md`](../../docs/gimbal-can.md)、[`docs/gimbal-panel.md`](../../docs/gimbal-panel.md)、[`docs/README.md`](../../docs/README.md)
- Posicast 的敏感度早在 1958 年就被指出受非線性元件與溫度造成的極點位置變動影響；Magee & Book 依構型修改整形器；自適應整形（Bodson 遞迴最小平方等）— [Singh & Singhose tutorial](https://code.eng.buffalo.edu/tdf/papers/acc_tut.pdf)
- Klipper 對多共振／不確定的做法：用 EI／2HUMP／3HUMP 覆蓋區間；例：共振 35 與 60 Hz 時 EI 需 shaper_freq=35/(1−0.2)=43.75 Hz 只覆蓋到 52.5 Hz 不足，2HUMP_EI 取 58.3 Hz 可覆蓋到 84.5 Hz；「盡可能使用高的 shaper_freq 與盡可能短的 shaper」— [Klipper Resonance_Compensation.md](https://github.com/Klipper3d/klipper/blob/master/docs/Resonance_Compensation.md)
- Mikroniek：頻率變動 <10% 用 ZV，10–20% 在軸控頻寬匹配下仍用 ZV，精準長時間用 EI；軟體 JL 軌跡可減少高頻模態激發 — [Mikroniek 2024-1](https://www.dspe.nl/wp-content/uploads/2024/02/Mikroniek_2024-1_-_Vibration_reduction1.pdf)
- 含背隙的兩質量模型與前饋在機器人關節上的文獻（需副編碼器）— [Weigand et al.](https://arxiv.org/pdf/2101.04992)
- **[計算] 強健化代價**（採 Klipper 表的 5% 帶，長度以欲覆蓋的最低頻 f1 為基準）：覆蓋 [f1, r·f1] 所需的 shaper_freq 與長度：ZVD ±15%（5%）→ shaper_freq=f1/0.85、長度 0.85/f1；EI −20%/+20% → f1/0.8、長度 0.80/f1（覆蓋至 1.5 f1）；2HUMP_EI −40%/+45% → f1/0.6、長度 0.90/f1（覆蓋至 2.4 f1）；3HUMP_EI −50%/+60% → f1/0.5、長度 1.0/f1（覆蓋至 3.2 f1）。→ 在 f1=15 Hz：ZVD 57 ms、EI 53 ms、2HUMP 60 ms、3HUMP 67 ms，長度差不多，但覆蓋比差 2–3 倍。

### Inferences
- **Pan 的 f_r(θ_tilt)**：負載對 Pan 軸的轉動慣量 I_pan(θ)=I_0+m·r²·(幾何項 with θ_tilt)；f_r∝1/√I；慣量變 ±30% → f_r 約 +20%／−12%，EI／ZVD 剛好覆蓋，不必排程；變 ±60% 以上（重負載偏心）才需要排程。數值皆為 [推論]，要由 Q4 在 3 個 Tilt 角量到的 f_r 決定。
- **排程實作**：整形器在**路徑起點**一次決定（從目前姿態與路徑涵蓋的 Tilt 範圍查表，取覆蓋該範圍的 EI），移動中不切換（切換會破壞脈衝串的零點）；查表以 Tilt 角三點內插＋頻帶取交集。自適應線上調參需要負載端感測回授，屬進階。
- **Tilt**：重力力矩使齒隙在不同姿態單側預壓；背隙是死區非線性，整形器對它只能減少「撞擊激發」而不能消除；降低力矩過零處的 jerk（`motion_profiles.md` 指出 7 次律在此處 jerk 最大 52.5 d/T³）比提高整形器強健性更直接。cycloid 基底在此處 jerk 39.5 d/T³、modified sine 23.2。
- **耦合**：Pan 與 Tilt 的整形器若不同，兩軸質心延遲差 Δt_s 造成沿路徑速度方向的時間偏斜 ≈ v·Δt_s（例 Pan v=175°/s、Δt_s=4 ms → 0.7°）；固定使用同一個共同整形器（兩軸同長度、同質心）可避免。若兩軸 f_r 相差 >20%，用兩模態整形（兩個 ZV 摺積，長度相加）或以較低頻者為準的 EI。
- 齒輪／皮帶柔性：本機是齒輪組，沒有皮帶；皮帶的 backlash-free 但低剛性特性不適用。

### Gaps
- Pan/Tilt 慣量、質心偏移、齒隙量、f_r 全部未知；沒找到「雲台類齒輪傳動」專屬的整形文獻。
- 預壓與溫度對 f_r 的漂移未知（Posicast 文獻提到溫度影響，無雲台數字）。

## Q6. 「速度 AND 穩定」同時優化的指標與可用 T_ref 路徑 API 的實驗設計

### Takeaway
把問題寫成 ε-約束多目標：**最小化 T_eff，約束 {殘餘 R ≤ ε_R、追蹤誤差 ≤ Phase-1 門檻、噪音 ΔLAeq ≤ ε_N、峰值 a/jerk/v 在 cap 內}**；掃 ε 就得到 Pareto 前緣。T_eff 必須包含整形延遲與 F5 前饋收斂時間（Tilt 34–76 ms）。實驗分四階段（識別→前饋 A/B→T 階梯→整形器加掛），每格 30 條路徑，沿用 `ab_stats.py` 與 `drive_metrics.py`，總量約 600 條路徑 ≈ 30–40 分鐘機時。

### Cited Findings
- **[專案] 現有驗收**：Phase-1 動態最大跟隨誤差 ≤ max(0.35°, 10% 最大偏移)；實際頻率 ≥90% 目標、寫入間隔 p95 ≤1.5×週期、late ≤1%；T_ref 搜尋流程（`Phase1TRefSearchWorkflow`：由大到小候選＋二分、最終重複閘門）— [`gimbal-motion-phase1-study.md`](../../docs/gimbal-motion-phase1-study.md)、[`phase1_study_tref_search.py`](../../src/gimbalctl/phase1_study_tref_search.py)
- **[專案] 路徑 API**：`POST /api/motion/position/path`，`{action:"start", waypoints, t_ref_seconds, update_rate_hz}`；服務以 `T_ref×L/π` 設時間尺度，`time_scaling` 診斷含 L、requested duration、planner 限制下的最小值 — [`docs/gimbal-motion-control-design.md`](../../docs/gimbal-motion-control-design.md)
- **[專案] 已建量測鏈**（他人已寫、可直接用）：`drive_metrics.py` 的 `hp8_rms`（位置域殘差 ≥8 Hz RMS，與舊 `ripple_10_40_pct` 秩相關 0.88，Pan 基線 median 0.143–0.231 %span）、`audio_analyze.py`（LAeq 分段、100/200/500 Hz 線與階次線）、`ab_stats.py`（AB/BA 區塊、HL 位移＋bootstrap CI；每條件 30 條，Pan −20% 效應功效 0.97）；L1 時序閘門（holes ≤1、gap_max ≤4 ms）、0x35 時基閘門（Tilt 約 25% 可疑）— [`measurement_protocol.md`](./measurement_protocol.md)
- **[計算] Pareto 軸的物理極限**（Q2）：同 cap 下 T ≥ 0.443 s（Tilt 180°，T_ref 的可行下界）；超過需提高 a 或 jerk 上限。

### Inferences
**目標向量（每條路徑一組）**
1. **速度**：T_eff = 規劃總時長 + 整形延遲尾（若有）+ 驅動器參考收斂尾（Tilt 34–76 ms 進入 0.1／0.02°）；負載端 settle：加速度計 RMS 回到靜止基線 ×2 的時間（階段 B 後）；階段 A：編碼器 hp8 回到基線的時間。
2. **殘餘振動 R**：停止後 0.1–0.5 s 窗的負載端加速度 RMS（或編碼器 hp8_rms）；模型對照值用 `shaping_frontier.py` 的 R(f_r,T)。
3. **移動中穩定度**：`hp8_rms`（移動期間）、追蹤 RMS／最大誤差（Phase-1 公式）、ΔLAeq(accel−cruise)、100/200/500 Hz 線 prominence。
4. **粗暴度守門**：命令端 peak a、peak jerk、∫a²、10–100 Hz 加速度能量（皆可由 planner 解析算出，不需量測）。
5. **非支配集**：在 (T_eff, R, hp8_rms, ΔLAeq) 上取非支配點；人類偏好用 ε-約束掃：固定 R≤{0.02°,0.05°}、hp8≤基線中位數，找最小 T_eff。LP（Q2）給理論下界以判斷離上界多遠。
**實驗階段（皆為 AB/BA 區塊隨機化、預先登錄剔除規則、不改 acc 與細分）**
- **S0 識別**（Q4）。
- **S1 前饋 A/B**（T_ref=0.5 s、7 次律）：現行 L=30 ms vs 變體 B（fd）。主要指標 hp8_rms、LAeq(accel)、結束收斂時間；n=30×2。這一步決定整形器設計是否要先換前饋。
- **S2 T 階梯**（前饋取 S1 勝者）：T_ref ∈ {0.50,0.45,0.40,0.35,0.30} × 基底律 {7 次, cycloidal} = 10 格 × 30 = 300 條；Phase-1 T_ref 二分搜尋可直接找各基底的最小通過 T。cap 確認：記錄 a/jerk 峰值，T<0.5 時 7 次律會超 cap，故 7 次律的階梯只到 0.5。
- **S3 整形器加掛**：在 S2 的兩個最佳 T 上，加 {ZV, MZV, EI}（f_r 取 S0）× 基底 cycloidal；再加 ±δ 失配對照（故意把 f_s 設為 0.8、1.2×f_r）驗證強健性的實測帶寬。≈ 3×2×(1+2) ≈ 18 格 × 30 ≈ 540 條。
- 單條路徑 ≈1.6 s＋0.3 s 間隔＋settle；600 條 ≈ 30–40 分鐘純運動時間（`measurement_protocol.md` Q4 估計同量級）。需同時錄 L1（pacer TX receipt）、L2（0x35）、L3（負載加速度計）、L4（麥克風）。
- **模型—實測對照**：每格輸出 R_model（`shaping_frontier.py` 的公式，輸入 f_r、ζ、T、指令）與 R_meas；差異大代表模型（無阻尼彈簧）不足，改以實測 H(f) 重算（`H_meas` 取代彈簧）。

### Gaps
- 負載端 settle 的判準、ε_R／ε_N 的絕對值需使用者／相機規格決定（例如 IMX708 約 45 px/°（推算，未查證）→ 0.05°≈2 px），目前無使用者定義的「可接受抖動」。
- 噪音與運動律／整形的因果關係仍無外部文獻（`motion_profiles.md` Q3 已述）；Pareto 的 N 軸全靠本機麥克風實測。

## Q7. 在 repo 的最小乾淨整合點：後規劃整形階段（保留單一時間尺度 T_ref 與端點靜止），及對 20 ms plan-ahead 的時序影響

### Takeaway
**整形放在 `CoordinatedWaypointPlanner` 與 `PositionController.advance()` 之間，作為包裝 planner 的 `ShapedPlannerView`**：實作同一個 `sample(elapsed)→{axis:(pos,vel,acc,jerk)}`／`duration_seconds`／`snapshot()` 介面，內部對 inner planner 取 n 個時移樣本做加權和。`advance()` 與 F5 前饋、pacer 都不用改（它們只呼叫 `planner.sample`），總長由 `requested_duration=T_ref−T_n` 保持，端點靜止由 inner clamp 自動保證。pacer 的 20 ms plan-ahead 與 30 ms 前置不受影響（整形只讀「過去」的 inner 軌跡，無新增前瞻）；代價是每 tick 的 planner.sample 次數乘以脈衝數 n 與起停尾端延長 T_n。

### Cited Findings
- **[專案] 現有流程**：`plan_coordinated_waypoints()` 建 `CoordinatedWaypointPlanner`（7 次多項式，每段每軸四階邊界條件，`requested_duration_seconds` → `time_scale = requested/base_total`，所有導數按 duration^k 還原）；`PositionController.advance()` 對 planner 取兩次樣本（t 與 t+lead，終點 clamp），`MotionRuntime.step()` → `F5FeedforwardFollower.command()`；pacer 在 `F5_PACER_PLAN_AHEAD_SECONDS=0.020` 內以 `step(period, now=deadline)` 預排 — [`coordinated_path_planning.py`](../../src/gimbalctl/coordinated_path_planning.py)、[`coordinated_planner.py`](../../src/gimbalctl/coordinated_planner.py)、[`position_controller.py`](../../src/gimbalctl/position_controller.py)、[`motion_runtime.py:690`](../../src/gimbalctl/motion_runtime.py)、[`f5_pacer.py`](../../src/gimbalctl/f5_pacer.py)
- **[專案]** 路徑最小段長檢查（`minimum_samples_per_segment/update_rate`＝5 筆／500 Hz＝10 ms）、`planner.snapshot()` 輸出 `endpoints_stopped: True`、`full_stop_waypoint_indices`；latest-wins 重定標由 `CoordinatedRetargetPlanner` 從目前取樣態（含 jerk）起算 C³ 連續替換 — [`coordinated_path_planning.py`](../../src/gimbalctl/coordinated_path_planning.py)
- **[專案]** `trajectory_polynomial.py` 只有邊界條件求解與導數求值，與整形無耦合；`CoordinatedWaypointPlanner` 文件字串明言：「固定路徑時間縮放 planner，不是全域時間最優」— [`trajectory_polynomial.py`](../../src/gimbalctl/trajectory_polynomial.py)

### Inferences
**設計**
- `ShapedPlannerView(inner, shaper_by_axis)`：`sample(t) = Σ_i A_i · inner.sample(t − T_i)`（四個導數同樣線性組合，位置／速度／加速度／jerk 一致）；`inner.sample` 對 t≤0 回起點靜止、t≥duration 回終點靜止（現有行為），故起訖自動滿足 ΣA=1 的端點靜止。`duration_seconds = inner.duration + T_n`；`inner.requested_duration = T_ref − T_n`（總時長＝T_ref）。
- **兩軸整形器**：同一路徑兩軸需**相同長度與質心**（Q5），否則路徑時間偏斜與兩軸「完成時刻」不同；實務：共同整形器取較保守的一個（EI 於兩軸頻帶交集），或兩模態摺積。
- `snapshot()`/`time_scaling` 診斷加欄位：`shaper`（型別、f、ζ、脈衝）、`shaper_length_seconds`、`centroid_seconds`、`inner_duration_seconds`、`peak_ratio_vs_inner`。`required_scale` 仍可用 inner 的峰值（整形後峰值 ≤ inner，保守）。
- **時序與 pacer**：(1) 計算量——每 tick 的 `sample` 次數由 2（t、t+lead）變 2n；`sample` 為 Python 多項式求值，以 n=3 估約 12 次/軸對/ tick，在 API 的 GIL 執行緒中占約 0.3–0.4 ms／2 ms tick（[推論]，需實測）。可在路徑開始時一次預算好 (t, p, v) 表（0.5 ms 格、含 t+lead）再線性內插，把 per-tick 開銷降為查表。(2) pacer 的 20 ms plan-ahead 不變——因為整形用 inner 的**過去**樣本，而 t+lead 的樣本由 inner 在 t+lead−T_i 取得，仍在已知計畫內；只有在 stop/retarget 時新計畫要從「整形後狀態」續接。(3) 起停尾端：路徑「完成」判定（`remaining≤1e-9`、`finish_coordinated_path`）需延至 T_n 後；`planned_motion settle` 與 `hold_setpoint` 沿用。(4) 與 F5 前饋低通的串聯：目前總階次 = 整形（零點在 f_r）× 5.3 Hz 低通；改變體 B 後只剩整形。
- **retarget／追蹤（第二階段）**：latest-wins 以「整形後的狀態」為起點生成新的 inner 計畫，需讓整形器保留歷史——做法是把整形器實作為對**連續 inner 參考串流**的狀態式 FIR（環形緩衝長 T_n+lead），retarget 時新計畫只是替換 inner 串流，LTI 摺積自動連續。第一階段先只在 `plan_coordinated_waypoints`（T_ref 路徑 API）啟用，retarget 路徑維持無整形（行為與現在相同，已是 C³ 連續）。
- **同時需要的改動（變體 B）**：`F5FeedforwardFollower.command()` 增加 `speed_from_plan_counts`（t_k+Δ 的規劃位置）參數，速度欄位 ＝ |p_next − x_model|／Δ 量化，目標維持 lead；或另建 `F5DecoupledFollower`，由旗標切換以便 A/B。pacer 已保證幀時序可預測（deadline 精確），所以 Δ 取實際下一個格點間隔。
- **測試**：整形後 ΣA=1、端點速度加速度 jerk 為 0、位置在 inner 凸包內、峰值 ≤ inner、單一 T_ref 縮放下與 `sample_normalized` 的 duration^k 還原一致（可重用現有 `test_motion` 風格）；對 `shaping_frontier.py` 的殘餘公式做黃金值比對。
- **風險**：改變 `duration_seconds` 的語意（T_ref vs 完成時刻）會影響 Phase-1 的 T_ref 搜尋、`time_scaling` 比較與 UI 顯示；須在診斷中把 inner/shaped 分開。

### Gaps
- 未實作／未量測 per-tick CPU；未檢視 `CoordinatedRetargetPlanner`、`position_stream_*` 對 `planner.sample` 介面的全部依賴，改成包裝器前需 grep 所有使用者（本次只讀了 `position_controller.advance` 與 `coordinated_path_planning`）。
- 兩軸共同整形器在 f_r 差異大時的最佳折衷未設計。

## Q8. 排名：有證據的「速度＋穩定」整形／前饋技術，及其適用性

### Takeaway
排名依「預期同時改善速度與穩定度的幅度 ÷ 風險與成本」，並明確標出**條件**（f_r 未知）。第一名不是某個整形器，而是**先量 f_r 與修正 F5 前饋的隱性低通**——因為它們決定其他一切的方向。若 f_r≥25 Hz，後面的整形器幾乎沒有時間紅利，紅利在於換掉浪費加速度預算的基底律（理論上 −8…−11%，無需增加 a）；若 f_r≲15 Hz，EI／MZV＋cycloidal 基底可把可行 T 縮 25–35%。

### Cited Findings
- 見 Q1–Q7；此節不新增外部來源，彙整結論。核心數字：同 cap 下理論最短 0.443 s（−11%）、無 jerk 上限 0.37 s（−26%）；F5 前饋 5.3 Hz 低通；EI／MZV 紅利帶；Klipper 的 K·f² max_accel 縮放。

### Inferences
| # | 技術 | 預期收益（條件） | 成本／風險 | 證據層級 |
|---|---|---|---|---|
| 1 | **識別 f_r、ζ（Pan／Tilt 各 3 姿態）：自由衰減＋T-sweep＋第二顆 LSM6DS3(0x6A) chirp** | 決定其餘排名；無它則整形是盲調 | 低（零硬體 30 分鐘 ＋ 一顆 IMU 與 I²C 接線）；SPI0 被 TFT 占用，勿選 ADXL345/SPI0 | [專案]＋[文獻] Klipper 流程 |
| 2 | **換前饋為「對規劃的有限差分速度＋遠圍欄目標」（變體 B）** | 參考誤差 0.47–2.1°→0.001°；結束尾端 34–76 ms→≈0；使整形與識別可預測。對噪音的影響未知 | 低程式量，**行為改變須 A/B**（hp8、LAeq） | [計算]（sim, 正式碼）；硬體效果 [推論] |
| 3 | **基底律換成含加速度平台的 cycloid／S 曲線（保持 a、jerk cap）** | 同 cap 可行 T 降至 ≈0.455 s（−9%）、峰值 jerk −25%（cycloid 56.8k vs 75.6k）；**但單用 cycloid 在 f_r=20 Hz 的 ±15% 帶殘餘 0.095°（7 次 0.031°），只在 f_r≳30 Hz 或名義上 f_r=k/T 時划算**（f_r=30：ε=0.05° 下 0.46 s）；f_r≤20 Hz 必須配整形 | 改 planner 時間律（單段 rest-to-rest 兩軸相容；多 waypoint 需 C² 設計未驗證） | [計算] |
| 4 | **cycloid 基底＋ ZV／MZV／EI 整形（共同整形器、T_ref−T_n）** | f_r≈20 Hz：同 cap、ε=0.05° 下 0.48–0.50 s（−0…−4%，殘餘 0.004–0.017° 而非 0.031°）；f_r≈12 Hz：7 次 0.71 s→0.52–0.53 s（−26%）；EI 強健至 ±20% | 整形器長度計入 T；兩軸一致性；retarget 需第二階段 | [計算]＋[文獻] |
| 5 | **LP 最佳／時間最優軌跡（離線生成表）** | 上界：0.45 s（f_r 20/30 Hz）、0.46–0.48 s（12 Hz）；同 T=0.5 s 時峰值 jerk −26…−39%、∫a² −9…−17% 且殘餘更低；但為 bang-bang jerk 解，噪音未受約束，不宜直接採用 | 高；僅作基準 | [計算] |
| 6 | **ILC（重複路徑修正）** | 只能學馬達端可見誤差；無負載端感測時對穩定度貢獻不明 | 中–高；重複條件嚴格 | [文獻-摘要] |
| 7 | **平坦性前饋／模型前饋** | 需可靠兩質量模型＋負載感測；7 次律已近 C⁴ | 高 | [文獻]（Weigand）|
| 8 | **step/dir 路線（Klipper 式脈衝層整形、子幀內插、無整數 rpm）** | 消除 ZOH 階梯與量化；實質解決驅動器側地板 | 最高（MCU＋韌體＋CR 模式）；見 `rate_and_mcu.md` | [文獻]（Klipper 架構）|
| — | 純粹降低加速度 | 使用者明確排除；本檔所有上界皆在**不降低 a、不增加 jerk** 的 cap 下 | — | — |

**不建議**：把 ZVD／3HUMP 疊在 7 次律上（長度＋高峰值 a 兩頭吃虧）、在 L=30 ms 低通下直接調整形頻率、以 SPI0 掛 ADXL345、以 ILC 取代前饋修正。
**一句話策略**：先量 f_r → 修前饋 → 換含加速度平台的基底 → 只有 f_r 低於約 20 Hz（或實測 R 超標）才加 MZV／EI；以 `shaping_frontier.py` 的 R(f_r,T) 與 LP 上界判斷每一步值不值得。

### Gaps
- 全部量化收益建立在「無阻尼彈簧＋f_r 已知帶」的模型與專案現行 cap 上；實機的主導機制可能是驅動器側（階梯、換相、PWM），此時整形不會改善可聞噪音——`drive_noise_mechanisms.md` 與 `measurement_protocol.md` 的診斷矩陣應先跑。
- 沒有任何本機實測確認 F5 低通對噪音是有益還是有害；變體 B 的硬體效果未知。
- 各 Pareto 軸的使用者偏好（相機可接受的抖動、可聽噪音上限）未定。
