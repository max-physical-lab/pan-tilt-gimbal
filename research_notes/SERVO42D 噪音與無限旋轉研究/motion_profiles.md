# 雲台 rest-to-rest 運動律（motion law）設計：峰值加速度／jerk／頻譜／殘餘振動／f_r 估測

> 日期脈絡：2026-10。標記說明：**[計算]** = 本機以 `profile_compare.py` 重算（已驗證，可重現：`cd` 到本檔目錄後 `uv run --with numpy python profile_compare.py [--shaped]`）；**[文獻]** = 讀過原文；**[文獻-摘要]** = 只讀到搜尋摘要／目錄頁，未讀全文；**[專案]** = 專案原始碼／文件。
> 計算設定：d=180°（Tilt）、T=0.5 s；所有量皆為 d、T 的純縮放（a∝d/T²、j∝d/T³、∫a²dt∝d²/T³），故下表係數對 Pan（d=40°）及任意 T_ref 皆可直接換算。
> 殘餘振動模型：負載為無阻尼彈簧質量跟隨命令位置 y(t)（z''=ω²(y−z)），運動結束後振幅 = |V(jω)|，V = 命令速度的傅立葉轉換；報告 R(f)=|V|/d（×180° 即 Tilt 端度數）。這是**模型量**，不是量測值。

## Q1. 各軌跡的峰值加速度／jerk／速度與 RMS 力矩代理（含驗證 4 / 5.77 / 7.5 常數）

### Takeaway
解析與數值重算皆確認：4 d/T² 是 rest-to-rest 峰值加速度的理論下限（三角速度／bang-bang），**「等三分」梯形其實是 4.5 d/T²**；quintic = 10/√3 = 5.774 d/T²；專案 7 次多項式 = **7.513 d/T²（不是整 7.5）**，且直接用 `CoordinatedWaypointPlanner` 單段 0→(40°,180°)、T=0.5 s 跑出 Pan/Tilt 皆為 2.1875／7.5132／52.5（×d 對應 T 次方），證實專案實際用的就是 35x⁴−84x⁵+70x⁶−20x⁷。7 次律的 ∫a² 是本表最大者，峰值加速度僅次於 8 d/T² 的純 bang-bang-jerk S 曲線。

### Cited Findings
- **[計算] 主表**（無因次係數；d=180°、T=0.5 s 的物理值為 Cv·d/T、Ca·d/T²、Cj·d/T³；∫a² 欄為 ∫₀¹ s''² dx，括號為相對 cubic 的倍數）：

| 運動律 | Cv | Ca | Cj（端點 j(0+)／中點 j） | ∫a² (相對 cubic) | 峰值速度 °/s | 峰值加速度 °/s² | 峰值 jerk °/s³ |
|---|---|---|---|---|---|---|---|
| 梯形速度 1/3-1/3-1/3 | 1.500 | 4.500 | ∞（a 階躍 0→4.5） | 13.5 (1.125) | 540 | 3240 | ∞ |
| 三角速度（bang-bang a） | 2.000 | 4.000 | ∞（a 階躍，中點 a 反號為衝擊） | 16.0 (1.333) | 720 | 2880 | ∞ |
| S 曲線 tj=T/8（a 平台 T/4，無巡航） | 2.000 | 5.333 | 42.7 / 42.7 | 18.96 (1.58) | 720 | 3840 | 61,440 |
| S 曲線 tj=T/4（無 a 平台） | 2.000 | 8.000 | 32.0 / 32.0 | 21.33 (1.78) | 720 | 5760 | 46,080 |
| cubic（3 次） | 1.500 | 6.000 | ∞（端點 a 階躍 0→6；其餘 j=12） | **12.0 (1.000)** | 540 | 4320 | ∞（連續段 17,280） |
| quintic（3-4-5，min-jerk） | 1.875 | 5.774 | 60.0 / 30.0 | 17.14 (1.43) | 675 | 4157 | 86,400 |
| **7 次（4-5-6-7，專案）** | **2.188** | **7.513** | 0（端點）／52.5（=中點峰值） | 25.45 (2.12) | 788 | **5409** | 75,600 |
| cycloidal（sinusoidal accel） | 2.000 | 6.283 | 39.5 / 39.5 | 19.74 (1.65) | 720 | 4524 | 56,849 |
| modified sine | 1.760 | 5.528 | 69.5 / 23.2 | 15.28 (1.27) | 633 | 3980 | 100,032 |
| modified trapezoid | 2.000 | 4.888 | 61.4 / 61.4 | 17.92 (1.49) | 720 | 3519 | 88,453 |

  腳本 `profile_compare.py` 同時輸出 `v_end≈0, s_end=1`（邊界條件自檢）。
- **[計算] 解析驗證**：
  - 梯形速度、加減速段各佔比例 r：Ca = 1/(r(1−r))，Cv = 1/(1−r)；r=1/2（三角）得最小 4，r=1/3 得 4.5，r=0.25 得 5.33，r=0.1 得 11.1。→ 你的「梯形 4 d/T²」對應三角速度，不是常用的等三分梯形。
  - quintic：s''=60x−180x²+120x³，峰值在 x=(3±√3)/6，值 10/√3=5.7735（腳本 5.774 ✓）；端點 jerk 階躍 ±60；∫j² = 720（數值 719.8 ✓）。
  - 7 次：s'=140x³(1−x)³，峰速（x=0.5）35/16=2.1875（精確）；s'' 峰值 7.5132 在 x=(5−√5)/10≈0.2764（對稱位置 0.7236）；jerk 峰值 52.5=105/2 出現在 x=0.5（加速度過零處）。端點 a、jerk 皆為 0，**snap 階躍**。
  - cycloidal：a=2π sin(2πx)，Ca=2π=6.283，Cj=4π²=39.48，Cv=2。
  - S 曲線（無巡航、對稱，jerk 段佔 T 的 tj 比例）：Ca = 4/(1−2tj)，Cj = Ca/tj；tj→0 趨近三角速度的 4，tj=1/4 時為純 bang-bang jerk 的 8 d/T²。
  - modified sine 與 modified trapezoid 以標準 1/8-3/4-1/8、1/8-1/4-1/4-1/4-1/8 加速度分段重建，結果與教科書值一致（Ca 5.528／4.888、Cj 69.5／61.4、Cv 1.76／2.0）。
- **[專案] 7 次律建構**：`coordinated_planner.py` 每段每軸以 `polynomial_from_boundary((pos, vel·dur, 0, 0), (pos, vel·dur, 0, 0))` 解 7 次多項式（四階邊界：位置、速度、加速度＝0、jerk＝0）；單段 rest-to-rest 時等於上式 35-84-70-20 律。`requested_duration_seconds` 直接設 `time_scale = requested/base_total`，因此所有導數依 T^(−1,−2,−3) 縮放（`sample_normalized` 以 duration^k 還原）。多點時各段在 waypoint 上共享速度（調和平均式切線）且 a=j=0，反向或零段則該軸速度歸零。路徑時間縮放不改幾何，只改 T。 — [`coordinated_planner.py`](../../src/gimbalctl/coordinated_planner.py)、[`trajectory_polynomial.py`](../../src/gimbalctl/trajectory_polynomial.py)、[`docs/gimbal-motion-control-design.md`](../../docs/gimbal-motion-control-design.md)
- **[計算] 實際換算（7 次律、T=0.5 s）**：Tilt（180°）峰速 787.5°/s、峰加速度 5409°/s²、峰 jerk 75,600°/s³；Pan（40°）峰速 175°/s、峰加速度 1202°/s²、峰 jerk 16,800°/s³（兩軸共用同一 s(τ)，只差 d 倍數）。馬達端（齒輪比 Pan 6:1、Tilt 4:1，依專案文件）：Tilt 峰速 ≈525 rpm、峰加速度 ≈21,600°/s²（60 rev/s²）；Pan 峰速 ≈175 rpm、峰加速度 ≈7,200°/s²（20 rev/s²）。
- **[計算] 力矩代理**：純慣性負載時力矩 ∝ a，∫a² 即「力矩平方積分」（I²R 熱與銅損代理）。cubic 的 ∫a²=12 d²/T³ 為所有 rest-to-rest 且 v(0)=v(T)=0 的下限（Euler–Lagrange：最小化 ∫a² 的解是 x⁗=0，即 3 次；數值上本表其餘皆 ≥12）。7 次律的 ∫a² 是 cubic 的 2.12×、quintic 的 1.48×、cycloidal 的 1.29×。這代理忽略摩擦、重力（Tilt 若質心不在軸上會有重力矩）、反電動勢。
- **[文獻-摘要]** 標準 cam 表（Norton 一系列）modified sine Ca≈5.53／起點 jerk≈69.4、modified trapezoid Ca≈4.88／jerk≈61.4：搜尋摘要稱出自 20-sim 的 Cam Motion Profiles 頁（正文未能抓取）— [20-sim Cam Motion Profiles](https://20sim.com/webhelp/toolboxes_mechatronics_toolbox_cam_wizard_cammotionprofiles.php)。與上表**重算值吻合**。
- **[文獻] 衝突來源**：Mech. Sci. 13, 111 (2022) 的 Table 1 列 CYC: CV 2.0／CA 5.9／CJ 52；MS: 1.5／5.5／40；MT: 1.5／4.4／24 — [Mech. Sci. 2022](https://ms.copernicus.org/articles/13/111/2022/)。該表 cycloidal CA=5.9、CJ=52 與解析值 2π=6.283、4π²=39.5 不符，顯然採不同正規化或變體定義；**本筆記不採用該表**，而採可解析驗證的值。

### Inferences
- 同樣 T=0.5 s，「要最低峰值加速度」排序：三角 4.0 < 梯形 4.5 < modified trapezoid 4.89 < S(tj=T/8) 5.33 < modified sine 5.53 < quintic 5.77 < cubic 6.0 < cycloidal 6.28 < **7 次 7.51** < S(tj=T/4) 8.0。專案現用律是平滑（snap 階躍）的代價：換 quintic 可降峰值加速度 23%、換 cycloidal 降 16%。
- 若限制是馬達力矩（峰值加速度）而非平滑度，最小時間 T_min = max(Cv·d/v_max, √(Ca·d/a_max), (Cj·d/j_max)^(1/3))（`required_scale` 的解析形式）；換運動律只是換這三個係數，單一時間尺度的協調架構不變。

### Gaps
- 未找到 Norton 教科書（Cam Design and Manufacturing Handbook）原文頁面；cam 常數僅靠搜尋摘要＋重算互證。
- 力矩代理未含實際負載慣量、摩擦、重力（無 Tilt 質心／慣量資料）。
- 標準加速度分段的 modified sine／trapezoid 有其他變體（例如非 1/8 分段），不同變體係數會變。

## Q2. 加速度頻譜（10–100 Hz 能量）與殘餘振動

### Takeaway
把「命令中非光滑成分」降到最低是關鍵：有加速度階躍的律（梯形、三角、cubic）在 >100 Hz 的絕對能量約為 quintic 的 2600–3500 倍、10–100 Hz 為 26–35 倍。在平滑律之間，7 次律在 10–100 Hz 的絕對加速度能量最低（≈ quintic 的 0.10，cycloidal 的 0.24），殘餘振動包絡在 f≥20 Hz 也最低，但 10 Hz 附近優勢消失，且代價是最高的峰值加速度與 ∫a²。

### Cited Findings
- **[計算] 加速度頻譜能量**（T=0.5 s，20 kHz 取樣、零填補 FFT；能量佔比＝該頻帶／全頻帶；「絕對」欄＝佔比×∫a²，單位 ∫s''²dx，可跨律比較）：

| 運動律 | <10 Hz | 10–100 Hz 佔比 | >100 Hz 佔比 | 10–100 Hz 絕對（相對 quintic） | >100 Hz 絕對 |
|---|---|---|---|---|---|
| 梯形 1/3 | 93.91% | 5.479% | 0.548% | 0.740（29×） | 7.4e-2 |
| 三角速度 | 93.91% | 5.486% | 0.548% | 0.878（35×） | 8.8e-2 |
| cubic | 93.96% | 5.428% | 0.548% | 0.651（26×） | 6.6e-2 |
| S 曲線 tj=T/8 | 99.88% | 0.115% | 2.0e-4% | 0.0218（0.86×） | 3.8e-5 |
| S 曲線 tj=T/4 | 99.78% | 0.223% | 1.6e-4% | 0.0475（1.9×） | 3.5e-5 |
| quintic | 99.85% | 0.148% | 1.4e-4% | 0.0254（1.00） | 2.5e-5 |
| **7 次（專案）** | 99.99% | 0.0104% | ≈0 | **0.0026（0.10×）** | ≈0 |
| cycloidal | 99.94% | 0.056% | 5e-5% | 0.0110（0.43×） | 1.1e-5 |
| modified sine | 99.60% | 0.399% | 2.2e-4% | 0.0610（2.4×） | 3.3e-5 |
| modified trapezoid | 99.66% | 0.340% | 1.4e-4% | 0.0610（2.4×） | 2.6e-5 |

- **[計算] 殘餘振動包絡** R(f)＝|V|/d（±5% 頻窗內取最大，避免讀到 cycloidal 在 f=k/T=2k Hz 的精確零點）；×180° 為 Tilt 負載端殘餘振幅（°）：

| 運動律 | 10 Hz | 15 Hz | 20 Hz | 30 Hz | 50 Hz | 100 Hz |
|---|---|---|---|---|---|---|
| 梯形 1/3 | 1.4e-2 | 5.9e-3 | 3.6e-3 | 1.6e-3 | 5.7e-4 | 1.5e-4 |
| 三角速度 | 1.6e-2 | 7.7e-3 | 2.2e-3 | 1.8e-3 | 6.5e-4 | 1.7e-4 |
| cubic | 1.2e-2 | 5.4e-3 | 3.1e-3 | 1.4e-3 | 5.3e-4 | 1.3e-4 |
| S 曲線 tj=T/8 | 7.2e-3 | 1.1e-3 | 6.2e-4 | 1.9e-4 | 3.7e-5 | 6.1e-6 |
| S 曲線 tj=T/4 | 4.6e-3 | 1.1e-3 | 7.3e-4 | 2.1e-4 | 4.1e-5 | 5.6e-6 |
| quintic | 2.8e-3 | 1.2e-3 | 5.6e-4 | 1.6e-4 | 3.3e-5 | 4.5e-6 |
| **7 次** | 2.0e-3 | 3.3e-4 | 1.1e-4 | 2.2e-5 | 3.3e-6 | 2.0e-7 |
| cycloidal | 2.2e-3 | 7.7e-4 | 3.8e-4 | 1.1e-4 | 2.2e-5 | 3.0e-6 |
| modified sine | 4.7e-3 | 1.6e-3 | 5.6e-4 | 2.1e-4 | 3.7e-5 | 5.3e-6 |
| modified trapezoid | 5.2e-3 | 1.1e-3 | 4.4e-4 | 2.0e-4 | 3.5e-5 | 4.5e-6 |

  例：若 Tilt 負載共振 20 Hz、不阻尼，7 次律殘餘 ≈1.1e-4×180°≈0.02°；quintic ≈0.10°；cubic ≈0.56°。實際有阻尼，殘餘衰減更快；此為上界型估計。
- **[計算] 衰減斜率（由包絡表 10→100 Hz 的比值倒推的對數斜率）**：cubic −1.96、梯形 −1.97、quintic −2.8、cycloidal −2.9、7 次 −4.0。即「端點 a 階躍→約 f⁻²、jerk 階躍→約 f⁻³、snap 階躍→f⁻⁴」；7 次律端點 a=j=0 正是多一階衰減的來源。
- **[計算] cycloidal 零點**：因速度為 (1−cos 2πx)，在 f=k/T（k≥2）|V| 精確為 0（本表 20、40 Hz 讀到 1e-16）。其他律無整條精確零點。
- **[計算] 命令本身在 10–40 Hz 的速度內容**（band-pass 後 RMS／峰速）：梯形 0.88%、三角 0.74%、cubic 0.65%、modified sine 0.30%、modified trapezoid 0.28%、S(tj=T/4) 0.25%、quintic 0.17%、S(tj=T/8) 0.12%、cycloidal 0.10%、**7 次 0.036%**。
- **[專案] 現有硬體鏈的底噪**：2026-10-07 Lyra 實測 500 Hz F5 前饋串流，10–40 Hz 頓挫約 2%（Pan）／3–5%（Tilt）的規劃峰速，「接近驅動器自身等速漣波底線」；100 Hz 舊做法達 39–106% — [`docs/gimbal-motion-control-design.md`](../../docs/gimbal-motion-control-design.md)（「頓挫」確切定義文件未給）。

### Inferences
- 上列「命令自身 10–40 Hz 內容」最多 ≈0.9%（梯形）、平滑律 ≤0.3%，都小於專案實測 2–5% 的硬體鏈底噪（若兩者量測定義相近）。**推論：在已有速度前饋＋定時 F5 的現狀，平滑律之間（quintic／cycloidal／7 次）的頻譜差異，低於目前量測可分辨的頓挫底線**；只有「含加速度階躍的律」才可能抬高 10–40 Hz 頓挫。
- 7 次律在 >100 Hz 的優勢（相對 cycloidal 約 10⁻⁵ 量級）在現實裡大概無法兌現：F5 速度欄位是整數 RPM（Tilt 峰速 525 rpm，量化步階 ≈0.19%）、2 ms 幀、驅動器內環，都會注入 >100 Hz 內容。此為推論，未量測。
- 殘餘振動模型把負載當作「跟隨命令位置」；Tilt 沒有負載端感測器，無法直接驗證 R(f)。

### Gaps
- 無法驗證「頻譜差異 vs 可聽噪音」的量化對應（缺麥克風／加速度計對照實驗；實務上步進／FOC 驅動器的 PWM、換相、微步諧波噪音與運動律是獨立來源，此點目前只有部落格／專利級來源，見 Q3）。
- 「頓挫」指標（專案文件）無明確定義，上述比較只能定性。

## Q3. 適用準則與文獻：殘餘振動 vs jerk、input shaping、最小能量；低峰值加速度 vs 端點非零 jerk

### Takeaway
文獻與計算一致：殘餘振動由命令頻譜在 f_r 的值決定（V(jω_r)），降低峰值加速度並不等於降低殘餘振動；端點「第一個不連續的導數階數」決定高頻衰減斜率，jerk 階躍（quintic、cycloidal、modified sine）→ f⁻³，snap 階躍（7 次）→ f⁻⁴，但連續階數越高 ∫a² 越大（cubic 12→quintic 17.1→7 次 25.5），且 quintic→7 次的峰值加速度由 5.77 升到 7.51 d/T²。已知 f_r 時，input shaping（ZV／ZVD／EI）以「加上 T 的 shaper 長度」換取在 f_r 的精確零點；與平滑律疊用可再降 1–2 個數量級。

### Cited Findings
- **[文獻] ZV shaper**：兩脈衝 [A_i; t_i]=[1/(1+K), K/(1+K); 0, 0.5T_d]，K=exp(−ζπ/√(1−ζ²))，T_d＝阻尼振動週期；殘餘振動公式 V(ω,ζ)=e^{−ζωt_n}√(C²+S²)；shaper 與任意命令摺積，所產生命令的上升時間增加 shaper 長度。ZVD 另加 dV/dω=0 約束，**時長為 ZV 的 2 倍（ZV＝T_d/2，ZVD＝1 個週期）**，對建模誤差顯著較穩健；Specified-Insensitivity（SI）／頻率取樣法可設計任意寬度；也有以感測回授線上調 shaper 的自適應方法 — Singh & Singhose, *Tutorial on Input Shaping/Time Delay Control of Maneuvering Flexible Structures*（2002 ACC tutorial）[PDF](https://code.eng.buffalo.edu/tdf/papers/acc_tut.pdf)。
- **[文獻-摘要]** Singhose 對 command shaping 50 年的回顧（Int. J. Precision Eng. Manuf. 2009）分三類：硬體設計、回授控制、command shaping；指出殘餘振動從奈米定位到大型吊車皆有 — [Springer](https://link.springer.com/article/10.1007%2Fs12541-009-0084-2)；搜尋摘要另稱 EI（extra-insensitive）shaper 的 insensitivity 寬度比 ZV、ZVD 大 — [Singhose 相關論文列表](https://folk.ntnu.no/skoge/prost/proceedings/ifac2005/Fullpapers/04532.pdf)。
- **[計算] shaper 不敏感度（無阻尼，殘餘振動 ≤5%／≤2% 的歸一化頻率帶寬）**：ZV 0.968–1.032（寬 0.064／2%：0.025）；ZVD 0.856–1.144（0.287／0.181）；EI(5%) 0.80–1.20（0.40）；ZVDD 0.76–1.24（0.48／0.35）。EI 脈衝取 [(1+V)/4, (1−V)/2, (1+V)/4]、時刻 [0, T_d/2, T_d]（V=容許 5%，Singhose 等人的定義，**憑記憶**、本次未取得原文；結果 0.064／0.287／0.40 與文獻常見值量級一致，但未逐字核對）。
- **[計算] 與平滑律疊用（總時間固定 0.5 s，基底律壓縮為 T−shaper 長度；R 為包絡，在 0.7／0.85／1.0／1.15／1.3×f_n）**，以 7 次律 f_n=40 Hz 為例：未整形 2.9e-5／1.3e-5／8.2e-6／4.6e-6／2.8e-6；ZV 整形 1.9e-5／4.7e-6／4.2e-7／1.1e-6／1.2e-6；ZVD 整形 9.0e-6／1.1e-6／6.0e-8／4.0e-7／7.0e-7。代價：峰值加速度 5409→5690（ZV）→5994（ZVD）°/s²（+5%／+11%）。20 Hz 時代價 +11%／+23%（ZV 25 ms／ZVD 50 ms）。完整表見腳本 `--shaped`。±15% 頻率誤差下 ZV 僅改善 ≈3–4×、ZVD ≈11–12×；精準命中 f_r 時 ZV ≈20×、ZVD ≈140×（皆為模型值）。
- **[文獻-摘要]** Meckl & Seering（1985 起）：用 ramped sinusoid（及諧波）或 versine 組合，選係數使命令頻譜在 f_r（及其周圍區間）能量最小，再以峰值加速度約束做數值最佳化（Purdue Meckl 團隊後續論文）— [Purdue thesis 搜尋結果](https://docs.lib.purdue.edu/open_access_theses/1340)。
- **[文獻-摘要]** Biagiotti & Melchiorri, *Trajectory Planning for Automatic Machines and Robots*（Springer 2008/2009）：書中以時域／頻域比較主要軌跡規劃技術並討論振動抑制；作者另有 *Damped Harmonic Smoother* 與 *Optimization of Generalized S-curve Trajectories for Residual Vibration Suppression and Compliance with Kinematic Bounds* — [書目頁](https://ebook.library.uitm.edu.my/Record/6457/Description)、[作者頁](https://cris.unibo.it/cris/rp/rp17990)。原文頁面未能取得（`PP_Optimal Trajectories for Vibration.pdf` 回 403）。
- **[文獻-摘要]** 「minimum-jerk（∫j²）rest-to-rest ⇒ 5 次多項式」為標準結果；jerk 對應力矩變化率，jerk 受限使致動器負載更平滑 — [Lu, Minimum-jerk Trajectory Planning（PolyU）](https://ira.lib.polyu.edu.hk/bitstream/10397/82312/1/Lu_Minimum-jerk_Trajectory_Planning.pdf)。
- **[計算] 最小化準則對應**：min ∫a² → 3 次（但端點 a 階躍，f⁻² 衰減）；min ∫j² → 5 次（端點 a=0，j 階躍）；min ∫snap² → 7 次（端點 a=j=0，snap 階躍）。三者是同一 Euler–Lagrange 家族：每多約束一階端點連續，時域代價（Ca、∫a²）與頻域收益（斜率 −1 階）互換。
- **[文獻-低品質／廠商]** S 曲線「降低可聞噪音與系統振動、減少伺服超調」— [Zaber](https://www.zaber.com/articles/jerk-control)（全文無量化數據、無實驗）；步進馬達噪音主要來自換相電流階躍與力矩漣波，S 曲線／jerk 限制減少低頻共振激發 — [JLC 部落格摘要](https://jlcmc.com/blog/stepper-motor-noise)、[Allegro 技術文件](https://www.allegromicro.com/en/insights-and-innovations/technical-documents/stepper-decay)。皆為廠商／部落格級，僅作定性參考。
- **[計算] 端點 jerk 與中點過零斜率**：各律在 a 過零（x=0.5，齒隙／力矩換向處）的 |j|：cubic 12、quintic 30、modified sine 23.2、cycloidal 39.5、S(tj=T/8) 42.7、7 次 52.5、modified trapezoid 61.4（單位 d/T³）。7 次律的最大 jerk 正好落在力矩過零處。

### Inferences
- 「低峰值加速度」與「端點 jerk 為零」在 rest-to-rest 固定 T 下互斥：從 cubic→quintic→7 次，端點連續階數每增一階，Ca 依序 6.0（cubic）→5.77（quintic）→7.51（7 次）、∫a² 依序 12→17.1→25.5；cubic→quintic 峰值加速度並未上升，真正的代價出現在 quintic→7 次。**7 次律相當於用 +30% 峰值加速度換 f⁻³→f⁻⁴ 的一階頻率衰減**；最顯著受益是 f_r 較高且命令端點 jerk 階躍會激發它的情形。
- 對 Tilt（f_r 未知）：若 f_r<15 Hz，7 次與 cycloidal／quintic 的差異不大（10 Hz 包絡 2.0e-3 vs 2.2e-3 vs 2.8e-3）；f_r>30 Hz 7 次明顯勝出（相對 cycloidal 5–15×、相對 quintic 7–22×）。
- 齒輪機構的齒隙（backlash）在力矩換向（a 過零）時被穿越；穿越速度與該處 j 成正比（推論，未驗證）。若齒隙敲擊是噪音主因，應壓低 a 過零斜率，此時 modified sine（23.2）、quintic（30）優於 7 次（52.5）；這與「端點 jerk 為零」準則不同，無文獻直接證實。

### Gaps
- 沒找到「stepper／closed-loop stepper 噪音 dB vs 運動律」的對照實驗或量化文獻；僅有廠商定性說法。
- Singhose 回顧、Meckl–Seering、Biagiotti 皆未取得全文，因此「準則細節」取自搜尋摘要；EI shaper 定義憑記憶（數值自洽）。
- 帶殘餘阻尼、非線性齒隙與摩擦的分析無文獻支持。

## Q4. f_r 未知時如何選運動律；與協調雙軸單一時間尺度的相容性

### Takeaway
在目前 T_ref=0.5 s 下，若沒有 f_r，採「最壞頻帶最小化」準則：0.5 s 內所有平滑律在 f<10 Hz 區間差別不大（2–5×10⁻³），所以應以 10–15 Hz 以上為頻帶假設；此時 7 次（現行）殘餘最低但峰值加速度最高，cycloidal 是以 1.1–15× 較差殘餘換 16% 峰加速度、22% ∫a²、16% 追蹤誤差的折衷。路徑時間縮放（T_ref·L/π）下所有運動律皆自相似縮放，換運動律只需換 s(τ)，雙軸共用 normalized progress 的架構不受影響。

### Cited Findings
- **[計算] 無 f_r 先驗時的對照量**（相對 7 次律，T=0.5 s；>1 表示比 7 次差／高）：

| 運動律 | 峰值加速度 | ∫a² | R@10 | R@20 | R@50 | R@100 | 追蹤誤差（F5 速度前饋，10 Hz 帶寬） |
|---|---|---|---|---|---|---|---|
| quintic | 0.77× | 0.67× | 1.4× | 5.1× | 10× | 23× | 0.77× |
| cycloidal | 0.84× | 0.78× | 1.1× | 3.5× | 6.7× | 15× | 0.84× |
| modified trapezoid | 0.65× | 0.70× | 2.6× | 4.0× | 11× | 23× | 0.67× |
| modified sine | 0.74× | 0.60× | 2.4× | 5.1× | 11× | 27× | 0.75× |
| S 曲線 tj=T/8 | 0.71× | 0.74× | 3.6× | 5.6× | 11× | 31× | 0.73× |
| cubic | 0.80× | 0.47× | 6× | 28× | 160× | 650× | 0.73× |
| 梯形 1/3 | 0.60× | 0.53× | 7× | 33× | 170× | 750× | 0.63× |

- **[計算] 追蹤誤差模型**：二階伺服（ζ=0.7）跟隨命令，e''+2ζωe'+ω²e = a + (無速度前饋時另加 2ζωv)。無速度前饋時峰誤差由速度主導（5/10/20 Hz 帶寬下 7 次律 35.7／17.7／8.8°，cubic 24.3／12.1／6.0°）；有理想速度前饋（專案 F5 前饋的目標方向）時由加速度主導：10 Hz 帶寬下 7 次 1.37°、quintic 1.06°、cycloidal 1.15°、modified trapezoid 0.92°、cubic 1.00°、梯形 0.86°（20 Hz 帶寬：0.34／0.26／0.29／0.23／0.26／0.21）。這是二階模型，非 SERVO42D 實際位置環；用於排序，不用於預測絕對值。
- **[專案] 單一時間尺度**：`POST /api/motion/position/path` 以 `T_ref × L / π` 將時間尺度交給 planner；`sample_normalized(progress)` 以 duration^k 還原導數，位置與 T 無關。路徑起點／終點兩軸皆停穩，中途 waypoint 只有反向軸降為零 — [`docs/gimbal-motion-control-design.md`](../../docs/gimbal-motion-control-design.md)、[`coordinated_planner.py`](../../src/gimbalctl/coordinated_planner.py)。
- **[計算] 縮放律**：a∝T⁻²、j∝T⁻³、∫a²∝T⁻³、頻譜座標 f·T 不變。T 縮短為 0.25 s 時，所有加速度×4、jerk×8，R(f) 曲線沿頻率軸右移 2×（相同 f 的殘餘 R 因 f·T 減半而升高約 2^n，n=2–4）。

### Inferences
- **雙軸相容性**：目前 planner 把「幾何（waypoint 切線）」與「時間律」融合在每段 7 次多項式內（knot 處 a=j=0）。要換成別的律，建議把路徑參數 σ(τ)=s(τ/T) 與幾何 q(σ) 分離；對單段 rest-to-rest（Pan 40°、Tilt 180° 同時起止），兩軸本就是 q_i = A_i + d_i·s(τ)，s 取任何上表律都完全相容，且各軸 Ca·d_i 自動成比例。多點穿越（不停止）時 s(σ) 需配幾何的 C¹/C² 連續，本次未驗證非 7 次律在非停止 waypoint 的連續性，需另行設計（如以路徑弧長或調和平均切線配合 s）。
- **實務規則**（f_r 未知）：(1) 優先用整個頻帶 [f_lo,f_hi] 的包絡最大值當準則（上表）；(2) 當 f_r 位於 ≥20 Hz，選 7 次（現行）最小化殘餘，並接受 +30% 峰加速度；(3) 當 f_r 可能 ≤15 Hz 或實測受力矩／熱／追蹤誤差支配，選 cycloidal（遞減 16% 峰值加速度）或 quintic；(4) 可調整 T 使 f_r·T 落在 cycloidal 零點（見 Q5 的 T 掃描法）。
- 目前兩軸的 T_ref=0.5 s 下，Tilt 180° 的峰值加速度是 Pan 的 4.5 倍（d 比），所以對力矩、熱與追蹤誤差，Tilt 是約束軸；Pan 的殘餘振動絕對量只有 Tilt 的 22%（40/180）。

### Gaps
- 非停止 waypoint 路徑下，各運動律如何保持 C² 連續與單一時間尺度的實作細節未推導。
- 缺少兩軸真實慣量／共振頻率，無法預先選出一個「正確」律。

## Q5. 以現有感測器估 f_r 的實驗方法

### Takeaway
用 200 Hz 的 0x35 Encoder（Nyquist 100 Hz）與 Pan IMU（將 LSM6DS3 由 52 Hz 提高到 ≥416 Hz）做：(a) 小振幅 log chirp／sine sweep，估 command→encoder 與 command→IMU 頻響（Welch、相干函數）；(b) 小步階／敲擊的自由衰減 FFT；(c) 對 cycloidal 律掃描 T，利用「殘餘振動在 f_r·T=整數時為零」找出 f_r；Tilt 只有馬達端 Encoder 時，只能偵測共振在馬達位置迴路上的簽名（反共振凹陷、迴路增益峰值），無法直接看負載端。

### Cited Findings
- **[專案] 感測器現況**：Encoder 0x35 auto-return 週期 5 ms（題設 200 Hz）；專案文件稱 0x35 為「不受 0x92 影響的原始累計 encoder」，每筆帶 monotonic 接收時戳與 age，另一份文件記錄 SR_vFOC 停車附近 0x35 約 188 counts 範圍（≈馬達端 4° p-p）；IMU LSM6DS3 目前 52 Hz，只固定在 Pan 平台上，不會跟著 Tilt 負載轉；文件明載 52 Hz 不足以辨認約 26 Hz 以上訊號，下一階段需 FIFO 與 ≥200 Hz — [`gimbal-motion-control-design.md`](../../docs/gimbal-motion-control-design.md)、[`gimbal-can.md`](../../docs/gimbal-can.md)、[`gimbal-low-speed-jitter-investigation.md`](../../docs/gimbal-low-speed-jitter-investigation.md)。
- **[文獻] LSM6DS3 資料表（DocID026899 Rev 10）**：加速度計 ODR 12.5／26／52／104／208／416／833 Hz／1.66／3.33／6.66 kHz；類比抗混疊濾波器 BW_XL 可選 400／200／100／50 Hz；Table 48（欄位係從 PDF 文字解析，XL_BW_SCAL_ODR=0 欄）：BW 由 ODR 決定時，ODR 208 Hz→100 Hz、416 Hz→200 Hz、833 Hz 與 1.66 kHz→400 Hz、104–12.5 Hz→50 Hz；陀螺儀 ODR 12.5 Hz 至至少 1.66 kHz（表於該頁截斷）；FIFO 最大 8 kB — [LSM6DS3 datasheet](https://docs.arduino.cc/resources/datasheets/LSM6DS3-datasheet.pdf)；FIFO 與 6.66 kHz／3.33 kHz 上限亦見 [DigiKey 資料表頁](https://digikey.jp/ja/htmldatasheets/production/1745170/0/0/1/lsm6ds3-datasheet.html)。
- **[文獻-摘要]** 頻響識別：以掃頻（sine sweep／chirp／multisine）激發，從指定輸入到輸出估計傳遞函數；伺服驅動器工業做法為在指令加掃描交流訊號並由 Encoder／電流量測，由振幅峰值與反共振點判定共振頻率；並有將「速度迴路共振」與「位置迴路振動」分開識別的 sine-sweep 複合序列法 — [Kollmorgen: Using Bode Plots to Improve Performance](https://www.kollmorgen.com/sites/default/files/Using%20Bode%20Plots%20to%20Improve%20Performance.pdf)、[US20030201748A1](https://patents.google.com/patent/US20030201748A1/en)（僅讀到搜尋摘要）。
- **[文獻]** 自適應 shaper 以感測回授調整 shaper 參數降低殘餘振動（Tzes–Yurkovich、Khorrami 等；Bodson 用遞迴最小平方）— Singh & Singhose tutorial（連結見 Q3）。
- **[計算] 取樣極限**：Encoder 200 Hz → Nyquist 100 Hz，且為瞬時取樣（無抗混疊），>100 Hz 的共振會折疊（例：130 Hz→70 Hz）；IMU 52 Hz→26 Hz，且資料表 Table 48 顯示 ≤104 Hz ODR 時類比濾波器 BW 為 50 Hz，>26 Hz 的成分會混疊進 0–26 Hz。F5 命令流 500 Hz → 命令可激發至 ≤250 Hz。

### Inferences（建議流程；皆為推論，未在本機驗證）
1. **IMU 先升頻**：Pan 靜止時把加速度 ODR 設 833 Hz（BW 400 Hz）、陀螺 833 Hz，用 FIFO 讀；用 Pan 上不重要的小動作或敲擊做 impulse test，FFT 看 20–300 Hz 峰值，區別板子／支架／Pan 平台本身的共振。注意 IMU 只在 Pan 平台上，Tilt 負載的共振只能透過反作用力與結構傳到 Pan 平台時才可能被看到，不能當作 Tilt 負載的量測。
2. **Encoder 頻響（兩軸皆可）**：F5 在 500 Hz 發送 0.2–0.5° 平台端、2–100 Hz、20–30 s 的 log chirp（先確認不撞限位、驅動器不 saturate），記錄 Encoder 與命令的對齊時戳（CAN RX monotonic）；以 H1 估計 + 相干函數，並對齊 5 ms 時戳抖動（對 100 Hz 只佔 0.5 週期，必須用實測時戳重新插值）。尋找 |H| 峰與反共振凹陷；因為是馬達端 Encoder，共振的簽名是「迴路增益尖峰／相位陡降」而非負載振幅。
3. **步階／殘餘法**：用目前 7 次律或 cycloidal 做小角度（如 5°）短時間（0.1–0.2 s）移動，結束後用 Encoder（馬達端）與 Pan IMU 看自由衰減 FFT 與衰減率（得 ζ）。
4. **T 掃描（利用 cycloidal 零點）**：固定距離，依序改 T（如 0.30→0.80 s，步長 0.02 s），用 cycloidal 律，量測運動後 0.2–0.5 s 的殘餘能量；殘餘在 f_r·T=k（整數 k≥2）處降至零附近、k+½ 附近最大，零點出現在 T_k=k/f_r，相鄰零點間距 ΔT=1/f_r，故 f_r=1/ΔT（f_r=20 Hz→ΔT=50 ms；f_r=60 Hz→ΔT≈16.7 ms，需 ≤4 ms 步長，受 2 ms 幀量化限制）。cycloidal 零點位置（f=k/T）已計算驗證，但「用此法識別 f_r」是推論，且需先確認殘餘能量量測靈敏度。
5. **聲學交叉驗證**：用手機／接觸式麥克風錄 chirp 與 T 掃描時的頻譜，可看到 Encoder／IMU 取樣極限以上的結構共振（kHz 級），並區分運動律相關成分與驅動器 PWM／換相成分。

### Gaps
- Tilt 負載端無任何感測器，無法確認 Tilt 負載共振頻率；僅能用馬達端 Encoder 的間接簽名或另外加 IMU／加速度計。
- 0x35 在 5 ms 週期下的實際到達間隔與抖動分布（文件只有 2026-10-04 靜止 50 ms 實測，動態 5 ms 無資料）、以及 Encoder 數值是否真的是即時取樣時刻（韌體延遲）未知，這決定相位估計的可信度。
- SERVO42D 是否有可讀的電流／力矩回報作為更好的共振偵測量，我沒有查（超出本任務範圍／未取得手冊）。
- 沒有找到對「閉環步進馬達」的頻響識別專文；以上方法取自一般伺服識別慣例。

## Q6. 建議（以數字為依據）

### Takeaway
以現有的 T_ref=0.5 s 與「f_r 未知」：**保留 7 次律作為預設即可，但不要再往更高階走；若量測顯示力矩／熱／追蹤誤差是主瓶頸而非共振，改 cycloidal（或 quintic）為最小代價的替代**。要替換前先做 Q5 的頻響／T 掃描取得 f_r；若 f_r 已知，則 cycloidal 疊 ZVD 或在 cycloidal 零點調 T，比盲選更有效。

### Cited Findings
- **[計算] 現用 7 次 vs cycloidal vs quintic，關鍵差數（T=0.5 s，Tilt）**：
  - 峰值加速度：5409 vs 4524 vs 4157 °/s²；
  - ∫a²（熱／力矩²代理）：25.45 vs 19.74 vs 17.14（相對 cubic 2.12／1.65／1.43）；
  - 峰 jerk：75,600 vs 56,849 vs 86,400 °/s³；
  - 10–100 Hz 加速度能量：0.0026 vs 0.0110 vs 0.0254；
  - R(20 Hz)：1.1e-4 vs 3.8e-4 vs 5.6e-4；R(50 Hz)：3.3e-6 vs 2.2e-5 vs 3.3e-5；
  - 有速度前饋的追蹤誤差（10 Hz 帶寬）：1.37° vs 1.15° vs 1.06°。
- **[計算] 不該用**：梯形、三角、cubic（端點 a 階躍→f⁻²，10–100 Hz 加速度能量 26–35× quintic；R(50 Hz) 160–170× 7 次）。cubic 雖有最小 ∫a²（熱最少），但端點力矩階躍。
- **[計算] 若只能選一個替代**：modified sine 的峰 a（5.53）與 ∫a²（15.3）皆低於 quintic，且 a 過零處 jerk 最低（23.2），但 jerk 峰值 69.5 d/T³（最高）與 10–100 Hz 能量 2.4× quintic；modified trapezoid 峰 a 最低（4.89）但同樣 jerk 峰高、頻譜差。

### Inferences
- 排序（優先序＝降低振動激發）：7 次 > cycloidal > quintic > S(tj=T/8) ≈ modified sine ≈ modified trapezoid >> cubic／梯形。優先序為降低力矩／熱／追蹤誤差時：modified trapezoid（峰 a 4.89）≈ modified sine（∫a² 15.3）> quintic > cycloidal > 7 次（cubic 與梯形 ∫a² 最低但有端點階躍，不列入）。cycloidal 在兩個排序中都居中，是最穩的折衷。
- 因為 F5 速度量化、2 ms 幀與驅動器底噪（2–5% 頓挫）可能高於命令本身的頻譜差異（見 Q2），**運動律替換的預期收益在聽覺上可能有限**；先量到 f_r、確認共振是否為噪音來源，再決定是否替換。
- 實作建議：保留 `sample_normalized` 的單一 normalized-time 介面，新增可選的 time-law（s(τ)）參數；以 `profile_compare.py` 的係數更新 `required_scale`（Cv、Ca、Cj）；所有 profile 皆 d、T 相似縮放，故兩軸共用進度仍成立。

### Gaps
- 沒有實機噪音／振動量測可證實任何運動律替換的實際收益。
- 非停止 waypoint 下的替換方案、ZVD 疊 cycloidal 的實機驗證、以及 Tilt 負載端振動量測，皆尚待實驗。
