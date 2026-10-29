# 以 Klipper 式「時戳 step 佇列 + STEP/DIR 脈衝」架構複製到 SERVO42D 兩軸雲台

> 日期 2026-10-09。只研究、不改 repo。標記：**[V]** = 已讀一手來源原文（Klipper 官方文件／GitHub master 原始碼／MKS 手冊 PDF／本機檔）；**[V-snip]** = 僅搜尋摘要或二手轉述，未讀全文；**[Derived]** = 由已引用常數做的算術；**[Inf]** = 推論／判斷（非量測）。
> 路徑縮寫：`G` = `/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal`；`S` = `/Users/chenliangyu/project/max-physical-lab/stewart-platform`；`KS` = Klipper GitHub master（2026-10-09 讀取）`https://github.com/Klipper3d/klipper/blob/master`。
> 本機既有相關筆記（同資料夾）：`rate_and_mcu.md`（1 kHz/MCU 卸載決策表）、`drive_noise_mechanisms.md`、`motion_profiles.md`。本檔不重複其結論，只在處補充引用。

## 0. 一頁結論（供報告撰寫者）

1. **前提修正**：Klipper 的 CAN **不是**「用 CAN 即時控制步進馬達」。CAN 只是 Klipper 自己的 MCU 指令協定（與 USB/UART 同一套）的另一種傳輸層，載的是「帶 MCU 時戳、提前 ≥100 ms 送達的壓縮 `queue_step` 指令」，**STEP 腳位邊緣永遠由終端 MCU 的硬體計時器本地產生**。CAN 沒有即時保證，靠的是「提前排程 + 每顆 MCU 的時脈回歸同步」。
2. **平順度的第一性原理**：(a) 步進時刻由「位置(t) 反解」精確求得（非 Bresenham），MCU 以 µs 級定時中斷吐出；(b) 驅動器看到的是**連續的脈衝串**——命令更新率 = 脈衝率（本機數十 kHz），沒有 500 Hz 的速度階梯；(c) TMC 類驅動器再把每個 STEP 內插成 256 微步。SERVO42D 沒有 stealthChop，但有**自己的 MPlyer 256 內插 + FOC/CLOSE 閉環**；Klipper 的 input shaping 只作用於 toolhead 運動學的 stepper（`manual_stepper`／`kinematics: none` 不吃），且本專案 7 次多項式 planner 在 10–40 Hz 的能量已遠低於 trapezoid + shaper（見 `motion_profiles.md`）。**真正值得複製的是「MCU 時戳佇列 + 脈衝介面」這一層，不是 Klipper 的 host 規劃層。**
3. **SERVO42D 可行性（[V]）**：手冊明載脈衝介面（STP/DIR/EN + COM 共陽光耦、3.3–24 V、**最大 160 kHz**）、模式 CR_OPEN/CR_CLOSE/CR_vFOC；16 細分 = 3200 脈衝/圈；CAN 與脈衝端子在板子**不同排端子**，實體上可並存。**未知（需 1 小時台架測試）**：CR 模式下 CAN 的 0x30/0x31/0x32/0x35/0x39/0x33 是否照常回應（手冊只說 0xF1–0xFF 運動/匯流排指令僅 SR 有效，且 0xF1 在 CR 只能查校準狀態）、最小脈寬（官方 issue #25 無人回答）。
4. **脈衝率不是瓶頸（[Derived]）**：Tilt 800°/s（馬達 533 rpm）在 32 細分 = 56.9 kpps（上限的 36%）、64 細分 = 113.8 kpps（71%）；Pan 175°/s 在 64 細分 = 37 kpps。128 細分以上 Tilt 800°/s 即超過 160 kHz。建議 32 或 64 細分 + 保持 MPlyer 開。
5. **最大的整合代價**：Klipper 沒有「即時改寫已排程軌跡」的機制（官方預設提前 0.1–1.0 s 排程，已送 MCU 的步進不可撤回），與本專案「tracking mode / latest-wins retarget / 5–50 ms 級重規劃」衝突；`manual_stepper` 只有 trapezoid（起訖速度 0），不能直接餵 7 次多項式。結論：**Option A（直接用 Klipper）適合做「脈衝介面有沒有賺」的證據實驗與預排程路徑；要進產品、要 tracking，應走 Option B（自寫 RP2040 PIO/計時器 + Klipper 式 `(interval,count,add)` 佇列，host 仍是本專案 Python planner）**。
6. **最便宜的第一個實驗**：(Step 0，零硬體) 把一顆馬達用 `0x82` 切到 CR_CLOSE，驗證 CAN 讀回在脈衝模式是否還活著；(Step 1，Pico ≈ 數美元) 刷 Klipper 韌體，用 `console.py` 直接下 `queue_step`（bench.md 的同款指令）送定速／梯形脈衝，與現行 F5 pacer 在**同一軌跡**下比較麥克風頻譜與編碼器速度漣波。細節見 Q7。

---

## Q1. Klipper 管線：host 運動學／look-ahead／trapezoid → step 壓縮 → MCU 時戳佇列 → 時脈同步 → MCU 在數十 kHz 的行為；CAN 實際載什麼

### Takeaway
Klipper 把「何時踩哪一步」整個算在 host（Pi）上：look-ahead + trapezoid 產生**無 jerk 限制的恆加速度**運動，再由 iterative solver 反解每一步的 MCU 時鐘時刻，壓縮成 `queue_step(interval,count,add)` 三元組，提前 ≥100 ms 送到 MCU；MCU 只做「計時器中斷到點就翻 STEP 腳」。CAN 只是這套協定的傳輸層之一。

### Cited Findings
- 運動路徑：`ToolHead.move() → LookAheadQueue.add_move() → LookAheadQueue.flush() → Move.set_junction()`（trapezoid 產生器把每個 move 切成 加速／等速／減速 三段）→ `trapq_append()`；步進產生由每顆 stepper 一條 C 背景執行緒（`itersolve_generate_steps`）完成。 [V] — [Klipper Code Overview](https://www.klipper3d.org/Code_Overview.html)
- iterative solver 的目標是「給定 位置(t) 函式，找出步進時刻」，以反覆猜時間→回饋收斂；**不使用 Bresenham 之類的運動學估算**，宣稱每個步進事件排程精度「25 µs 或更好」。 [V] — [Klipper Code Overview](https://www.klipper3d.org/Code_Overview.html)、[Klipper Features](https://www.klipper3d.org/Features.html)
- 步進壓縮：`stepcompress_append()` 把步進時刻存成 MCU 時鐘計數，`stepcompress_flush()→compress_bisect_add()` 產生 `queue_step` 指令；協定參數為 `interval`、`count`、`add`；MCU 對 `count` 次執行 `do_step(); next_wake_time = last_wake_time + interval; interval += add;`。原始碼宣告 `queue_step oid=%c interval=%u count=%hu add=%hi`。 [V] — [Code Overview](https://www.klipper3d.org/Code_Overview.html)、[stepper.c](https://github.com/Klipper3d/klipper/blob/master/src/stepper.c)
- 緩衝：「正常情況下 queue_step 在其第一步時刻之前 **至少 100 ms** 就被解析並排入佇列」。toolhead 常數：`BUFFER_TIME_START=0.250 s`、`BUFFER_TIME_HIGH=1.0 s`、`LOOKAHEAD_FLUSH_TIME=0.150 s`；motion_queuing 常數：`MIN_KIN_TIME=0.100`、`BGFLUSH_LOW/HIGH_TIME=0.200/0.400 s`、`STEPCOMPRESS_FLUSH_TIME=0.050`。 [V] — [Code Overview](https://www.klipper3d.org/Code_Overview.html)、[toolhead.py](https://github.com/Klipper3d/klipper/blob/master/klippy/toolhead.py)、[motion_queuing.py](https://github.com/Klipper3d/klipper/blob/master/klippy/extras/motion_queuing.py)
- MCU 端 `stepper_event()` 由硬體計時器中斷在排程時刻觸發，翻轉 STEP 腳後重新排程下一次；有「edge／avr／full」三種實作，full 版會保證 `step_pulse_ticks`（最小脈寬）並在下一步過近時推遲；若 `timer_is_before` 偵測到落後會 `shutdown("Stepper too far in past")`。 [V] — [stepper.c](https://github.com/Klipper3d/klipper/blob/master/src/stepper.c)
- 時脈同步：MCU 有 32-bit 硬體時鐘計數器，host 擴成 64-bit；`clocksync.py` 以**線性回歸**（`DECAY=1/30` 的指數加權）估 MCU 頻率與 host 時間的對應，並追蹤最小 RTT（`min_half_rtt`，隨時間緩慢老化 `RTT_AGE`）與預測方差；`TRANSMIT_EXTRA=1 ms`。次級 MCU 的頻率「定期更新以反映量測到的漂移」。 [V] — [clocksync.py](https://github.com/Klipper3d/klipper/blob/master/klippy/clocksync.py)、[Code Overview](https://www.klipper3d.org/Code_Overview.html)
- MCU 步進率上限（官方 benchmark，3 顆 stepper 同時，單位 steps/s 總和）：RP2040 2571K、RP2350 2663K、STM32F446 2634K、STM32G431 2452K、STM32F103 818K、16 MHz AVR 99K；官方註明這是極限而非日常可用值（還要做通訊、溫度、限位）。RP2040 的 ticks 相對於 12 MHz 排程計時器（非 200 MHz 核心）。 [V] — [Klipper Features（Step Benchmarks 表）](https://www.klipper3d.org/Features.html)、[Benchmarks](https://www.klipper3d.org/Benchmarks.html)
- **CAN 實際載什麼**：Klipper 支援 stm32／SAME5x／rp2040 晶片的 CAN；每顆裝置有以晶片 ID 衍生的 `canbus_uuid`，在 `[mcu name]` 以 `canbus_uuid:` 設定，「就像 serial 的 MCU 一樣」；建議 1 Mbit/s、`txqueuelen 128`；「到 bridge MCU 與整條 CAN 上所有裝置的可用頻寬實際上受 CAN 頻率限制」；USB-to-CAN bridge 模式讓一顆 MCU 同時是 USB-CAN 轉接器與 Klipper 節點。文件**未**描述 CAN 載「即時脈衝」。 [V] — [Klipper CANBUS](https://www.klipper3d.org/CANBUS.html)
- 論壇上 Klipper 作者回覆：對「S57B v2 閉環步進板」，理論上可在板子上經 CAN 跑 Klipper（會像任何 multi-mcu），「但 Klipper 目前不支援該步進驅動器，也不支援閉環馬達控制」（2021）。 [V] — [Klipper Discourse #280](https://klipper.discourse.group/t/280)（作者 koconnor，2021-05-19）
- 協定框架：Klipper 訊息為「長度 1B + 序號 1B + 內容 + CRC 2B + 同步位元組 0x7e」，host 可有多個未確認訊息在飛，逾時／重傳／NAK 機制內建。 [V] — [Klipper Protocol](https://www.klipper3d.org/Protocol.html)（由 raw docs 讀取；`Protocol.md` L163、L332 附近）

### Inferences
- **[Inf] 對「用 CAN 控制步進」前提的更正**：(1) Klipper 的 CAN 載的是**排程指令**（壓縮後的 `queue_step`，提前 ≥100 ms），不是即時 STEP；(2) 主軸 stepper 通常接在主板 MCU（USB／UART），CAN 多用於 toolboard（擠出機馬達、熱端）——但這是用法慣例，**非協定限制**，任何 CAN 節點上的 stepper 都同樣走 `queue_step`；(3) CAN 的「時序保證」= 預排程緩衝 + clocksync 回歸，而非匯流排優先權；(4) 因此 CAN 延遲／抖動只要小於緩衝（≥100 ms），**對步進時序零影響**——這正是它與本專案「500 Hz F5 每幀都靠匯流排即時送達」的根本差異（見 `rate_and_mcu.md` Q4）。
- **[Inf] 步進時序的實際抖動來源**：MCU 計時器解析度（RP2040 排程 12 MHz = 83 ns）+ 中斷延遲（µs 級）+ 其他中斷搶占；官方「25 µs 或更好」是上界保證，不是典型值。對 17.6 µs 的脈衝間隔（Tilt 800°/s、32 細分），±1 µs 的抖動 ≈ ±6% 單步相對誤差，但驅動器位置環（10 kHz，周期 100 µs）內有 ~6 個脈衝被平均。
- **[Inf] 兩軸負載極輕**：兩軸最大合計 ~100–170 kpps，約為 RP2040 3-stepper 極限（2571 kpps）的 4–7%。

### Gaps
- Klipper CAN 傳輸層（`canbus` 的 ID 仲裁、是否保證 `queue_step` 的 CAN 優先權）本次未讀 `src/generic/canbus.c` 與 `CANBUS_Troubleshooting`，故不能斷言其優先權設計。
- `clocksync.py` 的實測同步誤差（µs 量級）官方文件未給數字；上述僅為演算法描述。

---

## Q2. 為何平順：連續脈衝串、TMC 內插、stealthChop/spreadCycle、input shaping；典型加速度與速度

### Takeaway
平順來自三層疊加：(1) **指令層連續性**——驅動器看到的速度由每個脈衝間隔決定，更新率 = 步進率（kHz～數百 kHz），不存在 500 Hz 的零階保持階梯；(2) **驅動器層內插與電流波形**——TMC 把任意步進率內插成 256 微步，用 stealthChop（電壓模式、極靜）／spreadCycle（高動態）；(3) **機構層共振補償**——input shaping 以 open-loop 脈衝卷積取消自身共振，讓加速度可以拉高而不拖出振鈴。Klipper 的 planner 本身只有恆加速度（無 jerk 限制），所以它「靠 input shaping 而非靠平滑 planner」換高加速度；本專案的 7 次多項式 planner 走的是另一條路。

### Cited Findings
- Klipper 官方定位：精確步進時刻「比 Bresenham 更安靜、更穩定」；老 8-bit MCU 可達 175K steps/s，新 MCU 數 M steps/s。 [V] — [Klipper Features](https://www.klipper3d.org/Features.html)
- Klipper 運動學：「恆加速度方案」，公式 `velocity(t) = start_velocity + accel·t`；以 trapezoid generator 建模（加速→巡航→減速）；look-ahead 只決定轉角處的接合速度；**文件未提 jerk 限制**。 [V] — [Klipper Kinematics](https://www.klipper3d.org/Kinematics.html)
- Input shaping：「是一種開環控制技術，產生一個會抵消自身振動的命令訊號」；shaper 持續時間與容忍度——ZV 0.5/f、MZV 0.75/f（±4% 頻率誤差容忍 5% 殘振）、ZVD 1/f（±15%）、EI 1/f（±20%）、2HUMP_EI 1.5/f（−40%～+45%）、3HUMP_EI 2/f（−50%～+60%）；持續時間越長平滑（圓角）越多，順序 ZV < MZV < ZVD ≈ EI < 2HUMP_EI < 3HUMP_EI。 [V] — [Klipper Resonance Compensation](https://www.klipper3d.org/Resonance_Compensation.html)
- 典型加速度／速度（官方調校流程）：用 `TUNING_TOWER COMMAND=SET_VELOCITY_LIMIT PARAMETER=ACCEL START=1500 STEP_DELTA=500 STEP_HEIGHT=5` 從 1500 mm/s² 每 5 mm 加 500 掃到 7000 mm/s²；共振測試件外牆速度約 80–100 mm/s；範例中加速度 3500 mm/s² 開始出現過度圓角，故選 `max_accel=3000`。 [V] — [Klipper Resonance Compensation](https://www.klipper3d.org/Resonance_Compensation.html)
- 量測：內建支援 ADXL345、MPU-9250 系、LIS2DW、LIS3DH 加速度計；ADXL345 走 SPI（可接 Pi 或 Pico）；`[resonance_tester]` 預設 `accel_per_hz: 75`；`SHAPER_CALIBRATE`／`calibrate_shaper.py` 輸出各 shaper 的建議頻率、殘餘振動與平滑度，可設 `--max_smoothing`。 [V] — [Klipper Measuring Resonances](https://www.klipper3d.org/Measuring_Resonances.html)
- **input shaper 只作用於 toolhead 運動學的 stepper**：`input_shaper.py` 迴圈 `kin.get_steppers()`；`kinematics: none` 的 `get_steppers()` 回傳 `[]`；`manual_stepper` 不在其中。 [V] — [input_shaper.py](https://github.com/Klipper3d/klipper/blob/master/klippy/extras/input_shaper.py)、[kinematics/none.py](https://github.com/Klipper3d/klipper/blob/master/klippy/kinematics/none.py)
- TMC2209：MicroPlyer 內插單元可把任意輸入步進率平滑成 256 微步／整步。 [V-snip] — [BTT TMC2209 頁（轉述資料表）](https://global.bttwiki.com/TMC2209.html)
- Klipper 預設 `step_pulse_duration`：TMC 驅動（UART/SPI 模式）100 ns，其餘 2 µs。 [V] — [Klipper Config Reference](https://www.klipper3d.org/Config_Reference.html)
- Marlin 的對應演進：2.1.2 引入 ZV input shaping（在 stepper ISR 層以「錄製並延遲重播 pulse_phase_isr 呼叫」實作）；後續 **Fixed-Time Motion** 在 planner 與 stepper ISR 之間插入「固定時間間隔的 stepper events buffer」，由 idle loop 批次補滿、ISR 只把事件寫到腳位，需 32-bit 板與較多 RAM，文件只明講 ZV。 [V-snip／V] — [Marlin Input Shaping（搜尋摘要）](https://marlinfw.org/docs/features/input_shaping.html)、[Marlin Fixed Time Motion（已讀）](https://marlinfw.org/docs/features/ft_motion.html)
- FluidNC（ESP32）：有 RMT／I2S（I2SO_STATIC／STREAM）／TIMED 等 stepping engine，RMT「中斷負載極小」；步進脈寬預設 4 µs；社群回報 RMT 6 軸不漏步，總步進頻率可到約 200 kHz。 [V-snip] — [FluidNC Motor Setup（wiki 鏡像）](https://github-wiki-see.page/m/Longus/FluidNC/wiki/FluidNC-Motor-Setup)、[LinuxCNC 論壇 ESP32 步進產生串](https://www.forum.linuxcnc.org/18-computer/51816-esp32-s2-s3-linuxcnc-controller-6-axis-hardware-step-gen-usb-plug-and-play?start=80)
- 本機 planner 的頻譜內容（命令本身 10–40 Hz 速度能量佔峰速比）：梯形 0.88%、modified sine 0.30%、S(tj=T/4) 0.25%、**7 次 0.036%**。 [V-local（本機計算筆記）] — [motion_profiles.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/research_notes/SERVO42D 噪音與無限旋轉研究/motion_profiles.md)
- 本機實測：Pan 5 rpm 定速，SR_vFOC 速度標準差 1.145 RPM（22.8%）→ SR_CLOSE 0.275／0.132 RPM（5.4%／2.6%），即「SR_vFOC→SR_CLOSE 速度漣波降 76–88%」；結論「驅動模式是主因，不是命令率」。現行 500 Hz F5 速度前饋 + ≥30 ms 前置：10–40 Hz 頓挫約 2%（Pan）／3–5%（Tilt），「接近驅動器自身等速漣波底線」。 [V-local] — [gimbal-low-speed-jitter-investigation.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-low-speed-jitter-investigation.md)、[gimbal-motion-control-design.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-motion-control-design.md)、[rate_and_mcu.md Q1](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/research_notes/SERVO42D 噪音與無限旋轉研究/rate_and_mcu.md)
- 「Pressure advance」只對擠出機（等於不相關）。 [V] — [Config Reference [extruder] `pressure_advance`](https://www.klipper3d.org/Config_Reference.html)

### Inferences
- **[Inf] 第一性原理**：驅動器位置環／速度環的有效輸入頻寬 f_b 以內的命令內容才會被追蹤。F5 串流把軌跡取樣成 500 Hz 的 (target, speed) 幀，驅動器內部再把它做成「受限速度外插」，殘餘是 500 Hz 倍頻的階梯 + 整數 rpm 量化 + 幀間隔不規律。脈衝串則是把位置參考的更新率提升到 = 脈衝率（本機 ~10–110 kpps，比 500 Hz 高 20–200 倍），**指令層的 ZOH 階梯在可聞頻段消失**。但若殘餘噪音的主因是驅動器自身（cogging、PWM、編碼器 14-bit 量化 0.022°/count、保持電流），脈衝模式**不會**改善；這正是 Q7 要驗證的假說。
- **[Inf] 「SR_vFOC→SR_CLOSE 降 76–88%」意味什麼**：現有最大的單一改善來自驅動器**閉環演算法**而非命令路徑；因此脈衝實驗應優先用 **CR_CLOSE（與 SR_CLOSE 同一閉環核心的脈衝版）** 作對照，CR_vFOC 僅作次要比較；把「模式」與「命令路徑」兩個變因分開（CR_CLOSE vs SR_CLOSE 才是乾淨的 A/B）。
- **[Inf] input shaping 對雲台的適用性低**：(1) Klipper 的 shaper 不會套到 `manual_stepper`；(2) 本專案 planner 已是 jerk 有限的 7 次多項式（10–40 Hz 能量 0.036% vs 梯形 0.88%）——等價於「寬頻低通式」整形，只是不針對單一共振頻率；(3) 若雲台結構在某頻率（如 Tilt 的負載）確有可量測共振，可用 `ADXL345/LIS2DW` 量測並對**自己的規劃輸出**做 ZV/MZV 卷積，不需要 Klipper。這是獨立議題（Klipper 只提供量測工具與演算法，可借 `calibrate_shaper.py` 離線分析）。
- **[Inf] 雲台加速度數量級**：本專案 Tilt 峰速 800°/s、T_ref 0.5 s 級的行程，角加速度可達 10³–10⁴ °/s²（見 `motion_profiles.md` 的峰值表），與 Klipper 常用的 mm/s² 級 **不可直接比較**（單位／負載慣量不同）；Klipper 數字（1500–7000 mm/s² 調校範圍）只說明「高加速度 + 共振補償」這條路徑的規模，不是本專案的目標值。（Voron 等高階機常見 10k–20k mm/s² 為記憶，**未引用來源**。）

### Gaps
- 未取得 RepRapFirmware（Duet）input shaping／步進產生器的一手文件；Klipper 討論串有人轉述「servo 在 RRF 上較好」（見 Q3），為二手傳聞，不納入結論。
- TMC2209 資料表原文（MicroPlyer 對步進頻率穩定度的要求、stealthChop 速度範圍）本次 WebFetch 逾時，只有經銷商轉述；SERVO42D 不用 TMC，影響有限。
- 無 SERVO42D 在脈衝模式下的聲學量測（既有筆記亦無）；「脈衝比 F5 安靜」目前純屬假說。

---

## Q3. SERVO42D 能否吃 STEP/DIR：模式、腳位、最大頻率、脈寬、細分↔角度、CAN 讀回、他人先例

### Takeaway
手冊明確支援脈衝介面（光耦隔離、共陽、160 kHz 上限、16 細分 3200 脈衝/圈）與 CR_OPEN/CR_CLOSE/CR_vFOC 三種閉環模式；STEP/DIR/EN 與 CAN 位於板子不同端子排，可同時接線。**CR 模式下 CAN 讀回是否照常、最小脈寬、以及脈衝模式有無內建加減速平滑，手冊均未明載**，必須台架實測。外界對 SERVO42C/57D 走 STEP/DIR 搭 Klipper 有零星成功回報，沒有 42D 的系統性報告。

### Cited Findings
- 規格：MCU N32L403、MT6816 14-bit 磁編碼器、12–24 V、工作電流 0–3000 mA、力矩環 20 kHz／速度環 10 kHz／位置環 10 kHz、最大 3000+ RPM、細分 1–256 任意值、**脈衝輸入 3.3–24 V（共陽）、最大脈衝頻率 160 kHz**、內建 256 細分內插（「超靜音、超低振動」）、支援 S 曲線式加減速（「curved acceleration and deceleration」）。 [V] — [MKS SERVO42D/57D CAN Manual V1.0.9（§1.2、規格表）](https://raw.githubusercontent.com/makerbase-motor/MKS-SERVO42D-57D/master/User%20Manual/V1.0.9/MKS%20SERVO42%2657D_CAN%20User%20Manual%20V1.0.9.pdf)、[02-specs-and-modes.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/02-specs-and-modes.md)
- 六種工作模式：`0x00 CR_OPEN`（400 rpm）、`0x01 CR_CLOSE`（1500 rpm、固定電流 Ma）、`0x02 CR_vFOC`（3000 rpm、自適應電流，**預設**）、`0x03 SR_OPEN`、`0x04 SR_CLOSE`、`0x05 SR_vFOC`；「0xF1–0xFF 等匯流排控制指令只在 SR_* 有效」；`0xF1` 在 CR 模式「只能查校準狀態」；`0xF3` 使能在匯流排模式取代 EN 腳，`0x85`（EN 腳準位，0=低有效預設／1=高有效／2=Hold 永遠使能）與 `0x86`（方向）只作用於脈衝介面；限位功能在脈衝模式無效。 [V] — [02-specs-and-modes.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/02-specs-and-modes.md)、[04-config-commands.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/04-config-commands.md)、[06-bus-control.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/06-bus-control.md)、[08-homing-zeroing.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/08-homing-zeroing.md)
- 實體端子（SERVO42D_CAN 板，手冊 p.10 圖）：**右排**綠色端子 `V+(12–24V) / GND / COM(common anode) / EN / STP / DIR`；**左排** `EVCC / EGND / IN_1 / CAN H / CAN L` + CAN 120 Ω 跳線。→ 脈衝端子與 CAN 端子分屬兩排，可同時接線。 [V] — [CAN Manual V1.0.9 p.10](https://raw.githubusercontent.com/makerbase-motor/MKS-SERVO42D-57D/master/User%20Manual/V1.0.9/MKS%20SERVO42%2657D_CAN%20User%20Manual%20V1.0.9.pdf)
- 脈衝接線（手冊 p.17 圖）：COM 接控制器的「正端」，STP／DIR／EN 各經電阻接光耦 LED 陰極，控制器以 NPN／開集極**下拉**；「若 STP/DIR/EN 高準位為 3.3 V，COM 須接 3.3 V；若為 5.0 V 則 COM 接 5.0 V」。圖中**沒有**信號地連線（光耦隔離）。 [V] — [CAN Manual V1.0.9 p.17](https://raw.githubusercontent.com/makerbase-motor/MKS-SERVO42D-57D/master/User%20Manual/V1.0.9/MKS%20SERVO42%2657D_CAN%20User%20Manual%20V1.0.9.pdf)
- 單位換算：1 圈 = 16384 編碼器計數（0x4000）；「16 細分下 3200 脈衝/圈（0xC80）」→ 每脈衝 = 1.8°/細分 的馬達軸角；螢幕顯示 `0.0°`（軸角）、`0.00err`（角度誤差）、`0clk`（已收脈衝數）；CAN 讀指令 `0x33`＝「讀取已接收的脈衝數」（int32）。 [V] — [01-protocol.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/01-protocol.md)、[03-read-commands.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/03-read-commands.md)、[CAN Manual V1.0.9 §1.6](https://raw.githubusercontent.com/makerbase-motor/MKS-SERVO42D-57D/master/User%20Manual/V1.0.9/MKS%20SERVO42%2657D_CAN%20User%20Manual%20V1.0.9.pdf)
- 手冊特徵：「馬達角度資訊即時更新（馬達使能或失能時皆然）」；編碼器多圈累積由 MCU 韌體軟體追蹤、斷電丟失；`0x31` 受 `0x92` 零點影響、`0x35` 不受；`0x39` 角度誤差單位 51200 = 360°；`0x01` 可設任一唯讀參數（如 0x31）週期自動回報；`0x00` 可讀回任一寫入型設定（如 0x82）。 [V] — [03-read-commands.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/03-read-commands.md)、[CAN Manual V1.0.9 §1.2](https://raw.githubusercontent.com/makerbase-motor/MKS-SERVO42D-57D/master/User%20Manual/V1.0.9/MKS%20SERVO42%2657D_CAN%20User%20Manual%20V1.0.9.pdf)
- 保護：`0x9D` 位置超差保護（誤差超過門檻持續一段時間 → 「馬達解鎖、軸釋放」，28000 = 360°，預設關閉）；`0x88` 過流保護；`0x98` 心跳保護。 [V] — [09-protection.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/09-protection.md)
- **最小脈寬官方未答**：MKS 官方 repo issue #25「What is the required pulse timing for SERVO57D…?」（2025-04-12，open，無回覆）。 [V] — [makerbase-motor/MKS-SERVO42D-57D issue #25](https://github.com/makerbase-motor/MKS-SERVO42D-57D/issues/25)
- 他人用 STEP/DIR 驅動 MKS 閉環板搭 Klipper：(a) Klipper 論壇 2022-12-27 使用者 gert.halberg：「MKS S42C 做 CoreXY 的 X、Y，在 Klipper 裡定義成 A4988，從 BTT GTR 主板取 step/dir，完全正常」；(b) 2026-01-25 MKS repo issue #30 使用者「把 Servo57D 以 Step/Dir/En 接上，可以運作」（正在嘗試經 RS485 配 Klipper，未成）；(c) 2021 年 jlm 的 S57B 因 DIR/STEP/ENABLE 設計「燒了一塊 SKR-pro」，改找帶光耦的 BTT-S57V2。 [V] — [Klipper Discourse #3737](https://klipper.discourse.group/t/klipper-with-closed-loop-steppers/3737)、[MKS issue #30](https://github.com/makerbase-motor/MKS-SERVO42D-57D/issues/30)、[Klipper Discourse #280](https://klipper.discourse.group/t/280)
- 同串的風險性轉述：x_jaydn（2024-07-18）「有人告訴我，以 Klipper 現在的狀態，servo 不太可靠，因為 Klipper 的時鐘實作與缺乏 MCU 間時鐘同步……不如跑在 RepRap firmware」。 [V-snip（轉述的轉述，無技術細節）] — [Klipper Discourse #3737](https://klipper.discourse.group/t/klipper-with-closed-loop-steppers/3737)
- Klipper 作者 2022：兩種哲學——(1) Mechaduino 式（Klipper 韌體跑在步進 MCU 上，自己做 PID，「僅粗略開發、不適合日常使用」）、(2) STEP/DIR 式（驅動板跑自己的韌體，Klipper 與其互不相知，僅提供 STEP/DIR）。作者本人對 Mechaduino 閉環：「簡單 PID 電流閉環可能不好用」。 [V] — [Klipper Discourse #3737（Sineos 摘述）](https://klipper.discourse.group/t/klipper-with-closed-loop-steppers/3737)、[Mechaduino experiment #1685（koconnor）](https://klipper.discourse.group/t/1685)
- 本機工程既有結論（二手）：MKS 的 RS485 手冊（V1.0.4）曾寫「CR_CLOSE 比 CR_vFOC 更適合 3D 列印」；社群 issue #16 回報 SR_vFOC／CR_vFOC 低 RPM cogging、改 Closed 可緩解。 [V-local（引用其他來源，本次未重驗原 PDF）] — [drive_noise_mechanisms.md Q1](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/research_notes/SERVO42D 噪音與無限旋轉研究/drive_noise_mechanisms.md)
- 兄弟專案 stewart-platform **不使用 step/dir**：六顆 SERVO42D 走 CAN F5 位置模式，ESP32 + TWAI，400 Hz 內插；其 `docs/reference/liam-clark-stewart-2018/firmware/` 是 2018 年外部 STM32 step/dir 參考專案（`Mot_N_Step_Pin`／`Mot_N_Dir_Pin`），非本機現役路徑。 [V-local] — [S/CLAUDE.md](/Users/chenliangyu/project/max-physical-lab/stewart-platform/CLAUDE.md)、`/Users/chenliangyu/project/max-physical-lab/stewart-platform/docs/reference/liam-clark-stewart-2018/firmware/main.h`

### Inferences
- **[Inf] 脈衝→角度映射**：CR 模式下每脈衝 = 馬達軸 1.8°/M（M=細分），與模式（CLOSE／vFOC）無關（手冊只給 16 細分=3200 的例子；其他 M 的線性外推為推論）。平台角度 = 1.8°/(M × 減速比)：Pan（6:1）0.3°/M、Tilt（4:1）0.45°/M。**驅動器內部閉環的編碼器解析 0.022°/count（馬達軸）= Pan 0.0037°／Tilt 0.0055°（平台）**，所以細分 M 越過 ~64 沒有實質解析度收益（見 Q4 表），反而吃頻寬上限。
- **[Inf] 絕對位置**：脈衝是增量命令，Klipper 的位置是「它自己數的步數」；真值要靠驅動器編碼器的 `0x31/0x35`。因為驅動器本身閉環（CLOSE/vFOC 不丟步），命令步數與實際位置的差只來自跟隨誤差（`0x39`）與保護觸發（解鎖後會漂）。→ 不需要「Klipper 位置估計」成為真值，只需定期以 `0x35` 對帳並以 `SET_POSITION`（manual_stepper）或自家 host 補償。
- **[Inf] CAN 讀回在 CR 模式**：手冊把「限制於 SR」只明列在運動／匯流排指令（0xF1–0xFF、0xF4–0xF6、0xFD–0xFE），並說 0xF1 在 CR 只可查校準；讀取指令（0x30–0x3x、0x39）與設定指令（0x82/0x84…）**沒有**被明文排除，且「角度資訊即時更新」「0x33 讀已收脈衝數」「OLED 在 CR 顯示 clk/err」都暗示驅動器 MCU 在 CR 模式仍維護這些量。**傾向「可用」，但屬推論，是 Step 0 的核心驗證項**。
- **[Inf] 風險：脈衝模式可能有第二套平滑**：手冊稱「支援 S 曲線加減速」，但 CR 模式下脈衝頻率本身即決定速度，若驅動器對脈衝串再加內部平滑（低通／限加速度），會造成輸入與實際位置有固定延遲，且與 host 側已整形的軌跡**雙重平滑**。需用 `0x39` 誤差與步階響應量測延遲。
- **[Inf] 最小脈寬**：160 kHz 上限 ⇒ 週期 6.25 µs，高／低各 ≤ ~3 µs；故光耦／輸入級在 3 µs 級脈寬必然可用。本專案最高 ~57–114 kpps（週期 9–17 µs），可選 4–5 µs 脈寬（Klipper `step_pulse_duration: 0.000004`）。仍需示波器確認光耦輸出邊緣。
- **[Inf] 極性**：共陽光耦 + 3.3 V 控制器 ⇒ GPIO 低 = LED 亮 = 有效；閒置必須為高 ⇒ Klipper 設定用反向腳位（`step_pin: !gpioN`、`enable_pin: !gpioN`；方向腳依實測定正負）。RP2040 腳位直驅光耦 LED 是否超 4–8 mA 取決於板內限流電阻（手冊未給），必要時加緩衝（開集極閘）。

### Gaps
- CR 模式下 0x30/0x31/0x32/0x35/0x39/0x33/0x01 的行為；0x82 在 CR 模式能否經 CAN 切回 SR（若不能，需用 OLED 按鍵切回，手冊有 Mode 選項）。
- 最小脈寬、STEP 有效邊緣（升／降）、DIR 建立／保持時間——官方無數據；唯一路徑是示波器 + 掃描式實測。
- 42D（非 57D/42C）在 Klipper 下的實際使用回報：未找到。
- CR 模式有無內部加減速平滑、跟隨誤差的位置環頻寬：未知。

---

## Q4. 需求脈衝率 vs 驅動器 160 kHz 上限

### Takeaway
以 Pan 6:1、Tilt 4:1、200 步/圈換算，Tilt 800°/s 在 64 細分需 113.8 kpps（上限的 71%），128 細分即超過；Pan 175°/s 在 64 細分只需 37.3 kpps。建議 **M=32（Tilt 峰值 56.9 kpps、脈衝間隔 17.6 µs）或 M=64（8.8 µs）**，並保持 MPlyer（內部 256 內插）。

### Cited Findings
- 上限與換算常數來源：最大脈衝頻率 160 kHz；16 細分 = 3200 脈衝/圈；Pan 減速比 6:1、Tilt 4:1（15:60 皮帶，馬達 4 圈 = 平台 1 圈）。 [V] — [CAN Manual V1.0.9](https://raw.githubusercontent.com/makerbase-motor/MKS-SERVO42D-57D/master/User%20Manual/V1.0.9/MKS%20SERVO42%2657D_CAN%20User%20Manual%20V1.0.9.pdf)、[gimbal-motion-control-design.md（Pan 6:1、Tilt 15:60）](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-motion-control-design.md)
- 速度參數上限：CR_CLOSE 1500 rpm、CR_vFOC 3000 rpm。 [V] — [02-specs-and-modes.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/02-specs-and-modes.md)
- 專案速度上限：Pan／Tilt 速度上限不得超過 960°/s（程序設定）；Tilt 峰值約 800°/s、Pan 目前約 175°/s（任務敘述）。 [V-local] — [gimbal-motion-control-design.md L144](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-motion-control-design.md)

### Inferences
- **[Derived] 脈衝率表**（pps = 平台°/s × 減速比 / 360 × 200 × M；千脈衝/秒）：

| 軸／平台速度 | 馬達 rpm | M=16 | M=32 | M=64 | M=128 | M=256 |
|---|---|---|---|---|---|---|
| Pan 175°/s | 175 | 9.3 k | 18.7 k | 37.3 k | 74.7 k | 149.3 k |
| Pan 360°/s | 360 | 19.2 k | 38.4 k | 76.8 k | 153.6 k | 307 k ✗ |
| Pan 720°/s | 720 | 38.4 k | 76.8 k | 153.6 k | 307 k ✗ | — |
| Tilt 800°/s | 533 | 28.4 k | 56.9 k | 113.8 k | 227.6 k ✗ | 455 k ✗ |
| Tilt 1000°/s | 667 | 35.6 k | 71.1 k | 142.2 k | 284 k ✗ | — |

- **[Derived] 160 kHz 限制下的最大平台速度**：Pan（6:1）M=16/32/64/128/256 → 3000/1500/750/375/187.5°/s；Tilt（4:1）→ 4500/2250/1125/562.5/281°/s。CR_CLOSE 的 1500 rpm 上限 → Pan 1500°/s、Tilt 2250°/s（均不是瓶頸）。
- **[Derived] 每脈衝平台角度**：Pan 0.01875°（M16）、0.0094°（M32）、0.0047°（M64）、0.0023°（M128）；Tilt 0.0281°、0.0141°、0.0070°、0.0035°。編碼器 1 count：Pan 0.0037°、Tilt 0.0055°。
- **[Derived] Tilt 800°/s 時的脈衝間隔**：M16 35.2 µs、M32 17.6 µs、M64 8.8 µs。
- **[Inf] 選擇 M**：M=32 在 Pan 上每脈衝 0.0094°（約 2.6 個編碼器 count），低速（例如 Pan 1°/s ≈ 107 pps，9.4 ms/脈衝）會有可見的離散階梯，但驅動器 10 kHz 位置環與 MPlyer 會把它平滑；M=64 讓低速更細、高速餘裕仍有 29%（Tilt 800°/s）。**初始值建議 M=64（Pan 的 0.0047° 接近編碼器解析）**，若 Tilt 要超過 ~1000°/s 再降到 32。
- **[Inf] 負載**：Klipper 對 RP2040 的 benchmark 為 3 軸 2571 kpps，本機兩軸 ≤ ~150 kpps，MCU 餘裕 > 15 倍。

### Gaps
- 驅動器實際在 160 kHz 附近是否掉脈衝（光耦邊緣、輸入濾波）未驗；官方宣稱值、無實測。
- 速度參數在 CR 模式的 `actual_RPM = speed × 16 / subdivision` 換算是否適用不明（那是 SR 模式的 speed 欄位語意）；CR 模式速度完全由脈衝率決定。

---

## Q5. 複製選項：A（Klipper + 小 MCU）、B（自寫 MCU）、C（混合）、D（LinuxCNC/Machinekit 等），含零件與成本

### Takeaway
A 最快證實假說，且 `kinematics: none + manual_stepper`、或 `extra axes` 能涵蓋兩軸預排程運動；但 Klipper 的 trapezoid-only、不可撤回的預排程緩衝、無 jerk 限制，使它不適合直接當 tracking／7 次軌跡的產品路徑。B（RP2040 + Klipper 式 `(interval,count,add)` 佇列，host 仍是本專案 Python）保留所有現有 planner 與 latest-wins 語意，是長期產品方案；C（保留 CAN 做讀回與設定）是兩者共同前提；D 較重且對本題無額外賣點。

### Cited Findings
**Klipper 對非印表機運動的支援邊界**
- `kinematics` 可選：cartesian、corexy、corexz、hybrid_corexy/corexz、generic_cartesian、rotary_delta、delta、deltesian、polar、winch、**none**；`none`「可用於控制非典型 3D 印表機設備或除錯」，但仍須定義 `max_velocity`、`max_accel`（值不使用）。 [V] — [Klipper Config Reference](https://www.klipper3d.org/Config_Reference.html)
- `[stepper]` 的 `gear_ratio`（如 `6:1`）存在時，`rotation_distance` 代表**末級齒輪一整圈**的行進量；`full_steps_per_rotation` 預設 200；`microsteps` 必填。 [V] — [Klipper Config Reference](https://www.klipper3d.org/Config_Reference.html)
- `[manual_stepper]` 可獨立於 toolhead 運動學運行：`MANUAL_STEPPER STEPPER=… MOVE=<pos> SPEED= ACCEL= [SYNC=0]`；ACCEL=0 即無加減速；`SYNC=0` 讓後續 G-code 與其並行；另可用 `GCODE_AXIS=R` 註冊成 `G1` 的額外軸（與 XYZ 同步，有 `LIMIT_VELOCITY/LIMIT_ACCEL/INSTANTANEOUS_CORNER_VELOCITY`，預設角點速度 1 mm/s）。 [V] — [Klipper G-Codes（MANUAL_STEPPER）](https://www.klipper3d.org/G-Codes.html)
- 原始碼：`manual_stepper._submit_move` 以 `calc_move_time(dist, speed, accel)` 得 `accel_t/cruise_t`，呼叫 `trapq_append(..., start_v=0, cruise_v, accel)`——**每一個 MOVE 是 起訖速度為 0 的 trapezoid**；額外軸模式則走 toolhead look-ahead 的 `process_move`。 [V] — [manual_stepper.py](https://github.com/Klipper3d/klipper/blob/master/klippy/extras/manual_stepper.py)
- 社群：6 軸擴充 fork（gear2nd-droid）維護者承認「核心 klippy 連鎖影響很大，PR 難過」；他人指出 look-ahead 把旋轉軸當直角軸算 `move_d`／接合角，缺乏角速度/角加速度獨立限制。 [V] — [Klipper Discourse #4099](https://klipper.discourse.group/t/4099)
- 論壇討論「Klipper 用於一般機器人」：「無法對即時事件反應、或彈性修改／跳過／刪除已規劃的 move」的批評見於搜尋摘要，原串未能直接取得（#1371 僅有 `kinematics:none` + 純 `manual_stepper` 會因 `stepper_z position_max` 設定缺失報錯的提問）。 [V-snip] — [Klipper Discourse #1371](https://klipper.discourse.group/t/1371)
- 在 Pi 上把 Klipper 跑成 Linux process MCU（`klipper-mcu.service`）可直接用 Pi 的 GPIO，但官方 benchmark 對 Linux(RPi3) 註明「**很難取得穩定結果**」，3-stepper ticks=380 比 RP2040（14）差一個數量級；社群說法「不建議用 Pi 驅動步進」。 [V／V-snip] — [Klipper RPi microcontroller](https://www.klipper3d.org/RPi_microcontroller.html)、[Benchmarks](https://www.klipper3d.org/Benchmarks.html)、搜尋摘要
- pigpio（DMA 波形）：「傳送的波形精確到 1 µs」，以 DMA 控制區塊執行，「與 OS 排程無關」，支援巢狀迴圈（`wave_chain`）、可查最大 pulses／control blocks／微秒數。 [V] — [pigpio Python 文件](https://abyz.me.uk/rpi/pigpio/python.html)
- LinuxCNC on Pi 4 + PREEMPT_RT：論壇回報 base thread jitter 約 25 µs（有負載測試下），「足夠慢速軟體步進」。 [V-snip（論壇軼事）] — [LinuxCNC 論壇 Raspberry Pi 4](https://www.forum.linuxcnc.org/18-computer/36879-raspberry-pi-4?start=80)
- 本機既有 Pi 端 F5 pacer：SCHED_FIFO 子程序、plan-ahead 20 ms、pacer 自報 p99 50 µs（量的是 `os.write` 完成時刻，不含 USB／匯流排）。 [V-local] — [rate_and_mcu.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/research_notes/SERVO42D 噪音與無限旋轉研究/rate_and_mcu.md)

### Inferences
**選項 A：Klipper（Lyra 上 klippy）+ Pico（USB）+ `kinematics: none` / `manual_stepper`** — [Inf]
- 零件：Raspberry Pi Pico（RP2040）或 Pico 2（RP2350），約 US$4–6（**價格為記憶估計，未查證**）；杜邦線；COM 取 Pico `3V3(OUT)`；如光耦輸入電流超過 GPIO 能力，加 2–3 個開集極緩衝（如 74LVC07 類，約 US$1）。Pico 的 USB 與既有 CANable 並存無衝突。
- 範例設定（**未在硬體驗證**；細節如 `step_pulse_duration` 是否被 `manual_stepper` 接受、方向極性需實測）：
```
[mcu pico]
serial: /dev/serial/by-id/usb-Klipper_rp2040_...
[printer]
kinematics: none
max_velocity: 1000
max_accel: 20000
[manual_stepper pan]
step_pin: !pico:gpio2
dir_pin: pico:gpio3
enable_pin: !pico:gpio4
microsteps: 64
full_steps_per_rotation: 200
rotation_distance: 360     # 度/末級一圈
gear_ratio: 6:1
step_pulse_duration: 0.000004
velocity: 100
accel: 2000
# tilt 同理，gear_ratio: 4:1，gpio5/6/7
```
- 從現有 Python API 控制：Klipper 提供 unix socket API（`klippy_uds`）與 Moonraker；可送 G-code（`MANUAL_STEPPER`／額外軸 `G1`）。**API 能力與延遲本次未查證**。
- 能做：預排程點到點與等速段（`MANUAL_STEPPER` trapezoid），額外軸讓兩軸同步（look-ahead 以 mm→度 當線性軸，junction 以角點速度限制）。
- 不能直接做：(1) 7 次多項式（只有恆加速度段；但 `trapq_append` 接受任意 `start_pos/start_v/accel`，可寫自訂 extras 以每 5–10 ms 一段的分段恆加速度逼近 7 次曲線，速度連續、位置取自多項式——**可行但需自寫 klippy extra，屬工程判斷**）；(2) tracking：已送進 MCU 的步進不可撤，最短反應延遲 ≈ `MIN_KIN_TIME`(0.1 s) 級，標準設定 0.2–0.4 s，除非改 `toolhead.py`／`motion_queuing.py` 常數（非官方支援）；(3) input shaping（`manual_stepper` 不吃）。
- 風險：Klipper 是 GPL-3.0（**授權條件本次未查證**），與本專案散佈方式需確認；klippy 為額外常駐服務（systemd）、與本專案 release 流程不整合。

**選項 B：自寫 MCU 韌體（本專案 host 不變）** — [Inf]
- B1（最保守）：直接用 **Klipper 的 MCU 韌體**（`src/rp2040` + `stepper.c`）當 step 引擎，host 端不用 klippy，改用本專案 Python 以 Klipper 協定（`Protocol.md`、`msgproto`）送 `config_stepper/queue_step`，步進壓縮可呼叫 klippy `chelper` 的 `stepcompress`（C 函式庫經 ctypes）。優點：MCU 端成熟、有 clocksync 範例；缺點：需移植協定客戶端與 clocksync（約 `clocksync.py` 231 行 + `serialqueue.c`），並維持 Klipper 版本相容；GPL。
- B2：自寫 RP2040（Pico SDK）：USB CDC 收「段」`(t_start_mcu, v0, a, duration)`，核心用 **PIO 狀態機** 以 DDS／相位累加產生脈衝（或 Klipper 式 `(interval,count,add)`），DIR 以計時器同步；host 以 `get_clock` 往返做簡化回歸（以 Klipper `clocksync.py` 為範本）。優點：完全契合 latest-wins 與短視野（5–50 ms 緩衝），可內建 watchdog（段耗盡即減速停止／拉 EN）；缺點：2–4 週開發 + 韌體部署流程（本專案 release 目前不支援）。
- B3：ESP32（RMT／MCPWM／GPTimer）：本人已有 Stewart 的 ESP32+TWAI 經驗與碼可複用，但 RMT 步進引擎本質是「預載脈衝序列」，需自行拼接段；STM32（TIM + DMA／ADC trigger 式 pulse train）亦可。兩軸對算力過剩，選擇看工具鏈而非晶片（同 `rate_and_mcu.md` 結論）。
- 估價：RP2040 板 ≈ US$4–6；ESP32 板 ≈ US$5–10；STM32 Blue Pill/G431 板 ≈ US$5–15（**均為記憶估計，未查證**）。開發工時才是主要成本。

**選項 C：混合（保留 CAN 做讀回／設定／診斷）** — [Inf]
- 端子分屬兩排（Q3），Lyra 的 CANable2 可持續送 `0x00/0x01/0x31/0x35/0x39/0x3E` 與 `0x82/0x9D/0x98` 設定（前提：CR 模式讀回可用，見 Q3 Gap）。CAN 負載會從 F5 的 ~500 Hz×2 幀降到僅有讀回輪詢（例如 `0x01` 自動回報 100 Hz），**同 ID 的 0x35 auto-return 與 F5 碰撞風險（`rate_and_mcu.md`）也隨之消失**——這是脈衝路徑的隱性收益。
- 缺點：CR 模式下 F7（急停）、F6 0 等 CAN 停止指令**無效**（只在 SR 有效，Q3），停機只能靠停止脈衝、拉 EN、或 GPIO17 馬達電源（見 Q6）。

**選項 D：LinuxCNC / Machinekit 等** — [Inf]
- LinuxCNC 可在 Pi 4 + PREEMPT_RT 以 `hal_gpio`/stepgen 軟體產生步進（base thread jitter 論壇回報 ~25 µs，約為 17.6 µs 脈衝間隔的同量級，不夠）；要硬體級需 Mesa/hostmot2 或 FPGA 卡（成本與複雜度遠高於 Pico）。HAL 可串流位置命令（每 servo-thread 週期一個 `position-cmd`），tracking 友善，但**沒有比 B 更便宜、也沒有比 A 更快**。僅在需要它的 CNC 生態時考慮。
- **「Pi 純軟體 GPIO」不要走 Klipper Linux MCU**（官方 benchmark 自述結果不穩）；若要「無 MCU 的 Pi 直驅」，較合理的是 **pigpio DMA wave**（µs 精度、與 OS 無關），可作為**極便宜的 A/B 對照實驗**（需先確認 pigpio 在 Lyra 的 OS 版本與 PWM 風扇 GPIO18／1-wire GPIO12／SPI 顯示的資源衝突，**未驗證**）；但它沒有 Klipper 的時戳佇列，只能預先建好波形鏈（適合固定軌跡，不適合 tracking）。
- FluidNC／Marlin／RRF：均為「韌體內 planner + 步進 ISR/RMT」整機方案；FluidNC 的 RMT 引擎、Marlin FT Motion 的固定時間事件緩衝在概念上等同「在 MCU 內做時戳佇列」，但軌跡規劃權在韌體（Grbl/Marlin planner，非 jerk-limited 7 次），要保留本專案 planner 與座標語意需大改；**不建議**。

### Gaps
- Klipper unix-socket／Moonraker API 對「高頻路徑注入」的實際能力與延遲：本次未查證。
- GPL-3.0 對本專案發佈的影響：未查證。
- B1 的 host 端 `stepcompress` 以 ctypes 獨立使用的可行性：未讀 `chelper` 介面。
- 各零件價格皆為記憶估計。

---

## Q6. 與現行管線的得失；整合衝擊；如何保住絕對位置真值與安全停止

### Takeaway
換成脈衝介面會**得到**：連續脈衝串（可聞頻段無命令階梯）、時序移出 Linux/GIL/USB/CAN 競爭、CAN 變成純讀回（消除 0x35 auto-return 與 F5 的同 ID 碰撞）。會**失去**：F5 的「絕對座標 + 驅動器端內建 S 曲線/受限速度」語意、CAN 側的 F7/F6 0 急停、驅動器端 F5 的 retarget 便利性，以及本專案已調好的 F5 速度前饋與 pacer 時序模型。多數 planner 邏輯可保留，但 adapter 層與安全層需重寫。

### Cited Findings
- 現行管線：Python 七次多項式 planner（`JerkLimitedAxisPlanner`，起訖 a、jerk 為 0）、協調多點路徑單一時間尺度 T_ref、tracking（只追最新目標、對雜訊死區濾波預測、目標失效時減速）、F5 速度前饋（目標=planner 位置+前置、速度=剛好抵達、acc=0）、pacer 子程序（SCHED_FIFO、plan-ahead 20 ms）、F5 signed 24-bit 座標、軟限位提早煞車、「軟體急停／正常減速停止／GPIO17 人工斷電是三種不同操作」。 [V-local] — [gimbal-motion-control-design.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-motion-control-design.md)、[infinite_pan.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/research_notes/SERVO42D 噪音與無限旋轉研究/infinite_pan.md)
- 現行 pacer 失效語意：父程序 socket EOF 或 SHUTDOWN 才結束；寫入失敗→逐軸 F6 0；已排幀 1 s 無 receipt 視為失敗。 [V-local] — [gimbal-motion-control-design.md L96](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-motion-control-design.md)
- 手冊停止／保護：匯流排運動指令與 F7 僅在 SR_* 有效；`0xF7` 不建議 >1000 rpm；保護觸發（`0x9D`／`0x88`）→ 馬達解鎖、軸釋放。 [V] — [06-bus-control.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/06-bus-control.md)、[09-protection.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/09-protection.md)
- `0x85` EN 腳準位可設 Hold（永遠使能）；脈衝模式使能由 EN 腳決定。 [V] — [04-config-commands.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/04-config-commands.md)
- Klipper MCU 在佇列耗盡時就停止步進；host 預排程至多 ~1 s（`BUFFER_TIME_HIGH`）；`shutdown` 狀態下停止出脈衝。 [V] — [toolhead.py](https://github.com/Klipper3d/klipper/blob/master/klippy/toolhead.py)、[stepper.c](https://github.com/Klipper3d/klipper/blob/master/src/stepper.c)

### Inferences
**得（[Inf]）**
1. 命令層平順度上限由「驅動器自己的閉環」決定，不再受 500 Hz 階梯、整數 rpm、GIL 停頓（現有 14–30 ms 洞）影響——**但前提是殘餘主要來自命令路徑**；若來自驅動器 cogging/PWM（`gimbal-low-speed-jitter` 的證據暗示模式是主因），收益有限。
2. 時序確定性：脈衝由 MCU 硬體計時器出，Pi 端停頓只要 < 緩衝就不影響。
3. CAN 負載與碰撞風險下降；可用 1 Mbit/s 以外的低風險設定。
4. 兩軸協調由「同一 MCU 時鐘」共同起始，免去兩軸 F5 幀的 1–3 ms 相位差。

**失（[Inf]）**
1. 驅動器端 F5 的 S 曲線與「受限速度外插」行為：改為純跟隨脈衝，**軌跡平順完全取決於 host 軌跡品質**（可接受，因 7 次 planner 本就做 jerk 限制，且 `curved acceleration` 是否在 CR 模式存在未知）。
2. CAN 急停（F7／F6 0）與 `0xF3` 使能：CR 模式無效。需新設硬體停止路徑。
3. F5「絕對座標」語意：脈衝是相對量，需以 host 計數 + `0x35` 對帳；`0x92` 零點只影響 0x31。
4. 本專案「前饋模型複製驅動器內部參考」的整套 F5 邏輯（`f5_feedforward.py`、pacer receipts、F5 可表示性檢查 24-bit）在脈衝路徑變成無用；軟限位邏輯保留，但座標映射換成「脈衝累計」。
5. 工具鏈：多一塊 MCU + 一套韌體 + 部署；Klipper 路線還多 klippy。

**整合衝擊（[Inf]）**
- **adapter 抽換點**：現有「Intent API + 軌跡器」保持不變，只替換 axis adapter（設計文件本就預留「只替換 adapter」）：adapter 輸出 `position(t)` 取樣 → 變成 (a) Klipper `trapq` 段（A）或 (b) 自家 MCU 的段（B）。
- **協調多軸路徑**：單一 T_ref 的兩軸路徑在 A 下可用 `GCODE_AXIS` 同步額外軸或兩個 `manual_stepper SYNC=0`；在 B 下天然同鐘。
- **tracking／latest-wins**：A 下延遲 ≥0.1–0.4 s（見 Q5），不適用高速追蹤；B 下取決於 MCU 緩衝（建議 20–50 ms）。
- **模式切換**：每顆驅動器在 SR（現役，F5 路徑）與 CR（脈衝路徑）之間切換需 `0x82`；42D 設定指令「寫入即持久」（文檔集無 SAVE），頻繁切換有 flash 磨耗疑慮，建議**固定模式**（CR_CLOSE）而非運行中切換，並保留一個「SR 診斷」開機程序（0x82 切回）。**若一台機器必須兩種路徑並存，需配置為「啟動時選定」。**
- **無限旋轉（本資料夾另一主題）**：脈衝路徑天然支援無限旋轉（脈衝累計不受 F5 signed 24-bit ±8,388,607 count = ±512 圈限制，但驅動器內部 `0x31` int48）——此為**推論**，是否有利於 Pan 無限旋轉需參考 `infinite_pan.md`。

**絕對位置真值與安全停止（[Inf] 設計建議）**
- 真值：`0x35`（不受 `0x92`）為「馬達軸累積角」唯一真相；host 持有 `pulse_count_cmd`（Klipper：步進計數器；B：MCU 回報的已出脈衝數）與 `0x33`（驅動器已收脈衝數）三方對帳：`|0x33 − host 已發| ≤ 緩衝內脈衝數`、`|0x31(0x35 換算角) − 脈衝換算角| ≤ 跟隨誤差門檻（0x39）`。任一超限 → 停脈衝 + 拉 EN。
- 安全停止分層：(1) **軟停**：host 以 planner 減速段停止（正常路徑）；(2) **MCU 看門狗**（B 才有；A 無）：段耗盡自動停脈衝；(3) **EN 腳**：獨立 GPIO（Pico 或 Pi）拉到失能（電機自由轉，無制動力——高速時風險同 F7 > 1000 rpm 警告）；(4) **驅動器 `0x9D` 位置超差保護**（跟隨誤差超限 → 釋放；是否在 CR 有效需驗證）；(5) **GPIO17 馬達電源**（現有）。
- **失控距離上限**：Klipper 預排程至 ~1 s（`BUFFER_TIME_HIGH`），host 當機時 MCU 會把已排步進走完——Tilt 800°/s 最壞 ~800° 命令量，**必須**把 `BUFFER_TIME_HIGH`／`BGFLUSH_*` 縮小（非官方）或以軟限位 + `0x9D` + EN 看門狗約束；這是 A 路徑的首要安全缺口，B 的 MCU 緩衝由你控制（20–50 ms）故較易處理。
- **突然停脈衝的後果**：closed-loop 驅動器會在其位置環限制下自行減速到最後位置，速度大時機械衝擊大；軟停必須走 planner 減速（不能直接 `M112`），急停才用 EN／斷電。

### Gaps
- 無任何本機硬體證據顯示脈衝路徑在 CR 模式下的跟隨誤差、延遲、位置環頻寬；上述得失評估皆為推論。
- `0x9D` 在 CR 模式是否生效、CR 模式下 EN 失能的減速行為：未知。
- 無限旋轉與 CR 模式的相容性未進一步核對。

---

## Q7. 最便宜的第一個實驗（Lyra：Pi 4，只有 CANable2；GPIO17 馬達電源、GPIO18 PWM 風扇、GPIO12 1-wire、SPI 顯示已占用）

### Takeaway
三段式、由便宜到貴，每段有明確的證偽門檻：**Step 0（零硬體）**用 CAN 把一顆馬達切到 CR_CLOSE 並驗證讀回；**Step 1（一塊 Pico + 杜邦線）**刷 Klipper 韌體，用 `console.py` 直接下 `queue_step`（官方 benchmark 同款指令）送定速／梯形脈衝，與現行 F5 pacer 在同一軌跡下比較聲譜與編碼器速度漣波；**Step 2** 才考慮 klippy 完整設定或自寫 MCU。

### Cited Findings
- Klipper benchmark 文件示範以 `console.py` 手動送 `reset_step_clock`、`set_next_step_dir`、`queue_step oid=… interval=… count=… add=…`，並以 `config_stepper oid=0 step_pin=… dir_pin=… invert_step=… step_pulse_ticks=…` 設定；警告「**務必確認設定的腳位可安全驅動**；不建議在 benchmark 中驅動真實 stepper」。 [V] — [Klipper Benchmarks（raw）](https://raw.githubusercontent.com/Klipper3d/klipper/master/docs/Benchmarks.md)、[Benchmarks](https://www.klipper3d.org/Benchmarks.html)
- 現有量測工具（本機）：`audio_analyze.py`、`drive_metrics.py`、`ab_stats.py`、`profile_compare.py`；量測協定與 A/B 統計見 `measurement_protocol.md`（背景噪音修正：訊號與背景差 ≥10 dB 才幾乎無須修正）。 [V-local] — [measurement_protocol.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/research_notes/SERVO42D 噪音與無限旋轉研究/measurement_protocol.md)
- 現行基線：SR_CLOSE + 500 Hz F5 速度前饋，10–40 Hz 頓挫 Pan ~2%／Tilt 3–5%；API 程序另有 14–60 ms GC／GIL 停頓。 [V-local] — [gimbal-motion-control-design.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-motion-control-design.md)

### Inferences（實驗設計；全為 [Inf]）
**Step 0 — CAN-only 可行性（0 美元、約 1 小時）**
1. 選 Pan（低風險）。用現有 CAN 工具：`0x00 0x82` 讀回目前模式（SR_CLOSE=0x04）→ `0x82 0x01`（CR_CLOSE）。記下 `0x40` 版本、`0x84` 細分、`0x89` MPlyer（維持開）。**先確認 OLED 可手動切回 Mode（手冊有該選項）作為保底。**
2. CR 模式下依序嘗試：`0x30/0x31/0x32/0x35/0x39/0x33/0x3A/0x3E/0x01(auto-return)`。判準：全部回應且 `0x31/0x35` 隨手轉軸變化 ⇒ C 路徑成立；若無回應 ⇒ 脈衝路徑失去 CAN 真值，整案價值大降（只剩 OLED 與外加編碼器）。
3. 嘗試經 CAN `0x82 0x04` 切回 SR_CLOSE；成功才算「模式可遠端往返」。
4. 此步同時回答「CR 模式有沒有 CAN 的 0x9D 位置超差保護」（以 `0x00 0x9D` 讀回、設定、手動撥動軸製造誤差觀察）。

**Step 1 — Pico + Klipper 韌體 + console.py（約 US$5–10，半天）**
- 硬體：Pico（USB 接 Lyra，與 CANable 並存）；`3V3(OUT)` → 驅動器 `COM`；Pico `GPIO2→STP`、`GPIO3→DIR`、`GPIO4→EN`（皆為 Pico 低準位拉下；Pico GND 不必接驅動器，光耦隔離）；若光耦 LED 電流過大改接開集極緩衝。示波器看 STP 邊緣、脈寬、DIR 建立時間（補官方缺口）。
- 驅動器：Pan 單軸、**CR_CLOSE（0x01）、M=64、MPlyer 開、電流與 SR_CLOSE 實驗相同、EN=0x85=Hold 或接 EN 腳**。負載與現行 Pan 相同（含 6:1 減速），其餘軸 SR_CLOSE 不動。
- 軌跡（**同一組**經 F5 pacer 與脈衝兩路徑）：(a) 定速 Pan 5、15、30、60°/s 各 20 s；(b) 對稱梯形（加速度 200／500／1500°/s²）+ 7 次多項式（取自 planner 輸出，離線算出 `queue_step` 序列：以 `position(t)` 反解步進時刻→`interval/count/add` 三元組；為 Klipper `itersolve`/`stepcompress` 的 20 行等價簡化即可）；(c) 靜止保持 30 s（噪音底線）。
- 量測（沿用既有工具）：麥克風 48 kHz 頻譜（看**是否存在 f_s=500 Hz 倍頻譜線**消失、整體 A 加權 SPL、與 1–4 kHz 帶能量）；`0x31/0x35` 經 `0x01 auto-return`（週期 2 ms，與既有量測一致）導出速度的 10–40 Hz 頓挫 %、速度 CV；`0x39` 跟隨誤差 RMS／峰值；溫度與電流。每條件 ≥ 5 趟隨機順序，用 `ab_stats.py` 做 MWU。
- **判準（預先寫死）**：
  - 殺掉脈衝路徑：定速 10–40 Hz 頓挫相對 F5 基線改善 < 20% 且 A 加權 SPL 差 < 1 dB（量測噪底內）⇒ 殘餘主因在驅動器本身（cogging/PWM），不值得整套改造；
  - 證成：頓挫 ≤ 一半且 500 Hz 譜線消失或 SPL ≥ 3 dB 下降 ⇒ 進 Step 2；
  - 另需報告：脈衝模式延遲（步階響應 `0x39` 峰值）、停止行為（突然停脈衝的過衝與聲響）、`0x9D` 是否有效。
- **安全**：先以空載軸跑；Pico 設最大 `count` 小段；手握電源開關（GPIO17 馬達電源已存在）；所有 `queue_step` 均短段、末尾帶減速；測試前以 `0x9D` 設定保守超差保護（若 CR 有效）。

**Step 2 — 若證成**
- 2a：用 klippy + `kinematics: none` + `manual_stepper`（Q5 範例）把兩軸接入，驗證預排程路徑與 `GCODE_AXIS` 同步；
- 2b：若 tracking 為硬需求，轉 B2（RP2040 自寫；以 Step 1 的 `queue_step` 序列生成器為 host 側基礎）；
- 並行：把 `CAN auto-return` 與 `F5` 碰撞（`rate_and_mcu.md` E7）一併收掉。

**Step 1 的成本壓縮備案**：若暫無 Pico，用 **pigpio DMA wave**（µs 精度、與 OS 無關）從 Pi 的閒置 GPIO（例如 GPIO5/6/13，需核對與 SPI 顯示的占用）直接產生預建波形鏈做定速／梯形——**零硬體**，但解決不了 tracking，也不是 Klipper 的時戳佇列，僅用來回答「脈衝路徑有沒有賺」。pigpio 在 Lyra（Pi 4）的版本與資源占用（時序外設選 PCM 或 PWM 對 GPIO18 風扇的衝突）**未驗證**。

### Gaps
- Pico 是否能與 Lyra 現有 USB 拓撲並存、Klipper 韌體在 Pico/Pico 2 的穩定版本號：未查證。
- 光耦輸入電流與最大可用邊緣速度：無公開數據，需示波器。
- 音檔量測能否分離「脈衝路徑」與「模式 CR_CLOSE vs SR_CLOSE」變因：建議以 **SR_CLOSE+F5（基線）／CR_CLOSE+脈衝** 與 **SR_CLOSE+F6 速度模式（對 SR_CLOSE 內的命令路徑對照）** 三組比較；若 CR_CLOSE 與 SR_CLOSE 在靜止保持時本身已有差異，需分離。

---

## 附：來源可靠度備註

- **一手（已讀全文或原始碼）**：Klipper 文件（Features、Code Overview、Benchmarks、Kinematics、Resonance Compensation、Measuring Resonances、CANBUS、Config Reference、G-Codes、Protocol；GitHub master 的 `clocksync.py`、`toolhead.py`、`motion_queuing.py`、`stepper.c`、`manual_stepper.py`、`input_shaper.py`、`kinematics/none.py`）；MKS SERVO42D/57D CAN User Manual V1.0.9 PDF（文字與 p.10、p.17 圖）；本機 `docs/servo42d/*`、`gimbal-motion-control-design.md`、`gimbal-low-speed-jitter-investigation.md`；兄弟專案 `stewart-platform/CLAUDE.md`。Klipper Discourse 以 JSON API 讀取（#3737、#280、#1685、#4099、#1371），MKS GitHub issue #25、#30 以 `gh api` 讀取。
- **二手／搜尋摘要**：TMC2209 MicroPlyer 描述（BTT 轉述）、Marlin Input Shaping（摘要）、FluidNC 引擎說明與 ESP32 RMT 200 kHz、LinuxCNC Pi 4 jitter 25 µs（論壇軼事）、Klipper「不適合一般機器人」說法（摘要）、x_jaydn 對 servo／RRF 的轉述（無技術細節，不納入結論）。
- **推論的比例很高**：CR 模式 CAN 讀回、脈寬、脈衝模式內建平滑、脈衝路徑對噪音的實際收益——均須 Q7 實驗證實。**沒有任何一項「脈衝比 F5 安靜」的量測證據**；既有證據（SR_vFOC→SR_CLOSE 降 76–88%）反而指出驅動器閉環模式才是大頭。
- 價格、GPL 條款、pigpio 與 Lyra 的相容性、Klipper API 能力：未查證，已逐項標示。
