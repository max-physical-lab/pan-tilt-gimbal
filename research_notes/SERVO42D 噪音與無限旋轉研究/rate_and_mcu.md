# 兩軸 SERVO42D 雲台：更高串流率（1 kHz / 1 Mbit/s）與專用 MCU 卸載是否帶來真實平順度收益

> 日期 2026-10-09。範圍：只研究、不改 repo。標記規則：**[V-local]** = 本機 repo / 兄弟專案文件或 git 紀錄中的已驗證事實（讀過原文）；**[V-web]** = 網頁來源；**[Derived]** = 由已引用常數做的算術；**[Inf]** = 推論（含模型假設，非量測）。
> 路徑縮寫：`G` = `/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal`；`S` = `/Users/chenliangyu/project/max-physical-lab/stewart-platform`；`SM` = `/Users/chenliangyu/.claude/projects/-Users-chenliangyu-project-stewart-platform/memory`。

## 0. 一頁結論（供報告撰寫者）

1. **1 kHz / 1 Mbit/s 對「平順度」的預期收益低**：本機已有量測顯示 500 Hz 規律幀的 10–40 Hz 頓挫已貼近驅動器自身等速漣波底線（Pan ~2%、Tilt 3–5%），規律幀下前置 10–50 ms 無差別，且舊 bench 顯示 200≈500 Hz。再把 500→1000 Hz，理論上只把「已低於底線」的項再減半。1 Mbit/s 是**容量**手段、不是平順度手段（38%→~19% 載荷），並帶來**已在兄弟專案實測的 42D 韌體缺陷**（1M 下閒置 ≥~5 s 後全聾 ~4.2 s）。
2. **目前真正未解的是「尾端事件」而非平均率**：14–30 ms API 停頓造成的洞，以及（**未量測、需驗證**）同 ID 的 0x35 auto-return 與 F5 在匯流排上的碰撞風險（兄弟專案 2026-07-02 因此讓六顆 42D 進 bus-off）。這兩者都比「提高率」更值得先查。
3. **專用 MCU 的收益主要是「把定時與失效行為移出 Linux」**，Pi 端已用 SCHED_FIFO 子程序做掉大半；MCU 的邊際收益取決於「線上真實抖動」是否遠大於 pacer 自報的 p99 50 µs（**pacer 量的是 os.write 完成時刻，不是 CAN 線上時刻**，兩者之間有 USB 1 ms frame 與匯流排競爭，見 Q3）。最便宜的 MCU 路徑是**重刷現有 CANable 2（STM32G431 系）**而非新增板子。
4. **建議順序**：(a) 先量線上真實時序與錯誤計數（gs_usb 重刷或第二顆被動監聽器）；(b) 消除停頓（加長 plan-ahead／把取樣搬進 pacer 子程序＝「軟體 MCU」）；(c) 以麥克風頻譜判定「是否存在隨 f_s 移動的譜線」來殺掉或證成「提高率」；(d) 1 Mbit/s 與 MCU 只在 (a)–(c) 指向它們時才做。

---

## Q1. 理論與證據：什麼限制外部位置／速度命令的有用更新率？何時加快串流能減少速度階梯／可聞音，何時只增加匯流排載荷？

### Takeaway
有用更新率的上界由三件事決定：驅動器內環頻寬（內環 kHz 級，但**外部命令只需覆蓋軌跡頻寬與驅動器位置迴路頻寬**）、命令量化（F5 座標 1 count、速度欄位整數 rpm）、以及**幀間隔規律性**。在本機現行「速度前饋 + ≥30 ms 前置」設計下，驅動器自己做線性外插（等同 CiA402 的驅動器側插補），所以更高的命令率只在「純位置階躍、無前饋」的舊做法下才顯著降低階梯；現行設計已逼近驅動器等速漣波底線，500→1000 Hz 預期無可測差異。

### Cited Findings
- **[V-local]** SERVO42D 內部：力矩環 20 kHz、速度環 10 kHz、位置環 10 kHz；位置環 Kp/Ki/Kd → 目標速度，速度環 Kv → 目標電流。 — [02-specs-and-modes.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/02-specs-and-modes.md)、[07-pid-tuning.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/07-pid-tuning.md)
- **[V-local]** F5 = `[F5, speed_hi, speed_lo, acc, absAxis(int24), CRC]`，DLC=8，**支援移動中即時更新**；1 圈 = 16384 counts；speed uint16（rpm）。 — [05-motion-commands.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/05-motion-commands.md)、[01-protocol.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/01-protocol.md)
- **[V-local]** 舊做法（每 tick 送「目前參考位置 + 固定 3000 rpm + acc 255」）在 100 Hz 時速度漣波達規劃峰值的 106%（Pan）／39%（Tilt），中段 10–25% 樣本近乎停頓；「acc≠0 時更新率越高前置量越小、反而越卡」。 — [gimbal-motion-control-design.md §F5 串流：速度前饋](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-motion-control-design.md)（2026-10-07 Lyra 實測）
- **[V-local]** 現行速度前饋（目標取 max(2 個更新週期, 30 ms) 後的位置、speed 欄位 = |目標 − 驅動器內部參考模型|/前置、acc=0）：同條件 **500 Hz** 下 10–40 Hz 頓挫約 2%（Pan）／3–5%（Tilt），停頓樣本 ≈ 0，「接近驅動器自身等速漣波底線」。 — 同上
- **[V-local]** 幀間隔規律性實驗：以 API 實際 F5 間隔（p90 3.4 ms、最大 8.9 ms）重播 300 rpm 等速串流，前置 10 ms → 10–40 Hz 頓挫 2.9%；前置 20 ms → 0.27%，與完全規律幀相同；規律幀下 10–50 ms 前置平順度無差別。每幀 speed 欄位持續到下一幀，間隔 g 期間若路徑加速度 a，速度落後 a·g。 — 同上
- **[V-local]** 單一程序內「先寫後算」無法消除抖動：GIL 使 500 Hz 幀間隔仍落在 2/4/6 ms（p90 3.9 ms、最大 9 ms）；API 程序另觀察到 50–60 ms 的 GC／GIL 停頓。 — 同上
- **[V-local]** Pan 5 rpm 固定速度：SR_vFOC 速度標準差 1.145 RPM（22.8%）→ SR_CLOSE 0.275／0.132 RPM（5.4%／2.6%）；結論「驅動模式是主因，不是命令率」。 — [gimbal-low-speed-jitter-investigation.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-low-speed-jitter-investigation.md)
- **[V-local]** 兄弟專案 Stewart：噪音「已排除 F5 指令流與各 PID 項」，疑為 vFOC 保持電流 PWM 固有聲；其 F5 率結論「F5 > 400 Hz 物理收益 ≈ 0，機構共振僅 ~3 Hz、馬達內環 10 kHz 自插值」（**該句為其專案推論，非單獨量測**）；HOLD 純 P 時提高迴圈率只是重發同一凍結目標、穩定度不變。 — [S/CLAUDE.md](/Users/chenliangyu/project/max-physical-lab/stewart-platform/CLAUDE.md)、[SM/project_1m_bitrate_verdict.md](/Users/chenliangyu/.claude/projects/-Users-chenliangyu-project-stewart-platform/memory/project_1m_bitrate_verdict.md)、[SM/project_sensing_latency_bottleneck.md](/Users/chenliangyu/.claude/projects/-Users-chenliangyu-project-stewart-platform/memory/project_sensing_latency_bottleneck.md)
- **[V-local]** Stewart 使用者主觀：迴圈率 50→200/400 Hz「順滑度極大提升」，但同期混有 Ki 調整、TWAI 換芯、no-ack 等多重變數，無單因子對照。 — [SM/project_smoothness_history.md](/Users/chenliangyu/.claude/projects/-Users-chenliangyu-project-stewart-platform/memory/project_smoothness_history.md)
- **[V-web]** 工業伺服（CiA402 CSP）：驅動器對「粗階梯」設定值做內插以匹配內部短週期；Lenze 圖示 1 ms 與 10 ms EtherCAT 週期的追蹤誤差「幾乎無差」，且前提是**控制迴路在驅動器內閉合**。 — [Lenze AKB 202000267](https://www.lenze.com/en-de/go/akb/202000267/1)
- **[V-web]** ODrive 社群（非官方人員）：內環 8 kHz，500 Hz 設定值「沒問題」，要更快建議 1 Mbaud；另有人指出對連續軌跡可用 passthrough／filter 模式持續更新 input_pos。 — [ODrive forum #13101（使用者 solomondg，2025-06）](https://discourse.odriverobotics.com/t/torque-setpoint-update-rate-through-can-odrive-micro/13101)、[ODrive forum 搜尋摘要](https://discourse.odriverobotics.com/t/can-communication-frequency-position-control/2186)（後者頁面本身只有提問，未確認官方說法）
- **[Derived]** 7 rpm（馬達軸）= 7×16384/60 = 1911 counts/s = 42°/s。每幀位移：100 Hz 19.1 counts（0.42°）；200 Hz 9.56 counts（0.21°）；500 Hz 3.82 counts（0.084°）；1 kHz 1.91 counts（0.042°）；2 kHz 0.96 counts。ZOH 平均延遲 T/2：200 Hz 2.5 ms／500 Hz 1.0 ms／1 kHz 0.5 ms；ZOH 在 Nyquist 的 sinc 衰減 = 2/π = 0.637（−3.9 dB）。整數 rpm 速度欄位在 7 rpm 的相對解析度 = 1/7 = 14.3%。（Pan 6:1 減速比 → 馬達 7 rpm = 平台 7°/s，見 [gimbal-can.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-can.md)。）

### Inferences
- **[Inf] ZOH/Nyquist 模型（對「純位置階躍」命令）**：ZOH 取樣的斜坡，位置誤差為鋸齒（峰峰 Δ = v/f_s），基頻振幅 Δ/π；經閉環位置響應 H 衰減後，速度漣波基頻振幅 ≈ 2·v·|H(f_s)|。若 H 近似一階、頻寬 f_b：f_s ≫ f_b 時 ≈ 2·v·f_b/f_s，即 **每倍頻 −6 dB**。以 f_b = 50 Hz 為假設：100/200/500/1000 Hz → 速度漣波 ≈ 89%／48%／20%／10%（佔 v）；f_b = 20 Hz → 39%／20%／8%／4%。此模型只對「無前饋、位置階躍」成立，與舊做法 100 Hz 實測 106%（Pan）同量級，**但 f_b 為假設值，SERVO42D 位置環閉環頻寬未見於手冊或量測（Gap）**。
- **[Inf] 若是「速度命令階梯」**（例如加速時每幀速度增量固定 Δ = 7 rpm）：鋸齒基頻振幅 = Δ/π = 2.2 rpm（與 f_s 無關）；但等加速度 a 下 Δ = a/f_s，再乘 |H(f_s)| ∝ 1/f_s，總漣波 **∝ 1/f_s²（每倍頻 −12 dB）**，直到低於其他底線（編碼器量化 0.022°、cogging、PWM）。若階梯高度是固定量化單位（整數 rpm = 1 rpm，在 7 rpm 為 14%），Δ 不隨率縮小，只得 ∝ 1/f_s。
- **[Inf] 現行設計下的「有用率」上界**：驅動器以 speed 欄位朝目標做受限速度移動（≈ 驅動器側線性外插，等同 CSP 的 fine interpolator）。此時階梯的來源變成 (1) 速度欄位整數量化（由前饋模型積分抖動平均掉）、(2) 幀間隔不規律／洞、(3) 加速期的 a·g 落後。這三項都不是「再把 500 Hz 加倍」能解的：(1) 靠 dithering、(2) 靠時序、(3) 靠前置量與規劃平滑。**所以 1 kHz 只在「幀間隔 g 本身仍是主要誤差」時有幫助（a·g 項減半），而該項已量到 ~3%（規律幀）**。
- **[Inf] 何時只增加載荷**：當 (i) 驅動器已是 speed-limited 連續外插、(ii) 殘餘漣波低於 cogging／模式底線（SR_vFOC→SR_CLOSE 一個模式切換就改善 76–88%，遠大於任何率變化）、(iii) 位置座標每幀增量已 ≲ 2 counts（1 kHz、7 rpm：1.91 counts/幀）時，座標取整噪音佔比上升：取整誤差 σ ≈ 0.29 count，若驅動器位置環有微分項，差分後速度雜訊 ∝ f_s（1 kHz 時 ≈ 0.41 count × 1 kHz ≈ 1.5 rpm rms，200 Hz 時 ≈ 0.3 rpm rms）。**這是一個「更高率可能反而更糟」的機制，但僅為推論，需實測（見 §決策表 E3）**。
- **[Inf] 可聞音**：任何殘餘譜線位於 f_s 及諧波（100/200/500 Hz…）；提高 f_s 使線上移到更接近人耳敏感區（約 1–4 kHz，一般聽覺常識，未引用來源），振幅減半的收益要大於這個偏移。判別性量測：錄音頻譜看是否存在「隨 f_s 移動」的窄線；若沒有，率與噪音無關。

### Gaps
- SERVO42D 位置環／速度環實際閉環頻寬（Hz）與 CAN 接收到更新位置的 ISR→環路套用延遲：手冊與搜尋皆無；需步階響應量測。
- F5 速度欄位更新時驅動器是否重啟內部 profile、以及「acc=0」下是否為嚴格線性外插：僅有本機行為觀察，無韌體原始碼或手冊保證。
- 可聞噪音在 7 rpm 的頻譜（是否有 f_s 線）本機無錄音量測（現有文件均以編碼器／IMU 42–52 Hz 取樣，不足以看 200–500 Hz 線）。
- 未檢索到 SimpleFOC／機械臂控制器對「外部命令率 vs 平順度」的對照量測；ODrive 來源為社群論壇。

---

## Q2. CAN 容量計算（1 kHz、1 Mbit/s）、SERVO42D 對 1 Mbit/s 的支援與安全改鮑率方式

### Takeaway
經典 CAN 2.0A 8 位元組幀：名義 111 bit（含 3-bit IFS）、最壞位元填充 135 bit；本機估值 F5≈133 bit、0x35≈125 bit。500 kbit/s、500 Hz、2 軸、0x35 @5 ms 約 37%（與使用者估計吻合）；**500 kbit/s 下 1 kHz F5 + 0x35 @2 ms ≈ 78–81%（紅線）**，@5 ms ≈ 63–65%；1 Mbit/s 同組態約 39–40%／32%。手冊列有 1M（0x8A=0x03），但**兄弟專案實測 42D 在 1M 有「閒置全聾」缺陷**，須先在本機驅動器驗證。

### Cited Findings
- **[V-local]** 手冊：CAN bit rate 125K/250K/500K/1M；`0x8A` DLC=3 `[8A, bitRate, CRC]`，0x00=125K、0x01=250K、0x02=500K（預設）、0x03=1M。 — [02-specs-and-modes.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/02-specs-and-modes.md)、[04-config-commands.md §0x8A](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/04-config-commands.md)；收發器 TJA1051T。
- **[V-local]** 手冊 06-bus-control 只含 F1/F3/F7，**無任何關於 1M 的注意事項**；0x35 回覆 DLC=8（`[35, int48, CRC]`）；0x01 auto-return 的 timer 為 uint16 ms，0=停用。 — [06-bus-control.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/06-bus-control.md)、[03-read-commands.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/03-read-commands.md)
- **[V-local]** 手冊廣播：CAN ID 0x00 的運動指令所有馬達同時執行且**不回覆**；`0x4A` sync flag + `0x4B` 廣播觸發可讓不同指令同時起動（建議以 ~1 ms 間隔重送 `0x4B` 因馬達可能漏收）。範例顯示 `0x82` 設定指令可走廣播（`00 [82 05 87]`）。 — [11-multi-motor-sync.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/11-multi-motor-sync.md)
- **[V-local]** 本機 SLCAN 層已有 1M 映射（`1_000_000: "S8"`）。 — `G/src/gimbalctl/gimbal_can.py` 第 62–65 行
- **[V-local]** 本機 0x35 auto-return 靜止量測（SLCAN、500 kbit/s、兩軸）：請求 10/5/2/1 ms → 實收 ~100/200/501/1003 Hz（每軸），平均間隔準確但 **host 接收極度成塊**（1 ms 時中位間隔 ~0.20 ms、P95 ~4.9 ms、最大 ~18–22 ms）；結果「不證明與 F5 寫入共存」。 — [auto-return-period-ladder-20261004.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/experiments/research/auto-return-period-ladder-20261004.md)
- **[V-local]** 本機 SLCAN 實測（commit 41331af，2026-10-06，**pacer 子程序出現之前的 inline 寫入路徑**）：持續 F5 寫入率飽和於 ~400 Hz（約 2 ms 每雙軸 tick），≥1 kHz 以「SLCAN write timed out」結束路徑，因此執行期只開放 100–500 Hz。 — `git -C G show 41331af`
- **[V-local]** **兄弟專案 Stewart 的 1M 實測（2026-07-02，commit 33fc563 / 5d54e31，M5 白老鼠）**：`0x8A` **即刻生效**（不需斷電）、寫入馬達 NVS；42D@1M 有「閒置 ≥~5 s → CAN 全聾（連 ACK 都不打）~4.2 s」缺陷（多輪 3.6–4.6 s），500k 無此現象；醒著時 1M 讀取乾淨（0.6 ms、TEC=0）＝類比裕度 OK（SN65HVD230 + 其接線）；混速匯流排過渡自解（500k 旁觀者在 ~150 幀內 error-passive 閉嘴、TEC 恆 0）；復原 SOP＝先連續讀約 5 s「敲醒」→趁暖發 0x8A→對側驗證，5 輪驗收通過。**僅驗 M5 單顆讀路徑，未做全隊六顆 + F5 負載 soak。** 重啟條件：迴圈需求 >500 Hz 且 F5 率解耦不夠、或需 >200 Hz/顆感測。 — [S/CLAUDE.md §CAN 後端注意事項](/Users/chenliangyu/project/max-physical-lab/stewart-platform/CLAUDE.md)、[SM/project_1m_bitrate_verdict.md](/Users/chenliangyu/.claude/projects/-Users-chenliangyu-project-stewart-platform/memory/project_1m_bitrate_verdict.md)、`git -C S show 5d54e31`
- **[V-local]** Stewart 500k 容量錨點：六顆 F5 約 1.46 ms/cycle（≈243 µs/幀）→ 500k 迴圈天花板 ~450–500 Hz；其 `can_budget.js` 以 111 bit × 1.18 填充係數（≈131 bit）估算。 — [S/CLAUDE.md](/Users/chenliangyu/project/max-physical-lab/stewart-platform/CLAUDE.md)、`S/sysid/can_budget.js`
- **[V-local]** 同 ID 事實：42D 的指令幀、ack、0x35 上報**全部同 ID（=馬達地址）**；同 ID 同時起送＝保證資料段 bit error；Stewart 因此在 TWAI 無限重傳下出現 TEC 破表→六顆馬達全進 bus-off、需斷電救（事故 #1、#2，2026-07-02）；定案＝no-ack(0x8C XX=0) + 輪詢（不 arm 上報）→TX 恆零錯；「高頻上報/ack + 驅動流必炸」。 — [S/CLAUDE.md](/Users/chenliangyu/project/max-physical-lab/stewart-platform/CLAUDE.md)、[SM/project_can_same_id_collision.md](/Users/chenliangyu/.claude/projects/-Users-chenliangyu-project-stewart-platform/memory/project_can_same_id_collision.md)
- **[V-local]** 本機同樣記載「SERVO42D 回覆與主機命令同 CAN ID，高頻 F5 串流時兩者同時起送會碰撞、重傳再碰撞，錯誤計數累積到 CANable bus-off」；因此兩軸 0x8C 設為 none（只停 F4/F5/F6 的 ack，讀取類仍回；寫入 flash 持久）。 — [gimbal-can.md §軟體中的兩層控制分工](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-can.md)
- **[Derived]** 幀位元數（標準 11-bit，CAN 2.0A）：SOF1 + ID11 + RTR1 + IDE1 + r0 1 + DLC4 + data + CRC15 + CRCdel1 + ACK2 + EOF7 + IFS3。DLC=8：19+64+16+2+7+3 = **111**；可填充區（SOF..CRC）98 bit → 最壞額外 ⌊97/4⌋=24 → **135**。DLC=2（0x35 請求）63／75；DLC=3：71／85。本機估值 F5≈133 bit（≈使用者 133 kbit/s ÷ 1000 fps）、0x35≈125 bit（50 kbit/s ÷ 400 fps）。
- **[Derived]** 幀時間：500k → 133 bit = 266 µs（兩軸背靠背 532 µs）；1M → 133 µs（兩軸 266 µs）。第二軸相對第一軸偏移 266 µs 在 42°/s 下 = 0.011°（≈0.5 count）→ 軸間時序偏斜可忽略。
- **[Derived]** 載荷表（F5=133 bit、0x35=125 bit、2 軸；括號為最壞填充 135/135 bit）：

| 鮑率 | F5 率/軸 | 0x35 週期 | F5 kbit/s | 0x35 kbit/s | 合計 | 載荷 |
|---|---|---|---|---|---|---|
| 500k | 200 Hz | 5 ms | 53 | 50 | 103 | 21%（22%） |
| 500k | **500 Hz（現況）** | **5 ms** | 133 | 50 | 183 | **37%（38%）** |
| 500k | 500 Hz | 2 ms | 133 | 125 | 258 | 52%（54%） |
| 500k | 500 Hz | 1 ms | 133 | 250 | 383 | 77%（81%） |
| 500k | 1 kHz | 無 | 266 | 0 | 266 | 53%（54%） |
| 500k | 1 kHz | 5 ms | 266 | 50 | 316 | 63%（65%） |
| 500k | 1 kHz | 2 ms | 266 | 125 | 391 | 78%（81%） |
| 500k | 1 kHz | 1 ms | 266 | 250 | 516 | >100% |
| 1M | 500 Hz | 5 ms | 133 | 50 | 183 | 18%（19%） |
| 1M | 1 kHz | 5 ms | 266 | 50 | 316 | 32% |
| 1M | 1 kHz | 2 ms | 266 | 125 | 391 | 39%（40%） |
| 1M | 1 kHz | 1 ms | 266 | 250 | 516 | 52%（54%） |

### Inferences
- **[Inf] 載荷 38% 並不危險，爭議點在尾端延遲**：40% 以下平均載荷下，F5 被一個進行中的幀擋住的最大額外等待 = 1–2 個幀時間（500k：~270–540 µs；1M：~135–270 µs），這是**線上抖動的一個與 USB 無關的成分**，數量級高於 pacer 自報 p99 50 µs（見 Q3）。1M 可使此成分減半，但絕對值本來就小於人能感知的 1 ms 級事件。
- **[Inf] 同 ID 碰撞風險（現況＋提高率都放大，未量測）**：兩軸 F5 以一次 write 背靠背送出（Pan 先、Tilt 後）。若 Tilt 的 0x35 auto-return 計時器在 Pan F5 傳輸期間到期，Tilt 的 0x35 與主機排隊中的 Tilt F5 會在同一 bit 時間起送（ID、DLC 相同、資料不同）→ 資料段 bit error。粗估 2 ms auto-return、Pan 幀 ~266 µs 的暴露窗 → 每幀 Tilt F5 約 13% 機率碰撞（5 ms 時 ~5%）；每次碰撞雙方 TEC +8，成功傳輸 −1，淨期望可超過 0 而緩慢上升，進入 error-passive 後 CAN 特例使 TEC 凍結，形成 Stewart 描述的螺旋。**本機文件未記錄 auto-return + F5 並存時的 TEC/REC 或 bus error 計數**（SLCAN 韌體看不到），所以這是「現況可能已在暗中承受碰撞重傳」的假設，會表現為額外的幀延遲（約一個幀時間）與偶發洞，而非功能失效。1 kHz／更高載荷只會增加暴露。**這是比「再提高率」更該先驗證的風險。**
- **[Inf] 1M 對本機的實際價值**：載荷 38%→19%、幀時間減半，但平均載荷本不是瓶頸；**SLCAN/USB 的 ~400 Hz 飽和（pacer 前的測量）並非匯流排容量問題**（500 Hz F5 + 5 ms AR 的 37% 遠低於飽和），更像是 USB-CDC／SLCAN 韌體／寫入路徑限制，改 1M 不會解。
- **[Inf] 安全改鮑率流程（草案，未在本機驗證）**：(1) 先 `0x40` 讀兩顆驅動器的韌體版本並與 Stewart 的 42D 比對（其版本未記錄）；(2) 停止所有串流並以 `0x01 period=0` 停用 auto-return、確認 0x8C 狀態；(3) **優先用廣播 ID 0x00 發 `0x8A 0x03`**，讓兩顆同時切換、避免混速窗（Stewart 只測過逐顆發；廣播是否接受 0x8A 為推論，手冊僅示範廣播 0x82），否則逐顆發並接受「旁觀者自閉嘴」的混速窗；(4) 立刻把 CANable 切到 S8，對兩軸 `0x30` 讀驗證；(5) 驗收含：連續 10 min 500 Hz F5 + AR、再閒置 10 s 後恢復，觀察是否出現 ~4 s 全聾；(6) 回退路徑＝反向廣播 `0x8A 0x02` 或「掃描 125k/250k/500k/1M 各送 0x30」找回驅動器；設定在 NVS 內，斷電不會自動回 500k，故**必須先備妥回退腳本**。注意本機 GPIO17 斷電可作為驅動器重啟手段，但不重設鮑率。
- **[Inf] 閒置全聾的繞開性取決於 auto-return**：Stewart 的繞法是「輪詢＝天然 keepalive（主機對該驅動器定址的幀）」；本機若改用驅動器自發的 0x35 auto-return，**不確定「驅動器自己在發」是否算作活動、能否避免進入聾狀態**（缺陷機制未知）。需實驗（見決策表 E4）。

### Gaps
- 本機兩顆 SERVO42D 的韌體版本（0x40）與 Stewart 的 42D 是否相同：兩邊文件均未記錄。
- 0x8A 是否接受廣播 ID 0x00；0x8A 的 ACK 在 `0x8C none` 模式下是否仍回。
- 閒置全聾缺陷的根因（是計時器、CAN 控制器睡眠、或 ACK 邏輯）：未知；Stewart 也未查明。
- auto-return + F5 並存時 CANable 端的實際 TEC/REC／error frame 計數：SLCAN 不提供，無資料。
- 本機實際位元填充率（需線上抓包）：以上全用 111 bit 基準 ×1.18 與 135 bit 最壞值包夾。

---

## Q3. USB-SLCAN 限制、gs_usb/candleLight vs SLCAN、MCP2515/MCP251xFD + SocketCAN + SO_TXTIME/ETF、實際抖動數字

### Takeaway
pacer 自報的 p50 17 µs／p99 50 µs／max 129 µs 是**「os.write 返回」相對格點的遲到**，不是「SOF 上線」相對格點的遲到；中間還有 USB full-speed 1 ms frame 量化（推論）、CANable 韌體解析 ASCII、以及匯流排競爭（≤0.5 ms）。gs_usb（candleLight）能提供**硬體時間戳與 TEC/REC 觀測**，是量出真實線上抖動的最便宜工具。SO_TXTIME + ETF 只是把「等到某時刻再交給驅動」搬進核心 hrtimer，**不改變 USB／SPI 驅動之後的延遲**，對本機的邊際收益小。

### Cited Findings
- **[V-local]** 現行寫入架構：SCHED_FIFO 30 子程序繼承同一個 SLCAN tty fd，select 睡到 deadline 前 200 µs 後 spin，**同 deadline 兩軸以一次 `os.write` 寫出**；Lyra 實測 2 ms deadline 最大遲到 19 µs（一般程序 1.4 ms）；`emission lateness p50/p99/max` 在 `/api/status` 的 `can_transport.f5_pacer`；receipt 的 `timing_source="can_tx_receipt"`、attempt 起點取 deadline。plan-ahead 20 ms（commit bdaf926）。 — [gimbal-motion-control-design.md §F5 定時子程序](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-motion-control-design.md)、`G/src/gimbalctl/f5_pacer.py`（os.write、`F5_PACER_SCHED_PRIORITY = 30`）
- **[V-local]** SLCAN 行格式 `t`+3 hex ID+1 DLC+16 hex+`\r` = 22 byte／幀；`DEFAULT_SERIAL_BAUD = 460800`（CDC 實際不受此限）；檔案描述子為 `O_NONBLOCK`，寫入以 select + 逾時管理。 — `G/src/gimbalctl/gimbal_can.py`
- **[V-local]** 前述 auto-return 靜止量測中 RX 為成塊到達（1 ms 設定時中位間隔 ~0.2 ms、P95 ~4.9 ms）。**無法從該量測分離「USB-CDC 批次」與「Python RX 執行緒受 GIL 延遲」兩種成因。** — [auto-return-period-ladder-20261004.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/experiments/research/auto-return-period-ladder-20261004.md)
- **[V-web]** CANable 預設韌體為 slcan（USB 序列埠）；換 candleLight 韌體後成為原生 SocketCAN 介面（gs_usb），繞過 slcand／tty。 — [canable.io](https://canable.io/index.html)（搜尋摘要）
- **[V-web]** gs_usb 硬體時間戳：candleLight 韌體自 2016 起提供，Linux gs_usb 驅動在 **6.1** 才開始讀取（`GS_CAN_FEATURE_HW_TIMESTAMP`）；時間戳由韌體 CAN 接收 ISR 內打（1 MHz 32-bit 計時器、約 4294 s 溢位），Pengutronix 稱抖動相對 Linux 軟體時間戳「顯著改善」（文中未給數值；亦非 CAN 控制器級硬體時間戳）。 — [Pengutronix blog 2023-01-30](https://pengutronix.de/en/blog/2023-01-30-yes-we-can-add-new-features.html)
- **[V-web]** CAN_RAW 的 `SO_TXTIME/SCM_TXTIME` 支援（Marc Kleine-Budde，2022-05 系列，Oliver Hartkopp ack）讓 CAN_RAW 可配合 ETF qdisc；raw.c 出現於 6.1 等 stable 分支。 — [kernel commit 鏡像](https://git.evolution-x.org/Evolution-X-Devices/kernel_xiaomi_taoyao/commit/96a6d1bb28ed)（該頁面抓取時 404，內容取自搜尋結果的 commit 說明摘要，可信度中）
- **[V-web]** ETF qdisc：需 `clockid`（CLOCK_TAI）、txtime 在過去或在佇列中到期即**丟棄**；`delta` 為 qdisc 喚醒提前量；`offload` 才用硬體定時傳送；設計目的是 TSN，建議掛在 mqprio 之下。 — [tc-etf(8)](https://www.man7.org/linux/man-pages/man8/tc-etf.8.html)
- **[V-web]** 核心文件的 CAN 章節只討論 SIOCGSTAMP 接收時間戳與 BCM 的 ival1/ival2 週期傳送，**文中沒有 TXTIME／ETF**。 — [docs.kernel.org/networking/can](https://docs.kernel.org/networking/can.html)
- **[V-web]** 非 RT 與 PREEMPT_RT 的 cyclictest（舊版 Raspbian、Pi 型號未說明）：PREEMPT 核心 Max 1,247 µs／PREEMPT_RT Max 77 µs（另一次 1,153 vs 66 µs）。 — [Óbuda Univ. 教學頁](https://www.aut.uni-obuda.hu/es/Linux%20in%20Embedded%20Systems/Tutorials/preempt-rt-latency)（搜尋摘要，未取得全文）
- **[V-web]** MCP2515/SPI 的延遲軼聞：CS 低約 100 µs 而資料傳輸 30 µs；GPIO 中斷延遲 ~20 µs（NVIDIA 論壇）；Radxa 上 8 MHz SPI／1 Mbit CAN 出現 IRQ 到 CS 拉低約 300 µs。 — [NVIDIA forum 39776](https://forums.developer.nvidia.com/t/adding-a-can-bus-with-mcp2515-over-spi/39776)、[Radxa forum 17008](https://forum.radxa.com/t/spi-delay-between-radxa-cm3s-and-mcp2515/17008)（搜尋摘要；非 Pi 4，低可信度）
- **[V-web]** MCP2518FD（Jetson Orin Nano、核心 5.15.158、in-tree mcp251xfd）：每 1 ms 連續傳送出現 ~5–6 ms 的成塊（510 ms 處停 5 ms，516 ms 連送 5 幀），原因疑似 SPI 時序設定，**帖內未見解決確認**。 — [NVIDIA forum 370510](https://forums.developer.nvidia.com/t/mcp2518fd-spi-can-transmit-jitter-6ms-with-same-id-frames/370510)
- **[V-web]** CANable 2.0 市售頁標示 MCU 為 STM32G431（零售商頁面）。 — [probots 商品頁](https://probots.co.in/mks-canable-v2-0-usb-to-can-analyzer-can-fd-stm32g431c8.html)（僅標題層級證據）

### Inferences
- **[Inf] 線上時序＝寫入時刻＋四段未被 pacer 看見的延遲**：(1) USB 1 ms frame 量化：USB full-speed 的 bulk OUT 只能在 1 ms SOF 框架內被排程，主機寫入時刻到實際 OUT 傳輸之間為 [0,1 ms)；因 pacer 格點（2 ms）與 USB SOF（1 ms）時脈不同源，此偏移多半是**緩慢漂移的近似常數**，在接近 SOF 邊界時會在相鄰幀間跳 ±1 ms——吻合 RX 端「中位 0.2 ms／P95 5 ms」的成塊現象，但不能排除 GIL；(2) CANable 韌體解析 ASCII 並放入 TX 郵箱（未量測）；(3) 匯流排競爭 ≤1–2 個幀時間（Q2）；(4) 同 ID 碰撞重傳（若存在）。合計很可能是 **~1 ms 級**而非 p99 50 µs 級——但這是推論，**需用線上時間戳驗證，是整個決策樹的第一個量測**。
- **[Inf] USB 頻寬不是問題**：22 B/幀 ×2 軸 ×1 kHz = 44 kB/s（SLCAN），遠低於 full-speed 1.2 MB/s 量級；前述 ~400 Hz 飽和（pacer 前）以「每幀一次 write 約佔 1 個 USB frame」最能解釋（2 ms/雙軸 tick）。現在 pacer 把兩軸合成一次 write，**1 kHz 時每 1 ms 一個 44 B 封包，理論上剛好每個 USB frame 一個封包**——是否可持續需實測（嘗試 pacer 以 1 kHz 運行並對照第二顆監聽器的計數）；不可僅憑舊飽和值判死或判活。
- **[Inf] gs_usb 的真正價值＝觀測性，其次才是低延遲**：`ip -details -statistics link show can0` 提供 TEC/REC 狀態、bus error、restart 計數；TX echo 帶韌體時間戳可得「真實送出時刻」。這兩項直接回答 Q2 的碰撞假說與 Q3 的線上抖動，而 SLCAN 韌體兩者皆無。代價：每幀一個 URB（相較 SLCAN 可把兩軸合成一次 write，gs_usb 的批次能力未驗證）、CANable 可能需重刷（DFU）、本機 Python 層需改用 SocketCAN（`can_rx_dispatcher`／`SlcanBus` 的 tty fd 假設需換成 raw socket；pacer 需跟著改）。
- **[Inf] MCP2515＋SocketCAN 對本機是退步**：mcp251x 驅動一次僅一個 in-flight TX 緩衝（驅動行為，記憶所及、本次未查證），每幀要「SPI 寫入→RTS→TX 完成 IRQ→kthread→下一幀」，兩軸 1 kHz @500k 需 2000 fps，單幀 266 µs＋回合轉換 ~100–300 µs 在 500k 下幾乎無餘裕；MCP2518FD 較好（TX FIFO＋TEF），但有上述 Jetson 成塊報告，且 Pi 4 無 CAN 原生。無法取得 Pi 4 + mcp251x(fd) 的可靠抖動數字。
- **[Inf] SO_TXTIME/ETF 的邊際收益**：qdisc 以 hrtimer 在 `txtime − delta` 把幀交給驅動，因此它取代的是「Python pacer 的 spin／select」，精度受 hrtimer 喚醒（非 RT 核心 Max 約 1.2 ms 級的尾端，P99 通常遠小）與其後的驅動路徑（gs_usb=USB 1 ms；mcp251x=SPI＋kthread）限制，**不會比現有 SCHED_FIFO 子程序好，除非驅動端有硬體定時**（CAN 沒有 ETF offload；`offload` 是 NIC 功能）。其附帶好處：核心可預先持有未來數十毫秒的幀、不依賴任何使用者態程序存活。若要有此好處，只有「gs_usb 或 mcp251xfd + ETF」組合，且需先證明 hrtimer 尾端優於 FIFO 子程序（推論上不會）。核心文件未提 TXTIME，ETF 掛載到 CAN netdev（單佇列、非 mqprio）的可行性**未驗證**。
- **[Inf] PREEMPT_RT 非必要**：所有時序敏感的寫入已隔離到 FIFO 子程序；RT 核心主要降低 hrtimer／IRQ 尾端，對「GIL 造成的 14–30 ms 停頓」毫無作用（那是使用者態 Python 問題）。

### Gaps
- **Pi 4 + Linux 6.18 + 本機 CANable 的線上 F5 時序（SOF 時間）分佈**：無資料；這是最關鍵缺口。
- CANable 2 SLCAN 韌體的內部佇列深度、處理一個 CDC 封包內多幀的行為、`write timed out` 的確切原因：未見文件或原始碼分析（本次未查閱韌體原始碼）。
- Pi 4 上 gs_usb 在 2 kHz URB 速率下的穩定度；hw timestamp 實際抖動數值（Pengutronix 無數字）。
- mcp251x(fd) 在 Pi 4 的 TX 抖動數字：搜尋僅得 Jetson／Radxa 軼聞。
- 本機 CANable 2 的實際硬體型號與可用韌體（canable2_fw 與 candleLight 是否同時支援）：需 `lsusb -v`／`dmesg` 確認。

---

## Q4. 專用 MCU（ESP32 TWAI／STM32 FDCAN）：架構、失效行為、開發成本與風險；兄弟專案 stewart-platform 與公開先例

### Takeaway
「Pi 送低頻軌跡段，MCU 以硬體計時器內插並在 1 kHz 送出」是成熟架構（Klipper、Stewart 平台本身都是），能把定時、看門狗、硬停止與 bus-off 復原下放到 MCU；但 Stewart 的歷史顯示 MCU 路徑自身有一整套風險（serial 餓死、bus-off、馬達斷電後座標映射失效），且**Pi 端已有的 FIFO pacer 已拿走大部分定時收益**。對本機最低成本的 MCU 路徑是重刷現有 CANable 2（STM32G431）。

### Cited Findings
- **[V-local]** Stewart 平台硬體與架構：ESP32 WROOM + 原生 TWAI + SN65HVD230、500 kbit/s、6 顆 SERVO42D（0xF5 位置模式 + 內部三環）；Node.js server → 序列埠(460800) → ESP32「20 ms 軌跡協調」；**ESP32 400 Hz `followStep`（jerk/accel/vel 限制 S-curve）把稀疏的 PF 目標（server 100 Hz resampler）內插後送 F5**——即本問題所稱的「MCU 內插器」架構；實測 400 Hz dt=2 ms、TEC/REC/txFail/rxDrop=0（TWAI 遷移後）。 — [S/CLAUDE.md](/Users/chenliangyu/project/max-physical-lab/stewart-platform/CLAUDE.md)、[SM/project_follow_tracking_arch.md](/Users/chenliangyu/.claude/projects/-Users-chenliangyu-project-stewart-platform/memory/project_follow_tracking_arch.md)、[SM/project_twai_migration.md](/Users/chenliangyu/.claude/projects/-Users-chenliangyu-project-stewart-platform/memory/project_twai_migration.md)
- **[V-local]** Stewart 的 MCU 側教訓：(a) ESP32 `controlTask`（prio 4、core 1）以 `delayMicroseconds` busy-wait 餓死同核 `loopTask` 的 serial 處理，PF 在 UART 堆成秒級 backlog；400 Hz 時 gain 0.465、teleDtMax 228 ms，修為每週期強制 `vTaskDelay(1)` 讓出後 gain 0.665、teleDtMax 44 ms；(b) TWAI 進 bus-off 不會自動恢復，需自建三層防護（bus-off 自動 recovery、TX 卡幀 50 ms 斬斷＋TEC≥128 熔斷＋斬後全域靜默 50 ms、ok=0 持續 1.5 s 停流）；(c) **馬達斷電重啟後 ESP32 必須重開機**（座標映射在 boot 建立）；(d) MCP2515 的 2 RX buffer 限制（SPI）使 auto-return 溢位、TEC 245–251，換 TWAI 解決；(e) 韌體 OTA、NVS、WiFi 另有多個專屬事故。 — [S/CLAUDE.md](/Users/chenliangyu/project/max-physical-lab/stewart-platform/CLAUDE.md)、[SM/project_follow_tracking_arch.md](/Users/chenliangyu/.claude/projects/-Users-chenliangyu-project-stewart-platform/memory/project_follow_tracking_arch.md)、[SM/project_sensing_latency_bottleneck.md](/Users/chenliangyu/.claude/projects/-Users-chenliangyu-project-stewart-platform/memory/project_sensing_latency_bottleneck.md)
- **[V-local]** Stewart 讀取與輪詢經驗：每週期全讀 6 顆會把 bus 綁死於迴圈率（355 Hz→81%）；解耦後（POLL 100 Hz/顆）bus 23%、迴圈 400 Hz 解鎖且量測優於基線；Stewart 的使用者實機判斷「跟隨卡頓不是 CAN bus」。 — [SM/project_poll_rate_decoupling.md](/Users/chenliangyu/.claude/projects/-Users-chenliangyu-project-stewart-platform/memory/project_poll_rate_decoupling.md)、[SM/project_follow_lag_not_bus.md](/Users/chenliangyu/.claude/projects/-Users-chenliangyu-project-stewart-platform/memory/project_follow_lag_not_bus.md)
- **[V-local]** Stewart 的 F5 發送閘門：HOLD 下量化 coord／速度／加速度同上次即跳發 + 500 ms keepalive 全隊重發（防 no-ack 丟幀目標殘留）；若遷 1M，IDLE 輪詢與 F5 keepalive 天然防閒置全聾，不要把 IDLE 檔調慢過 1 Hz。 — [S/CLAUDE.md](/Users/chenliangyu/project/max-physical-lab/stewart-platform/CLAUDE.md)
- **[V-local]** Stewart 規劃的下一代：ESP32-S3 + 隔離收發器 CTM1051M + SERVO42ES（三環出廠整定）；42ES「需查上報 ID 是否可與指令分離」被列為復活高頻上報的條件。 — [S/docs/mega-upgrade/README.md](/Users/chenliangyu/project/max-physical-lab/stewart-platform/docs/mega-upgrade/README.md)、[SM/project_can_same_id_collision.md](/Users/chenliangyu/.claude/projects/-Users-chenliangyu-project-stewart-platform/memory/project_can_same_id_collision.md)
- **[V-web]** ESP-IDF TWAI：TX 為非同步佇列；`timeout_ms` 在 ISR 內被忽略（可直接從 ISR 呼叫 transmit）；`fail_retry_cnt=0` 為 single-shot（不重送）；原 ESP32 支援 RX 時間戳；`CONFIG_TWAI_ISR_IN_IRAM`／`CONFIG_TWAI_IO_FUNC_IN_IRAM` 降低 Flash 存取延遲；bus-off 恢復在 129 個連續隱性位元後回 ERROR_ACTIVE；80 MHz 時鐘下理論最大鮑率超過 1 Mbit/s。 — [ESP-IDF TWAI](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/peripherals/twai.html)
- **[V-web]** Klipper：host 預先排程「未來」事件，MCU 依自己的時鐘執行佇列；`clocksync.py` 處理 MCU 時鐘漂移；時鐘估計不佳會導致 "Timer too close"（太晚）或 "Move queue empty"（飢餓）。 — [Klipper Code Overview](https://www.klipper3d.org/Code_Overview.html)、[Klipper discourse](https://klipper.discourse.group/t/if-i-need-a-shorter-action-time-avoid-mistakes-like-timer-too-close/23083)
- **[V-web]** 驅動器側插補（Lenze/CiA402）：粗階梯設定值由驅動器內插，1 ms vs 10 ms 週期追蹤幾乎相同，前提是迴路在驅動器內。 — [Lenze AKB 202000267](https://www.lenze.com/en-de/go/akb/202000267/1)
- **[V-local]** 本機現行失效語意：pacer 忽略 SIGTERM／SIGINT／SIGHUP，父程序 socket EOF 或 SHUTDOWN 才結束；寫入失敗→F5PacerError→逐軸 F6 0；已排入的幀超過 1 s 無 receipt 視為失敗；plan-ahead 20 ms 內的幀在 stop／retarget 時不丟棄（延遲最多一個 horizon）。 — [gimbal-motion-control-design.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-motion-control-design.md)

### Inferences
- **[Inf] 「軟體 MCU」：把軌跡取樣搬進現有 pacer 子程序**——Pi 送「段」（起點、終點、T、多項式係數／或 planner 狀態＋前饋模型參數），子程序在自己的直譯器內（無父程序 GIL）每格點取樣並送幀。這在不加任何硬體下獲得 MCU 架構的核心收益（停頓免疫），retarget 以「從未來格點起接續」處理，連續性由 planner 保證。代價：前饋模型（驅動器內部參考模型積分、整數 rpm 抖動）與 receipts 回饋需在子程序複製或共享；子程序需有看門狗（父程序消失時：續播至段尾後維持／或減速停止，目前語意是結束）。工作量遠小於 MCU 韌體。
- **[Inf] CANable 2 重刷（STM32G431，FDCAN）是最便宜的真 MCU 路徑**：硬體已在線上；自訂韌體可在 USB 收「段」、以硬體計時器（TIM）中斷在 1 kHz 觸發 FDCAN TX、提供 TEC/REC 與 TX 事件時間戳，並自帶 bus-off 復原。風險：自維護 candleLight 分支、USB 協議自訂、DFU 救磚流程；與 gs_usb 相容性需放棄（或做複合裝置）。STM32 FDCAN 的 TX event FIFO／時間戳計數器為記憶所及的晶片能力，本次未引用 STM32 文件。
- **[Inf] ESP32 TWAI vs STM32 FDCAN**：ESP32 已有團隊（本人）經驗與 Stewart 程式可複用（`can_twai_compat.h`、三層 bus-off 防護、PlatformIO、OTA），開發最快；但 TWAI 無 TX 硬體排程、無原生 USB-CAN 時戳 TX echo（RX 有時戳），1 kHz 靠 GPTimer ISR + `transmit` 可達硬即時；STM32 FDCAN 有 TX event FIFO 與計時器觸發能力、且與現有 CANable 硬體同族。對「兩軸 1 kHz」兩者算力皆過剩；選擇主要看工具鏈而非晶片。
- **[Inf] 失效行為的真實收益**：MCU 持有 (a) 段到期未續則自行減速停止的看門狗（Pi 當機／GIL 停頓／WiFi 斷線皆可控）；(b) 本地 bus-off 復原與 0x01/0x8C 狀態對帳；(c) 停止由 MCU 直接送 F7/F6 0 而不依賴 Linux。這些對「安全／可靠度」有價值，但對「平順度」本身無額外貢獻；而 Pi 端 pacer 已有 fence、1 s receipt 逾時、F6 0 回退。
- **[Inf] 開發成本估計（我的估算，非引用）**：「軟體 MCU」約 3–7 人日（含測試與 Lyra 發布）；CANable 重刷自訂韌體約 2–4 週；ESP32 方案約 2–4 週（有 Stewart 可複用碼；仍要 Pi↔MCU 協議、段內插、看門狗、OTA、Lyra systemd 整合與整合測試）。Stewart 的 MCU 專案在 2026-05~07 兩個月內累積多次 CAN 事故與韌體修正，可作風險參考。
- **[Inf] 新引入的風險面**：Pi↔MCU 時鐘同步（Klipper 級別的 clocksync 才能不依賴 USB 抖動；簡化法＝MCU 以「到達即排入佇列」＋ 固定播放延遲）、第二套韌體版本管理與部署（本專案的 release 流程目前僅支援 Python 元件）、燒錄／OTA 失敗救援、以及**同 ID 碰撞問題完全不因 MCU 而消失**（那是驅動器協定屬性）。

### Gaps
- SimpleFOC、一般機械臂控制器對「外部命令率」的公開量測：本次未取得可引用來源。
- CANable 2 STM32G431 自訂韌體的現成範例（candleLight 的 G431 target、是否已有 FDCAN 計時觸發傳送）：未查閱原始碼。
- STM32 FDCAN TX event FIFO／時間戳／TT 功能的原廠文件：本次未引用。
- Stewart 的 400 Hz F5 實際線上抖動（ESP32 側）無量測：其 `controlTask` 用 busy-wait + 1 ms FreeRTOS tick，沒有時序分佈資料。

---

## Q5. 決策表：各選項的預期收益、成本、風險與 Lyra 上最便宜的證偽／證成實驗

### Takeaway
先做兩個「零成本診斷」（線上時序＋錯誤計數、停頓注入／麥克風頻譜），它們各自能殺掉或證成後面三個昂貴選項；**預設推薦路徑＝選項 A（維持現架構 + 消除停頓）**，並把「同 ID 碰撞」當作最高優先的未驗風險。

### Cited Findings
（本節以上述各節證據為依據；以下全為 **[Inf]** 綜合判斷，不含新增事實。）

| # | 選項 | 預期平順度收益 | 成本 | 風險 | 最便宜的實驗（證成／證偽門檻） |
|---|---|---|---|---|---|
| A | **維持架構＋消除停頓**：(1) plan-ahead 20→50–60 ms 並同步檢視前置量；(2) 把取樣搬進 pacer 子程序（軟體 MCU）；(3) 排查 14–30 ms 停頓源（GC gen2、`gc.freeze()`、固定 CPU 親和／`isolcpus` 給 pacer、API 工作執行緒配置） | **中～高（針對洞）**：量化依據＝規律幀下頓挫 0.27%（vs 2.9% 不規律）；洞造成的尾端事件是目前唯一已知殘餘 | (1) 小時級；(2) 3–7 人日；(3) 1–2 天診斷 | 低。(1) 的代價＝stop/retarget 多一個 horizon 的延遲；(2) 需複製前饋模型與看門狗語意 | **E2 停頓注入**：在 API 程序以持 GIL 的 busy-loop 注入 15/30/50 ms 停頓（每 2 s 一次），7 rpm 與 30 rpm 等速路徑，記錄 0x32/編碼器導出的速度；判準：plan-ahead 60 ms 時 30 ms 停頓的速度偏差 <1 個量化步（1 rpm）則證成 A(1)；仍有洞則 A(2) |
| B | **1 Mbit/s CAN（500 Hz 或 1 kHz）** | **低**：500 Hz 已近驅動器底線；載荷 37%→19%、幀時間減半只把線上競爭抖動從 ≤0.5 ms 降到 ≤0.25 ms；若 1 kHz 由 SLCAN 無法送達則無從受益 | 小時級（廣播 0x8A＋S8）＋ 回退腳本；但需 soak 驗證（半天） | **中～高**：Stewart 實測 42D@1M 閒置 ≥5 s 全聾 ~4.2 s；NVS 持久、改錯鮑率需掃描找回；混速窗；本機驅動器韌體版本與 auto-return 對缺陷的影響未知 | **E4 先在 500k 讀 0x40 版本；若要試 1M：廣播 0x8A→S8→10 min 500 Hz F5+AR→閒置 10 s→恢復**，觀察全聾；任一次全聾（>1 s 無 ACK）即**殺掉 B**；通過後再比較 E1 的線上抖動是否真的下降 |
| C | **gs_usb／candleLight 韌體（CANable 重刷）** | **間接**：本身不提升平順度，但提供**線上時間戳與 TEC/REC**，用於證成/殺掉 B、D、E；可能降低 SLCAN 的 ASCII 解析與成塊 RX | 1–2 天（DFU 重刷＋SocketCAN 層改接 `can_rx_dispatcher`／`SlcanBus`／pacer）；若只做診斷則 2–4 小時（用 `candump`／`ip -s -d link`，不改產品碼） | 中：每幀一個 URB 的 TX 吞吐未驗；失去現有 SLCAN 部署路徑（release 流程目前不支援重做 CAN owner） | **E1 線上真相**：重刷（或用第二顆 gs_usb 轉接器被動監聽）→ 以 `candump -H`／`-t` 取得硬體時間戳，量 500 Hz F5 的 SOF 間隔分佈與 TEC/REC。判準：若 p99 線上抖動 <200 µs 且 TEC=0 → 殺掉 C、D、E 作為平順度手段；若 p99 >500 µs 或 TEC 上升 → 證成改善 USB／消除碰撞（改用輪詢取代 auto-return） |
| D | **MCP2515/MCP2518FD＋SocketCAN＋SO_TXTIME/ETF** | **低～負**：MCP2515 單 TX 緩衝與 SPI＋kthread 週轉在 500k/2000 fps 下餘裕不足；ETF 不改驅動後延遲；與現有 FIFO pacer 比無明顯優勢 | 高：新硬體（PiCAN 類）、改 CAN owner、qdisc 設定與驗證 | 中：Pi 4 無可靠抖動數據；Jetson 上有 MCP2518FD 5–6 ms 成塊報告（未解） | **E5 純核心路徑**（不需硬體）：在 Lyra 上用 `vcan`/`can_raw` 測 ETF qdisc hrtimer 對 2 ms 格點的喚醒尾端（`cyclictest -p 30` 與 ETF dequeue 時間戳），若 p99 不優於現有 pacer 的 50 µs → **殺掉 D** |
| E | **ESP32／STM32 內插器 MCU**（Pi 送段、MCU 1 kHz 硬體計時送 F5） | **中（條件式）**：只有當 E1 顯示線上抖動 ≥~1 ms 且 E2 顯示軟體 MCU 仍不夠時，才有可量測平順度收益；另有顯著的**安全／失效行為**收益（本地看門狗、bus-off 復原、直接停止） | 高：2–4 週＋第二套韌體部署流程；CANable 重刷版較省硬體 | 中～高：Stewart 的 serial 餓死、bus-off、座標映射、OTA 風險；Pi↔MCU 時鐘同步；同 ID 碰撞不消失 | **E6 最小原型**（先過 E1/E2 才做）：ESP32+VP230 掛在 bus 上做**純被動計時器**：以 GPTimer 在 1 kHz 送固定位置遞增的 F5（不接 Pi），7 rpm 下與 pacer 路徑做麥克風頻譜／速度漣波 A/B；若兩者差異 <1 dB 且無新譜線 → **殺掉 E 作為平順度手段**，只保留其安全價值的評估 |
| — | **跨選項的兩個前置診斷** | | | | **E3 率的邊際價值**：現有 pacer 以 500／250／125 Hz 各跑 7 rpm 等速，同時錄 (a) 麥克風 48 kHz 頻譜、(b) 編碼器導出速度 CV。判準：若 500→250 的差異在量測噪底內，則 500→1000 理論上不可能可測，**直接殺掉「更高串流率」**；若出現隨 f_s 移動的窄線，則提高率有針對性，再進 B/C。**E7 碰撞檢驗**：以 0x35 輪詢（0x01 period=0）取代 auto-return 重跑 E1，TEC 與幀延遲是否改善 |

### Inferences
- **[Inf] 推薦執行序**：E1（線上真相）與 E3（率的邊際價值）可並行且零風險；其結果直接決定 B、C、D、E 是否值得。E2 與 A 的實作本來就在路線上。
- **[Inf] 最可能的結果**：E3 顯示 250→500 已無可測差異（與「200≈500」的舊 bench 一致）→ 殺掉更高率與 1M；E1 顯示線上抖動 ~0.5–1 ms（USB 量化）但被驅動器 ≥20–30 ms 前置吸收（與「規律幀下 10–50 ms 前置無差別」一致）→ 殺掉 D、E 的平順度論點；剩下 A（洞）與「同 ID 碰撞」成為真正要處理的事項。
- **[Inf] E1 的實作捷徑**：不必長期換韌體；以「第二顆 gs_usb 轉接器（或把備品 CANable 刷 candleLight）」並接 bus 做 listen-only，不動產線 CANable，可在維持現有發布流程的同時取得硬體時間戳。若沒有第二顆，借用同一 CANable 暫刷並以 DFU 回刷 SLCAN。
- **[Inf] 決策閾值（建議預先寫死）**：殺掉條件＝E3 無可測差異；證成「更高率」＝E3 見 f_s 線且 E1 顯示線上能送達 1 kHz；證成 MCU＝E1 p99 >500 µs 且 E2 軟體 MCU 後仍有洞。

### Gaps
- 以上所有「預期收益」均無本機同條件量測；尤其缺乏 (a) 線上抖動、(b) 錄音頻譜、(c) 驅動器位置環頻寬。
- 7 rpm 之外（如 1–3 rpm 低速 cogging 主導區、高速追蹤）的率敏感度未涵蓋；低速可能由模式（SR_CLOSE vs SR_vFOC）而非率主導（已有 Pan 證據，Tilt 未驗證）。
- 成本估計為我個人估算，未有實際工時紀錄。

---

## 附：資料來源可靠度備註
- 本機文件與 git 紀錄（含 Stewart 的 CLAUDE.md、memory、commit）為第一手但屬各專案自述；其中「F5>400 Hz 物理收益≈0」「機構共振 ~3 Hz」為其推論，不是單獨量測。
- 網頁證據中，kernel commit 鏡像頁（404）、cyclictest 教學頁、MCP2515 論壇、CANable 零售頁，均僅取得搜尋摘要而非全文，已在條目中標示；ESP-IDF、tc-etf、Klipper、Pengutronix、Lenze、ODrive 頁面已取得全文或相關段落。ODrive 的 8 kHz/500 Hz 說法來自社群使用者，非官方文件。
- 未使用任何未標註來源的數字：所有載荷與每幀位移數字均為本檔可重算的 [Derived]，輸入為手冊 16384 counts/rev、DLC 位元結構及本機 133/125 bit 估值。
