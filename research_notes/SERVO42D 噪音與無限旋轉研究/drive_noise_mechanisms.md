# SERVO42D 加速時吵、定速時安靜：驅動器噪音機制與緩解（F5 串流情境）

> 日期 2026-10-09。證據分級：**[手冊]** = 本地 `docs/servo42d/`（MKS CAN V1.0.9 轉錄）或 MKS RS485 V1.0.4 官方 PDF；**[文獻]** = 外部來源；**[專案實測]** = repo 內 docs/ 與 src/ 記載；**推論** = 我由第一原理或上述事實推出，未經 SERVO42D 實測。
> 重要限制：網路上找不到任何「SERVO42D 加速噪音」的原廠說明或量測；MKS 官方 repo issue 沒有噪音議題（只有 #16 低速 cogging）。所有 F5 幀率音調結論皆為推論，需用下方「診斷協定」驗證。

---

## Q1. 什麼機制讓噪音隨加速度變大？（電流環／轉矩漣波／細分／PWM／速度環）

### Takeaway
噪音大致分三類：與電流絕對值相關的磁致伸縮／PWM 嘯叫（加速時電流增加才變大）、與步距頻率（轉速）相關的換相／齒槽音調（加速時掃頻掠過結構共振才特別響）、與命令不連續相關的瞬態轉矩脈衝（加速度越大，每幀速度階躍越大）。公開文獻只給定性關係，沒有「SPL 對 J·a」的定量曲線；以下定量值是推論。

### Cited Findings
- 步進馬達噪音來源分磁性（磁致伸縮，低轉速最明顯，表現為低頻嗡鳴）、機械、電氣三類；電氣面包含電流漣波與衰減模式、PWM 斬波頻率、電流過零誤差、步距解析度與步頻、共振頻率。 — [TI SLVAES8A (rev. Feb 2026)](https://www.ti.com/lit/pdf/slvaes8)
- PWM 頻率落在可聽頻段時，馬達即使靜止保持位置也會嘯叫；30–50 kHz 是合適的斬波頻率；電流漣波越小，斬波頻率越高。 — [TI SLVAES8A §3.3.2](https://www.ti.com/lit/pdf/slvaes8)
- 電流漣波：慢衰減約 50 mA、傳統混合衰減（30% 快衰減）約 200 mA；正弦電流最安靜，任何漣波都增加噪音。 — [TI SLVAES8A §3.3.1](https://www.ti.com/lit/pdf/slvaes8)
- 步頻本身在 SPL 頻譜是一根大尖峰，其諧波一路延伸；步頻落在 20 Hz–20 kHz 時，步頻與所有高次諧波都落在可聽範圍。 — [TI SLVAES8A §3.3.4](https://www.ti.com/lit/pdf/slvaes8)
- 低解析度步進（全步/半步）每步像脈衝響應，轉子過衝振盪造成噪音；提高細分可大幅降低過衝，並可把步頻推到共振頻率之上。 — [TI SLVAES8A §3.3.4–3.3.5](https://www.ti.com/lit/pdf/slvaes8)
- 轉子-定子共振帶（NEMA17/23 常見 50–200 Hz 步頻）在「低到中轉速加速」時被掃過，最容易出現尖銳嘎嘎聲；穿過後定速反而安靜（供應商部落格，品質中等，非同儕審查）。 — [JLC Motion blog](https://jlcmc.com/blog/stepper-motor-making-a-squealing-noise)
- 伺服（FOC）噪音常見來源：PID 微分項過大會讓馬達「抖到像一袋滾珠」；電流環過於積極（電壓尖峰讓馬達像喇叭）；PWM 頻率對低電感馬達太低（20 kHz 以往可用，現在常需 40–80 kHz）；相位裕度建議 ≥40°、增益裕度 ≥10 dB，邊際穩定的迴路在移動甚至保持時都會振盪發聲。 — [PMD「Servo Motor Noise」](https://info.pmdcorp.com/hubfs/Resources/Articles%20and%20Papers/Servo-Motor-Noise-and-How-To-Solve-It-PMDCorp.pdf)
- 速度環的量化誤差經比例增益放大成電流尖峰，「幾乎所有解析度噪音都來自速度環的比例增益」；響應越快（KVP 大）噪音越被放大；解法是濾波、降低增益、提高回授解析度。 — [Machine Design「Tuning out noise」](https://www.machinedesign.com/automation-iiot/article/21834628/tuning-out-noise)
- PMSM 電磁力以轉子轉頻的 6 的倍數出現（6、12、18…階）；對特定噪音階次做諧波電流注入，實驗上振動與聲級最多降 29 dB 與 27 dB（僅讀到搜尋摘錄，未能開啟全文）。 — [Polimi, Harmonic Current Injection](https://re.public.polimi.it/bitstream/11311/1289291/1/Numerical_Modeling_of_PMSM_Noise_Reduction_by_Harmonic_Current_Injection.pdf)
- stealthChop（電壓模式）相對 spreadCycle（逐週期電流調節）：逐週期電流調節的微小抖動會造成嘶嘶/啾啾聲（磁致伸縮），電壓模式在低速可降約 10 dB；spreadCycle 在快速加速時的轉矩漣波控制較優（僅讀到搜尋摘錄，頁面抓取逾時）。 — [ADI/Trinamic AN-015](https://www.analog.com/en/resources/app-notes/an-015.html)
- S 曲線（限制 jerk）相對梯形速度曲線可減少可聞噪音與振動（僅定性，無頻譜量化）。 — [Zaber](https://www.zaber.com/articles/jerk-control)
- SERVO42D 三環結構：位置環（10 kHz，Kp/Ki/Kd → 目標速度）→ 速度環（10 kHz，Kv → 目標電流）→ 轉矩環（20 kHz → PWM）。 — [手冊 07-pid-tuning.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/07-pid-tuning.md)、[02-specs-and-modes.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/02-specs-and-modes.md)
- SERVO42D 的 SR_CLOSE/CR_CLOSE 工作電流固定為 Ma；vFOC 為自適應（上限 Ma）；保持電流百分比（0x9B）僅 OPEN/CLOSE 有效，vFOC 無效。 — [手冊 02](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/02-specs-and-modes.md)、[04](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/04-config-commands.md)；[MKS RS485 V1.0.4 §Part3](https://cdck-file-uploads-europe1.s3.dualstack.eu-west-1.amazonaws.com/arduino/original/4X/7/c/a/7caec4ccbb32958a71405265190a30e0b9c3e590.pdf)
- 本專案 2026-09-27 實測：Pan 5 rpm 定速，SR_vFOC 速度標準差 1.145 RPM（22.8%）、SR_CLOSE 0.275/0.132 RPM（5.4%/2.6%）；社群 issue 也有人回報 SR_vFOC/CR_vFOC 在 ~0.5 RPM cogging、改 Closed 模式可緩解（無原廠回覆）。 — [專案實測 gimbal-low-speed-jitter-investigation.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-low-speed-jitter-investigation.md)、[Makerbase issue #16](https://github.com/makerbase-motor/MKS-SERVO42D-57D/issues/16)
- 小型步進馬達參考值（17HS4401）：轉子慣量 54 g·cm²、定位（detent）轉矩 2.2 N·cm、保持轉矩 40 N·cm；不同賣家對慣量有 45/47/54 g·cm² 差異。 — [samm 17HS4401 規格](https://market.samm.com/17hs4401-nema17-step-motor-en)
- 手冊：MPlyer（0x89）預設開啟，啟用內部 256 細分，可降低低速的振動與噪音；RS485 手冊也註明「CR_CLOSE 比 CR_vFOC 更適合 3D 列印」。 — [手冊 04](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/04-config-commands.md)、[MKS RS485 V1.0.4](https://cdck-file-uploads-europe1.s3.dualstack.eu-west-1.amazonaws.com/arduino/original/4X/7/c/a/7caec4ccbb32958a71405265190a30e0b9c3e590.pdf)

### Inferences
- **「加速響、定速靜」的三個候選，可獨立成立也可疊加**：
  1. 命令不連續（每幀速度階躍 ∝ a·T）→ 轉矩/電流脈衝串（Q2 詳述）。
  2. 步頻/換相音調掃頻：1.8° 馬達每轉 200 步，步頻 f ≈ 3.33 × rpm Hz（40 rpm → 133 Hz；300 rpm → 1 kHz）。加速時此音調連續掃過整個機構的結構共振，定速時只停在單一頻率，若不在共振上就安靜。這個機制與 F5 幀率無關，不會因提高更新率而消失。
  3. 位置誤差導致的電流增加：CLOSE 模式電流是固定 Ma（手冊），故「電流量值」不隨加速變化，但電流向量相對轉子的超前角隨追隨誤差改變；vFOC 才會讓電流量值隨負載/加速上升（磁力 ∝ 電流²，物理常識）。目前專案跑 SR_CLOSE，所以 SR_CLOSE 下噪音隨加速變化更可能來自 1、2，而非電流量值。
- **J·a 量級**：慣量負載所需轉矩 T = J_tot·a_motor。以 Pan 峰值（每 2 ms 幀 +7 rpm = 3500 rpm/s = 366.5 rad/s²）與轉子慣量 54 g·cm² 算，T_rotor = 1.98 mN·m，約為 detent 轉矩 22 mN·m 的 9%、保持轉矩 400 mN·m 的 0.5%。所以**轉子本身的 J·a 不足以解釋大聲**；若負載慣量折算到馬達端 J_L/N²（Pan N=6 → /36；Tilt N=4 → /16）顯著大於 5.4e-6 kg·m²（即 J_L 約大於 1.9e-4 kg·m²（Pan）），則負載才主導。**負載慣量未量測（Gap）**。
- **SPL 與 a 的關係**：線性結構-聲學近似下，聲壓 ∝ 轉矩/力振幅 ∝ a，加速度加倍 → +6 dB（20·log10(a2/a1)）；若因電流飽和或共振偏離線性則不成立。文獻中**沒有**針對閉環步進的實測 SPL–a 曲線。
- 電流模式與細分的取捨：PWM 頻率（SERVO42D 官方規格未列出載波頻率，只列轉矩環 20 kHz，見 Gap）若落在可聽範圍，靜止也會嘯叫；你的現象是定速安靜，故可排除「純 PWM 嘯叫」為主因。

### Gaps
- SERVO42D 的 PWM 載波頻率、衰減模式、電流環頻寬、速度環/位置環閉環頻寬：手冊（含 CAN V1.0.9 轉錄與 RS485 V1.0.4）均未提供。
- 無第三方對 SERVO42D 的聲學量測；無「加速噪音」討論串（搜尋 MKS/Makerbase/Klipper 論壇與 GitHub 未得）。
- Pan/Tilt 實際負載慣量、當前 `0x83` 工作電流、`0x84` 細分設定值，repo 文件未記錄（可由 `GimbalCan.read_subdivision()` 讀回，見 `src/gimbalctl/gimbal_can.py:1050`）。

---

## Q2. 500 Hz 串流 F5、整數 rpm 速度欄位每幀變動（峰值約 7 rpm/幀、acc=0）會不會產生幀率音調與諧波？

### Takeaway
**會的機率高，這是推論**：每幀速度欄位變化形成速度階梯（staircase），其加速度是脈衝串，頻譜是 500 Hz 倍頻的等幅譜線，每條譜線振幅 = 2 × 平均加速度（與幀率無關），因此「隨加速度成比例、定速時消失」，與觀察吻合。能否被聽到取決於驅動器速度環/轉矩環的實際頻寬（未知）。主動緩解不是平滑主機端速度欄位（無效），而是讓驅動器內部變成連續斜坡、提高幀率超過頻寬、降低 a。

### Cited Findings
- 命令更新以離散間隔進行時，位置命令是階梯，與理想直線的差是鋸齒波（1 ms 更新、600 in/min 時階高 0.01 in、頻率 1000 Hz）。 — [control.com「Update Times」](https://control.com/forums/threads/update-times.129/)（僅讀到搜尋摘錄，頁面 403）
- 循環同步位置模式中，當伺服環更新快於匯流排週期，驅動器需要定義插補時間，對主站目標值做線性插補。 — [Motion Control Tips, CSP](https://www.motioncontroltips.com/what-is-cyclic-synchronous-control-position-velocity-torque)
- 檢索摘錄聲稱「2 ms 更新、10 m/s² 加速度時速度命令的階梯造成在 segment 重複率（2 ms 週期為 500 Hz）激發的振動」；來源頁面（industrialmonitordirect 的 Sercos 插補文章）403，**未能親自驗證**，僅作旁證。
- 專案實測：F5 速度欄位 = |目標 − 驅動器內部參考|/前置時間（整數量化，acc=0），500 Hz 時 10–40 Hz 速度頓挫約 2%（Pan）/3–5%（Tilt），原始漣波 12–16%；前置 <10 ms 時幀稍晚到就會掉速（10 ms 前置 2.9%，20 ms 0.27%）。 — [專案實測 gimbal-motion-control-design.md §F5 串流](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-motion-control-design.md)、[f5_feedforward.py docstring](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/f5_feedforward.py)
- 專案觀測能力：IMU 為 52 Hz 取樣（Nyquist 26 Hz），無法觀察 >26 Hz 的訊號；現有量測不含聲學或高頻振動頻譜。 — [專案實測 gimbal-motion-control-design.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-motion-control-design.md)
- 速度欄位語意：整數；實際 RPM = field × 16 / subdivision（16/32/64 細分時 field = RPM）。 — [手冊 02](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/02-specs-and-modes.md)

### Inferences
- **頻譜推導**：階梯速度 v(t) 的加速度 a(t) = ΔV·Σδ(t−nT)；傅立葉：ΔV/T·[1 + 2Σcos(2πk·fs·t)]。令 ā = ΔV/T（平均加速度），第 k 條譜線加速度振幅 = 2ā，**對所有 k 相同**（至驅動器/轉子的低通為止）。速度鋸齒第 k 次諧波振幅 = ΔV/(πk)（7 rpm 階高 → 基頻 2.23 rpm 峰值）。
- **數值（Pan 峰值）**：ā = 3500 rpm/s = 366.5 rad/s²；每條譜線 2·J·ā = 3.96 mN·m（僅轉子 54 g·cm² 時的上限；若驅動器完美重現脈衝）；加上負載慣量 J_L/N² 後等比例放大。譜線位於 500、1000、1500… Hz（500 Hz–4 kHz 人耳敏感區）。
- **隨加速度比例**：譜線振幅 ∝ ā；定速時只剩整數量化抖動（±1 rpm 量級，field 每次四捨五入的變化），譜線小一個量級以上 → 與「加速響、定速靜」一致。這是支持幀率音調假說的**一致性證據，不是證明**。
- **提高幀率 ≠ 降低譜線振幅**：譜線振幅與 T 無關，只是頻率變成 fs 的倍數，且階高 ΔV 變小。幀率提升的好處來自：（i）譜線頻率超出驅動器速度環/轉矩響應頻寬而被低通衰減（約 f_c/fs，f_c 未知）；（ii）移出耳朵最敏感頻段不確定。**CAN 匯流排成本**：標準 11-bit ID、8 byte 資料幀約 111 bit（未計填充，最壞約 +20%），500 kbit/s 下單幀 222 µs；兩軸 F5：500 Hz → 22% 負載、1 kHz → 44%、2 kHz → 89%；若每幀都回 3 byte 應答（`0x8C` 預設 XX=1,YY=1，約 71 bit），500 Hz → 36%、1 kHz → 73%、2 kHz 超過 100%。因此 >1 kHz 需要先關/減少回應（`0x8C`）或改 1 Mbit/s（`0x8A`=0x03）。
- **平滑主機端速度欄位無法移除階梯**：對斜坡做低通仍是斜坡，階高仍是 a·T；階梯來自「每幀一個整數速度欄位 + acc=0」，不是來自主機端雜訊。真正連續化只有兩條路：驅動器內部 ramp（nonzero acc，見 Q3）或更高的幀率。「同一速度欄位多幀不變」（降速度更新率）只會把譜線降頻到 fs/N 並加大階高，更糟。
- **音調來源辨別（診斷協定，推論）**：改 F5 幀率（500→250→1000 Hz）時：音調頻率隨幀率成比例 → 命令階梯；音調頻率 ≈ 3.33 × rpm Hz 且隨馬達轉速移動 → 換相/步頻；音調固定不動 → PWM 或結構共振。同時在固定 a 下掃 a（0.5×、1×、2×）量 SPL：階梯機制預期每加倍 +6 dB，換相機制則與 a 無關只與 rpm 有關。建議量測：手機/麥克風 + 頻譜儀（≥10 kHz 取樣），可加壓電接觸麥克風貼在馬達殼；IMU 52 Hz 不夠，若要用需 ≥ 4 kHz 的 FIFO 資料（LSM6DS3 最高約 6.66 kHz ODR，未於本次查證，須對照 datasheet）。
- 專案實測的 12–16% 原始速度漣波可能包含此階梯的低頻包絡，但那次讀回是 10 Hz 的 0x32，無法分辨 500 Hz 級譜線。

### Gaps
- 驅動器對 F5 速度欄位變更的內部行為（是否把 speed field 視為速度環參考的階躍、是否在新幀到達時重新規劃軌跡）：手冊未說明；只有專案對外部行為的建模。
- 驅動器速度環/轉矩環閉環頻寬（決定譜線是否被衰減）：未知，可由 0x32 速度對階躍命令的時域響應量測。
- 無任何針對 SERVO42D 在 500 Hz 串流下的聲學頻譜資料。

---

## Q3. 手冊對 F4/F5/F6、速度欄位、加速度參數（0 vs 1–255）怎麼說？內部斜坡如何平滑速度階梯？

### Takeaway
手冊明載：acc=0 無斜坡、直接以設定速度運行；acc≠0 時每 (256−acc)×50 µs 速度 ±1 RPM。對你的階梯（每幀 ±7 rpm），acc≥251 才能追上峰值加速度 3500 rpm/s，acc=251 的斜坡寬度約 1.75 ms，≈ 幀週期，理論上把譜線抑制 ~17 dB；但專案實測 acc=255 + 前饋仍會卡，表示 F5 的 acc 邏輯與串流有未知交互，不能直接採用。

### Cited Findings
- F5（0xF5）絕對座標運動：`[F5, speed_hi, speed_lo, acc, absAxis(int24), CRC]`，speed 0–3000 RPM，acc 0–255，須先設零點，**支援即時更新：運動中可再送 F5 立即改變速度與目標**。 — [手冊 05-motion-commands.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/05-motion-commands.md)
- F4 為相對座標、F6 為連續速度（`[F6, dir|speed_hi, speed_lo, acc, CRC]`，bit7 方向）；FD/FE 為脈衝相對/絕對。 — [手冊 05](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/05-motion-commands.md)
- 加速度：範圍 0–255；acc=0 = 無斜坡、立即變速；斜坡 `t2−t1 = (256−acc)×50 µs`，每步速度 ±1 RPM（`Vt2 = Vt1 ± 1`）；acc 越大加減速越快。 — [手冊 02](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/02-specs-and-modes.md)；[MKS RS485 V1.0.4 §6.1](https://cdck-file-uploads-europe1.s3.dualstack.eu-west-1.amazonaws.com/arduino/original/4X/7/c/a/7caec4ccbb32958a71405265190a30e0b9c3e590.pdf)（範例 acc=236, speed=3000，約 1 RPM/ms）
- 停止：acc≠0 減速停止，acc=0 立即停止（>1000 RPM 不建議）。 — [手冊 05](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/05-motion-commands.md)
- RS485 手冊 F5 條目（position mode 4）：「此模式 axis 誤差約 +15，建議以 64 細分執行」；F5 運動時依「設定的加速度與速度」到達座標。 — [MKS RS485 V1.0.4 §6.9](https://cdck-file-uploads-europe1.s3.dualstack.eu-west-1.amazonaws.com/arduino/original/4X/7/c/a/7caec4ccbb32958a71405265190a30e0b9c3e590.pdf)（CAN V1.0.9 轉錄無此註記，未驗證是否適用 CAN 版）
- 社群 issue #23：方向反轉時 F6 的 acc 被忽略，以最大加速度反向（RS485 範例，未回覆）；issue #33：F6 在 SR_vFOC/Close 累積「位置債」，負載消失後會衝刺補回（V1.0.9，未回覆）。 — [issue #23](https://github.com/makerbase-motor/MKS-SERVO42D-57D/issues/23)、[issue #33](https://github.com/makerbase-motor/MKS-SERVO42D-57D/issues/33)
- 專案實測：acc=255 搭配前饋仍會卡（驅動器斜坡邏輯與串流衝突），acc=0 為必要條件；舊做法 acc≠0 時，只要煞車距離超過一 tick 的前置量就提早減速。 — [專案實測 gimbal-motion-control-design.md、f5_feedforward.py](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-motion-control-design.md)

### Inferences
- **acc 對斜率對照（由手冊公式算）**：1 RPM / [(256−acc)·50 µs] → acc=255: 20000 rpm/s（7 rpm 階爬升 0.35 ms）；254: 10000（0.7 ms）；253: 6667（1.05 ms）；252: 5000（1.4 ms）；251: 4000（1.75 ms）；250: 3333（2.1 ms，追不上 3500 rpm/s 峰值，會落後）；240: 1250；200: 357；1: 78 rpm/s。
- **ramp 作為移動平均**：斜坡寬度 τ 的階梯等於對階梯做長 τ 的移動平均，譜線被 sinc(π·k·fs·τ) 衰減：τ=1.75 ms（acc=251）時 500/1000/1500 Hz 譜線約 −17/−18/−19 dB；τ=1.4 ms（acc=252）約 −8.7/−13/−27 dB；τ=T=2 ms 時為完全零點。注意 τ 隨階高 ΔV 比例變化（斜率固定），小階高時 τ 更短、衰減變小。
- **acc≠0 的衝突假說**（與專案觀察一致，但無法解釋 acc=255）：若驅動器 F5 是梯形規劃（以 acc 加速到 speed、以 acc 減速到目標），則需 `v_max/(2·a_acc) < 前置時間`，否則提早煞車。以 v=300 rpm、前置 30 ms：acc=251（4000 rpm/s）煞車等效 37.5 ms（超過，會卡）、acc=252 恰 30 ms、acc=253 22.5 ms、acc=255 7.5 ms（理論上不該卡）。**實測 acc=255 仍卡 → 此簡單模型不完整**，驅動器 F5 對重複更新的處理（可能每次重啟規劃，含從當前速度而非參考速度重新爬升）未知。需要在 Pan 上做 acc ∈ {0, 251, 252, 253, 255} × 固定軌跡的 A/B，用 0x32/0x31 與麥克風同步量。
- **細分與速度欄位解析度**：field 單位 = 16/subdivision RPM。16 細分 → 1 rpm；32 → 0.5 rpm；64 → 0.25 rpm（最大 field 3000 → 750 rpm）；256 → 0.0625 rpm（最大 187.5 rpm）。對峰值 7 rpm 階高沒影響，但可降低定速時 ±0.5 rpm 的量化抖動（降低定速階段譜線）。專案程式已用 `motor_subdivision` 換算（`f5_feedforward.py`），改細分需讀回 0x84 並確認速度上限不被壓縮。

### Gaps
- 手冊沒有描述 F5 在重複更新時的規劃重啟、停止距離計算、acc 作用到速度欄位或位置終點的細節；GitHub issue 沒有原廠回覆。
- 手冊未寫 F5 的 acc 是否限制「速度欄位階躍」（即 F5 內部是否以 acc 斜坡逼近新的 speed field）；上方 ramp 數字僅為手冊對 F6 與通用 acc 的字面套用。

---

## Q4. 影響噪音的驅動器參數與指令碼（0x82/0x83/0x84/0x89/0x9B/0x85/0x96/0x97…）及建議值

### Takeaway
最直接的靜音旋鈕：`0x83` 工作電流（SR_CLOSE 下固定輸出 Ma，負載輕時調低最有效）、`0x9B` 保持電流百分比、`0x82` 模式（SR_CLOSE vs SR_vFOC）、`0x89` 插補（預設開，保持開）、`0x84` 細分。PID（`0x96/0x97`）可降噪但官方警告危險，且 V1.0.9 有「寫入回報成功但讀回未變」的 issue，必須讀回驗證。官方沒有給任何「靜音建議值」。

### Cited Findings
- `0x82` 工作模式：0x00 CR_OPEN, 0x01 CR_CLOSE, 0x02 CR_vFOC（預設）, 0x03 SR_OPEN, 0x04 SR_CLOSE, 0x05 SR_vFOC；匯流排命令僅 SR_* 有效；最大轉速 OPEN 400 / CLOSE 1500 / vFOC 3000 RPM。 — [手冊 04](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/04-config-commands.md)、[02](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/02-specs-and-modes.md)
- `0x83` 工作電流：DLC=4 `[83, hi, lo, CRC]` 存入 flash；DLC=5 `[83, hi, lo, 00, CRC]` 不存（回應 status=2）；範圍 42D 0–3000 mA；不要直接設最大電流。選單檔位 200 mA 為階，預設 1600 mA（42D）。 — [手冊 04](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/04-config-commands.md)、[MKS RS485 V1.0.4 §Part3](https://cdck-file-uploads-europe1.s3.dualstack.eu-west-1.amazonaws.com/arduino/original/4X/7/c/a/7caec4ccbb32958a71405265190a30e0b9c3e590.pdf)
- `0x9B` 保持電流：`[9B, ratio, CRC]`，0x00=10% … 0x08=90%，預設 50%；僅 OPEN/CLOSE 有效、vFOC 無效。 — [手冊 04](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/04-config-commands.md)
- `0x84` 細分：`[84, micstep, CRC]`，1–256，建議 2 的冪（2/4/16/32/64）；選單預設 16；speed 欄位以 16/32/64 細分校正。 — [手冊 04](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/04-config-commands.md)、[05](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/05-motion-commands.md)
- `0x89` 細分插補（MPlyer）：`[89, enable, CRC]`，預設啟用；內部 256 細分插補，降低低速振動與噪音。 — [手冊 04](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/04-config-commands.md)
- `0x85` EN 腳位：0=低有效（預設）、1=高有效、2=Hold（永遠使能）；僅脈衝介面的硬體腳位；匯流排模式用 `0xF3` 使能。 — [手冊 04](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/04-config-commands.md)、[00-index](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/00-index.md)
- `0x96` vFOC PID：`[96,00,Kp,Ki]`、`[96,01,Kd,Kv]`，預設 Kp 220/Ki 100/Kd 270/Kv 320，範圍 0–1024；`0x97` CLOSE PID：Kp 200/Ki 80/Kd 250/Kv 300；讀回為 `[00,96,00]` `[00,96,01]`（CLOSE 用 97）。手冊警告「出廠已調校，調整須極度小心，以免損壞馬達」。 — [手冊 07](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/07-pid-tuning.md)
- Issue #41（2026-09-27）：V1.0.9、SR_vFOC 下寫 `96 00 00 6E 00 64`（Kp=110）回報成功，讀回仍為 220，重啟後也一樣；無回覆。Issue #26：使用者想為不同負載質量調 PID 與韌體升級，無回覆。 — [issue #41](https://github.com/makerbase-motor/MKS-SERVO42D-57D/issues/41)、[issue #26](https://github.com/makerbase-motor/MKS-SERVO42D-57D/issues/26)
- `0x8C` 從機回應：XX=0 完全不回；XX=1,YY=0 只回起始/失敗；XX=1,YY=1（預設）加完成回應。`0x8A` CAN 位元率：0=125K, 1=250K, 2=500K（預設）, 3=1M。 — [手冊 04](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/04-config-commands.md)
- 韌體版本記錄 V1.0.0–V1.0.9（2025-11），含 PID 設定功能；無任何版本說明提到降噪（僅讀到 README 摘要）。 — [MKS-SERVO42D-57D repo](https://github.com/makerbase-motor/MKS-SERVO42D-57D)
- 0x82 設定與 0x83（存檔形式）寫入即持久化（42D 文檔組無獨立 SAVE）；專案 2026-09-27 未做斷電驗證。 — [手冊 04](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/04-config-commands.md)、[專案 jitter 調查](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-low-speed-jitter-investigation.md)

### Inferences
- **「Ke」「response」「Kp Ki Kd」在 SERVO42D 對應**：手冊沒有 Ke 或獨立「response」旋鈕；等價物為位置環 Kp/Ki/Kd 與速度環 Kv（`0x96/0x97`）。位置環輸出是目標速度、速度環輸出是目標電流，因此 Kv 越大 → 量化與命令階躍被放大成電流尖峰越大（Machine Design 的「速度環 P 增益放大解析度噪音」）；Kd 過大 → 抖動（PMD）。若要試，先用 `0x97` 小步降 Kd 與 Kv（例如各 −20%），**每次寫入後必須讀回比對**（issue #41）；`0x96` 在 vFOC 的寫入可能無效。
- **SR_CLOSE 的電流固定 Ma 是靜音首選調整對象**：輕載雲台用 1600 mA 預設可能遠超需要。建議用 `0x83` 的 DLC=5 不存檔形式從 1600 逐步降（例如 1200 → 800 → 600 mA），每步量測追隨誤差（`0x39`）與噪音；磁力 ∝ I²，電流減半磁性噪音理論降約 12 dB（推論，非 SERVO42D 實測）；代價是可用轉矩、堵轉風險與位置追隨誤差增加，須保留加速時的轉矩餘量（`T_peak ≈ J_tot·a`，Q1）。同理 `0x9B` 降到 20–30% 可降低靜止時的嗡鳴。
- **SR_vFOC 重評估**：理論上 vFOC 的自適應電流可降低平均電流與靜態噪音，但專案已實測它在低速速度波動 4–9 倍於 SR_CLOSE，且 issue #16 同向。不建議為降噪切回 vFOC，除非用 PID 讀回驗證能調出較好的低速。
- **`0x85` Hold 與 En**：Hold 只影響「是否永遠使能」，不影響加速噪音；匯流排使用 `0xF3`。
- **細分選擇**：維持 16/32/64（手冊校正範圍）；F5 在 RS485 手冊建議 64 細分（可能影響 +15 的 axis 誤差，與噪音關係未知）。插補（`0x89`）維持預設開啟。

### Gaps
- SERVO42D 官方沒有「靜音設定」或建議電流值；無 PWM 頻率、衰減模式可調項。
- `0x96/0x97` 的 Kp/Ki/Kd/Kv 各自對應哪個環節的單位與增益尺度、響應頻寬：手冊未提供；issue #41 顯示 vFOC 寫入可能不生效，CLOSE（0x97）是否生效未知。
- 「Ke」「response」旋鈕在 42D CAN 手冊中不存在（可能是其他品牌用語）。

---

## Q5. 有驗證過的緩解手段？主機端（更高更新率、子幀插補、平滑速度欄位、nonzero acc）與驅動器端

### Takeaway
有文獻支持的通用手段：限制加速度與 jerk、降低電流與增益、避開共振、提高 PWM/插補、提高回授解析度。**針對 F5 幀率階梯，沒有外部驗證過的 SERVO42D 方案**，以下排序是依第一原理與專案證據，需用 Q2 的診斷協定先確認音調來源，再逐項 A/B。

### Cited Findings
- 限制 jerk 的 S 曲線減少可聞噪音與振動（定性）；多家運動控制廠商一致。 — [Zaber](https://www.zaber.com/articles/jerk-control)
- 降低 D 項與 P 增益、使用加速/保持兩組參數、調整取樣時間、biquad 陷波、死區濾波、降低電流環增益、提高 PWM 頻率、確認電流過零平滑、換成機械更硬的連結。 — [PMD](https://info.pmdcorp.com/hubfs/Resources/Articles%20and%20Papers/Servo-Motor-Noise-and-How-To-Solve-It-PMDCorp.pdf)
- 提高細分可把步頻推到共振之上，阻尼器可吸收共振；低衰減漣波的電流調節與 30–50 kHz 斬波可降低電氣噪音，TI 稱最多約 10 dB。 — [TI SLVAES8A](https://www.ti.com/lit/pdf/slvaes8)
- 提高回授解析度、濾波、降低增益是處理速度環量化噪音的三種方法。 — [Machine Design](https://www.machinedesign.com/automation-iiot/article/21834628/tuning-out-noise)
- 專案已驗證：F5 前饋 + acc=0 + 前置 ≥30 ms + 獨立 SCHED_FIFO pacer，把 500 Hz 的 10–40 Hz 頓挫降到 2–5%；前置 20 ms 的重播測試與規律幀相同。 — [專案實測 gimbal-motion-control-design.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-motion-control-design.md)

### Inferences
依預期效益/成本排序（皆為推論）：
1. **先診斷**：幀率掃描（250/500/1000 Hz）+ 速度掃描 + a 掃描（Q2 協定）。成本低，決定後續方向。
2. **降低 a 與 jerk（主機端，必然有效）**：譜線振幅 ∝ ā；SPL 理論每降 50% −6 dB。若任務允許，對 T_ref 做更長時間或對規劃 jerk 上限（目前 80°/s³ 預設）更保守，這是唯一不依賴驅動器內部行為的辦法。
3. **降低 Ma 與 HoldMa（驅動器端，`0x83` DLC=5 不存檔試驗，`0x9B`）**：同時降低磁性/PWM 噪音與各種瞬態；以 `0x39` 位置誤差與 `0x3E` 堵轉狀態監控。
4. **非零 acc 的 A/B（`F5` acc = 251/252/253）**：理論上可把幀率譜線降 17–27 dB，但專案已觀察 acc=255 卡頓，需要實測確認；若在 Pan 無法使用，改以 F6 速度模式做 ramp 測試並比較噪音。
5. **提高幀率到 1 kHz**：譜線頻率升至 1 kHz 倍頻，若驅動器頻寬 <1 kHz 則被衰減；需先把 `0x8C` 設為 XX=1,YY=0 或 0 降低回應流量（500 kbit/s 下 1 kHz × 2 軸 + 回應約 73%），或 `0x8A`→1M（CANable/SLCAN 與 Pi 串口吞吐須先驗證）。專案 200 Hz 時已有 16–18 次 deadline miss，Pi 端 pacer 的 1 kHz 可行性未驗證。
6. **細分提高到 32/64（`0x84`）**：降低定速量化抖動（field 單位 0.5/0.25 rpm）；須同步更新 `motor_subdivision` 並確認速度上限（64 細分最高 750 rpm）。
7. **PID 微調（`0x97` Kd、Kv 下調）**：最後手段；必須讀回驗證，官方警告風險。
8. **機械面**：Pan 6:1、Tilt 4:1 的齒輪背隙/柔性會把脈衝轉矩轉換成敲擊聲；皮帶/齒輪預壓、阻尼、安裝座剛性是 TI 與 PMD 共同建議（數量未知）。

### Gaps
- 沒有 SERVO42D 上任何降噪設定的公開驗證結果；以上建議值沒有外部量化證據。
- 沒找到「主機端平滑速度欄位」或「亞幀插補」在同類 CAN 閉環步進的文獻驗證；結論來自 Q2 的頻譜推導。
- 沒有 Pan/Tilt 實機的聲學量測、馬達端麥克風資料、結構共振頻率表（可用敲擊測試或掃頻取得）。
- 未能開啟的來源：Polimi 論文全文、control.com、Sercos/industrialmonitordirect（403）、ADI AN-015（逾時，僅有搜尋摘錄）。
