# Pan 軸無限（連續）旋轉：SERVO42D 0xF5 串流的協定與軟體影響（研究筆記，2026-10-09）

範圍與慣例：
- 「手冊事實」= 本 repo 的 SERVO42D 手冊整理（docs/servo42d，來源 MKS SERVO42&57D_CAN User Manual V1.0.9，見 [00-index.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/00-index.md#L6)）。注意：這是整理版，不是原始 PDF；原始手冊本次未取得。
- 「程式事實」= 本 repo 目前程式（僅讀取、未修改）。「推論」= 我的判斷，未經實機驗證。
- 常數：16384 counts/馬達轉；Pan 6:1，故 98304 counts/平台一圈 = 273.0667 counts/° = 0.003662 °/count；Pan 平台 °/s 在數值上恰等於馬達 RPM（6/6）。
- 所有「時間」表格由 `uv run python` 以上述常數算出（見 Q1）。

---

## Q1. 0xF5 的 signed 24-bit 座標：範圍、單位、飽和圈數、溢位行為、連續轉動可撐多久

### Takeaway
F5/F4 的座標欄位是 int24，範圍 -8388607..+8388607 counts（16384 counts/馬達轉），Pan 6:1 時單側僅 ±85.33 平台圈（±30720°），整段 170.7 圈；手冊對超出範圍的行為完全沒寫，本 repo 的 host 端 builder 會直接拒絕（不 wrap），所以無限旋轉在 F5 路徑上「必須」週期性 rebase（0x92）或改走 F6。以 30°/s 持續單向轉，從 0 起算約 17 分鐘（1024 s）就飽和。

### Cited Findings
- F5 封包 `[F5, speed_hi, speed_lo, acc, absAxis(int24), CRC]`，speed uint16 0–3000，absAxis int24 範圍 -8388607 ~ +8388607；須先設零點（0x92/0x91）；支援運動中即時更新目標與速度 — [05-motion-commands.md L90-100](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/05-motion-commands.md#L90)
- F4 相對座標同樣 int24 ±8388607；FE 絕對脈衝同樣 int24（脈衝，非 encoder counts） — [05-motion-commands.md L59-86](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/05-motion-commands.md#L59)
- 範例 `F5 02 58 02 FF C0 00` 表示座標 -0x4000，即負值為 24 位元二補數 — [05-motion-commands.md L99-100](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/05-motion-commands.md#L99)
- 座標單位 = 累計多圈 encoder 值，16384 counts（0x4000）/圈，可由 0x31 讀取 — [05-motion-commands.md L76-78](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/05-motion-commands.md#L76)、[01-protocol.md「Unit Conversions」](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/01-protocol.md)
- 手冊中沒有任何一處說明超出 ±8388607 時驅動器的行為（拒絕／截斷／wrap／回 status 0）。僅有回覆 status 0=fail 的通用定義 — [05-motion-commands.md L104-109](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/05-motion-commands.md#L104)；程式事實：本專案 motion command 皆關閉 ACK（0x8C=none），故連 status 0 也看不到 — [gimbal-can.md L81-93](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-can.md#L81)
- 程式事實：host 端 F5 builder 對 `counts` 不在 `-(1<<23) < counts < (1<<23)` 直接 `ValueError`，不做 `& 0xFFFFFF` 靜默 wrap — [gimbal_can.py L360-366](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/gimbal_can.py#L360)（遮罩 `counts & 0xFFFFFF` 僅在檢查後才做）
- 程式事實：串流路徑對「目前點」與「lead 點」皆檢查可表示性，失敗時軸進 fault（`state.fail("F5 target exceeds the signed 24-bit coordinate range")`）— [motion_runtime.py L785-805](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/motion_runtime.py#L785)；多點路徑與 latest-wins 規劃在 admission 時就拒絕 — [coordinated_path_planning.py L75-86, L151-162](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/coordinated_path_planning.py#L75)
- 程式事實：`f5_relative_platform_degree_range()` 以整數度回傳參考點兩側的可表示範圍；capture 時對 min/max 端點檢查 — [position_coordinates.py L86-113](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/position_coordinates.py#L86)、[motion_runtime.py L505-521](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/motion_runtime.py#L505)
- 0x31/0x35 回傳為 int48（程式 `_decode_signed_48` 讀 data[1:7]）；手冊稱 0x31 與 0x35 同為「MCU 軟體累積值」 — [03-read-commands.md L31-52](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/03-read-commands.md#L31)、[gimbal_can.py L256-274](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/gimbal_can.py#L256)
- 手冊明載：MCU 的多圈累積在斷電後遺失 — [03-read-commands.md L7](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/03-read-commands.md#L7)；repo 文件同樣聲明 carry／0x35 不跨斷電 — [gimbal-can.md L216-219](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-can.md#L216)
- 程式事實：Pan 預設軟體包絡 ±90°（`GIMBAL_PAN_MINIMUM/MAXIMUM_ANGLE_DEG`），面板／實機測試另限 ±60° — [motion_axis_profiles.py L216-227](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/motion_axis_profiles.py#L216)、[web/v2/motor/pose.mjs L6-7](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/web/v2/motor/pose.mjs#L6)、[web/gimbal_panel.html L65](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/web/gimbal_panel.html#L65)

### Inferences（含計算）
- 單側最大 8388607 counts = 511.9999 馬達轉 = 85.333 平台圈 = 30719.996°（參考點恰為 0 時；整數度版本 ±30719°）。整段跨度 170.67 平台圈。若 24 位元被 wrap（例如 8388608 → -8388608），目標會瞬間跳 2^24 counts = 170.67 平台圈，不是「環繞到同一方位」——因為座標是累計值不是角度。
- 實際可用餘裕 = 8388607 − |reference| − lead 量（lead = max(2 個週期, 30 ms) × 速度）。若 capture 時 0x31 已偏離 0（例如先前用 F6 連續轉過，0x31 可達 int48 而不受 F5 欄位限制），餘裕可為負：F5 完全無法定址，必須先 0x92。
- 連續單向旋轉從 reference≈0 起算到 F5 飽和所需時間（platform，Pan 6:1；表為單側，整段再 ×2）：

  | 平台角速度 | 單側飽和時間 | 整段 (±) 跨度時間 |
  |---|---|---|
  | 1 °/s | 512 min | 1024 min |
  | 6 °/s | 85.3 min | 170.7 min |
  | 10 °/s | 51.2 min | 102.4 min |
  | 30 °/s | 17.1 min | 34.1 min |
  | 60 °/s | 8.5 min | 17.1 min |
  | 90 °/s | 5.7 min | 11.4 min |
  | 180 °/s | 2.8 min | 5.7 min |
  | 360 °/s | 85.3 s | 2.8 min |
  | 720 °/s | 42.7 s | 1.4 min |

  公式：t = 30720° / ω。實務上需扣掉 lead 與安全邊界（建議在 50–70% 容量處就 rebase）。
- 追蹤（非單向）工作負載的座標是隨機漫步：累計不一定單調成長，但「無上限旋轉」意味沒有物理止擋把它拉回，仍須有 rebase 機制。
- 0x31/0x35 為 int48：2^47 counts = 約 14.3 億平台圈，實務上不會 overflow；但這是「協定欄位寬度」，MCU 內部累加器實際寬度手冊未載（見 Gaps）。
- 若 MCU 內部 raw 累加器只有 32 位元（純推測），在 3000 rpm 下約 2621 s（43.7 min）、在 360 °/s 平台速度（360 rpm）下約 6.1 小時溢位。這是低成本可實測的風險（見 Q6 測試 H）。

### Gaps
- 驅動器收到超出 int24 或超出內部座標限制的目標時的真實行為（無手冊、無 repo 實測；host 端目前保證不會送出）。
- FE（絕對脈衝，16 細分 3200 pulses/轉 → 同為 int24 時可達約 437 平台圈單側）是否支援即時更新、是否同樣吃 0x92 零點、細分改變時是否仍等價：手冊未說明；僅作備選，未評估。
- 原始 MKS PDF 與韌體原始碼本次未取得；第三方 ESP32 函式庫 [TheSpaceEgg/MKSServoCAN](https://github.com/TheSpaceEgg/MKSServoCAN) 只列 0x92/0x31/0x35/0xFE，沒有 F5 範圍或 overflow 說明（WebFetch 摘要）。

---

## Q2. 不歸位、不產生動作突跳的 rebase：0x92、靜止程序、移動中可行性、0x31/0x35 在 wrap/rebase 的表現與 carry 陷阱

### Takeaway
手冊只保證：0x92「立即」把當前位置設為座標零點，0x31 重置為 0、0x35 不變。手冊完全沒說驅動器內部「已在執行的 F5 目標／保持目標」是否隨零點一起平移，因此「移動中或保持中 0x92」是否產生突跳是未知；唯一可由手冊與 repo 現有行為支持的安全做法是「靜止後 rebase」，並在 bench 驗證後才考慮「熱 rebase」。

### Cited Findings
- 0x92：DLC=2 `[92, CRC]`，回覆 `[92, status, CRC]`（1=成功），「Sets current position as coordinate zero point immediately」；歸類為低精度的直接設零 — [08-homing-zeroing.md L9, L25-32](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/08-homing-zeroing.md#L25)
- 0x31「受 0x92 影響：0x92 後此值重置為 0」；0x35「與 0x31 相同的 MCU 軟體累積值，但不受 0x92 影響」，用途「自行管理零點」 — [03-read-commands.md L31-52](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/03-read-commands.md#L31)
- F4/F5/FE 座標模式須先設零點（0x92 或 0x91） — [05-motion-commands.md L10, L62, L95](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/05-motion-commands.md#L10)
- 0x30 回傳 `carry(int32)` + `value(uint16, 0..0x3FFF)`，組合座標 = carry×0x4000 + value；value 由 0x3FFF→0 時 carry+=1。手冊內部不一致：0x30 範例寫「one turn CCW → +0x4000」，而 0x31/0x35 段寫「CW +0x4000/圈、CCW −0x4000/圈」；0x32 則 CCW 為正速度 — [03-read-commands.md L12-39](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/03-read-commands.md#L12)。程式事實：repo 以 `F6_RPM_TO_COORDINATE_DIRECTION = -1`（0x32 正速度對應座標遞減）處理，與 0x31 的敘述一致 — [position_feedback.py L13](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/position_feedback.py#L13)
- 程式事實：現行「位置參考」一律由當下 0x31 建立，設計上「絕不暗中送 0x92」；測試明確斷言 capture 不得送 0x92 — [motion_runtime.py L1-6](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/motion_runtime.py#L1)、[tests/test_control_safety.py L251](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/tests/test_control_safety.py#L251)
- 程式事實：既有 `zero()`（0x92）僅在「該軸沒有 position reference」且馬達供電開啟時允許；先讀 0x31、送 0x92、再讀 0x31，ack 缺失則回報 `zero_command_outcome_unknown` — [tools/gimbal_control_api.py L4551-4598](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/tools/gimbal_control_api.py#L4551)
- 程式事實：F5 定時子程序對「非唯讀」relay 幀（0x00、0x01、0x30–0x3F 以外，故含 0x92）會先 fence 該節點已排入的串流幀，docstring 明言涵蓋「stop, disable or zeroing frame」，避免零點幀之後又出現舊座標系的串流目標；同 CAN ID 的幀在線上是單一全序 — [f5_pacer.py L12-27, L83, L156-165](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/f5_pacer.py#L12)；規劃提前量 20 ms — [f5_pacer.py L58-63](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/f5_pacer.py#L58)
- 程式事實：驅動器在 `F3 enable` 後會「短暫自行回位」，立刻擷取 reference 會抓到移動中座標，需等約 5 s — [gimbal-motion-control-design.md L162](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-motion-control-design.md#L162)。這是「驅動器持有跨命令的內部目標」的間接證據。
- 程式事實：F5 feedforward follower 在 host 側用 counts 建模驅動器內部參考（`_position`/`_target`），只有 `reset()` 與 `note_stationary_target()`，沒有平移（rebase）方法 — [f5_feedforward.py L87-110](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/f5_feedforward.py#L87)
- 程式事實：現行 0x35 只用於相鄰 count 差分估速度／遙測；文件明言 0x35 與 0x31「沒有已知偏移」，不參與位置誤差、到位或 settle — [gimbal-can.md L135](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-can.md#L135)、[position_feedback.py L36-75](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/position_feedback.py#L36)
- 手冊：0x9D 位置超差保護（誤差>門檻持續一段時間 → 馬達解鎖、軸釋放，28000=360°）與 0x98 心跳保護（逾時無指令自動停止，預設關閉）；程式事實：repo 內未使用 0x98/0x9D/0x95（grep 無命中） — [09-protection.md L5-12, L40-65](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/09-protection.md#L40)
- 0xF1 可讀運行狀態（1=Stopped…），0x32 讀即時 RPM — [06-bus-control.md L5-22](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/06-bus-control.md#L5)
- 0x41 reset/restart「不修改配置參數」（未說明是否清除累積值）— [12-errors-recovery.md L39-43](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/12-errors-recovery.md#L39)

### Inferences
- 「0x35 不受 0x92 影響、0x31 受影響」符合「驅動器維護一個 raw 累加器，座標 = raw − zero_offset」的架構；若位置迴路目標存的是 raw 域（= 座標 + zero_offset），則靜止時 0x92 完全無動作；若目標存的是座標域，0x92 會使「舊目標」與「新座標」差一個 zero_offset，驅動器會以 speed 欄位速度去追，最壞可轉數百馬達圈。兩種都與手冊字面相容，**必須 bench 區分**；在未驗證前，任何「帶著未完成目標的 0x92」都視為危險。
- 靜止 rebase 的安全程序（建議）：①停止串流（pacer fence 已自動處理 0x92 前的排隊幀）；F5 stop（acc≠0）或軌跡自然 settle；②以 0x32=0（連續 N 次）+ 0xF1=1 + 0x31 連續讀值變化 <ε 確認真靜止；③讀 0x31=A、0x35=B；④送 0x92，等 ack（status=1）；⑤讀 0x31 應≈0（容許數 counts 量化），讀 0x35 應≈B（差 <ε），否則視為異常（outcome unknown，不再重試，保持停止）；⑥立刻送一筆 F5「目標=讀回的 0x31」(no-op) 並確認 0x32/0x35 無位移——repo 的 sweep runtime 已有此模式 — [gimbal_sweep_runtime.py L1072-1100](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/gimbal_sweep_runtime.py#L1072)；⑦記錄 `offset = B' − C'`（0x35−0x31）新值，並遞增 reference epoch（position_stream 已有 `reference_id/epoch` 概念，見 [position_stream_intent.py](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/position_stream_intent.py)）。
- 維持角度連續：不要讓 planner 角度跟著 reference 歸零而丟失方位。建議 runtime 維護 `azimuth_zero_offset_deg`：rebase 時 `offset += planner_position`，planner 以 0 重新開始（靜止時 velocity=0，無連續性問題）；對外方位 = wrap(offset + planner_position)。
- 移動中「熱 rebase」（不停機）若 bench 證實 0x92 不影響未完成目標（raw 域模型成立），流程為：送 0x92（pacer 自動 fence 舊座標幀）→ follower 模型 `shift(−r)`（需新增）→ 之後的幀用新參考；因為同 CAN ID 全序，驅動器不會同時看見兩種座標系的幀。風險點：0x92 與驅動器位置迴路的時間原子性（手冊只寫 immediately）、0x31 auto-return（repo 實測用 2 ms）串流在 rebase 瞬間會有一個 −r 的不連續，所有消費者（速度估計、端點修正、settle）必須用 epoch 或只用 0x35 差分。
- 熱 rebase 的安全網：啟用 0x9D 位置超差保護（誤差門檻遠小於 360°，例如 20–30°）可在座標系突跳時讓驅動器自行卸力，但代價是使用中斷與軸釋放（camera 負載可能下墜／自轉），僅作 bench 階段的保險，不是設計。
- carry/overflow 陷阱清單：(a) 把 0x31 當作角度做 `% 16384` 或 `% 98304` 是錯的，0x31 是累計；角度應由「0x35 差分 + 已知基準 offset」做 `math.remainder`；(b) 0x30 的 value 單圈只有馬達軸 14 bit，Pan 6:1 下對應 60° 平台角，單憑 0x30 無法得知平台方位（6 重模糊）；(c) 在 0x92 前後混用 0x31 與 0x35 做差會產生 ±r 的假位移；(d) CCW/CW 正負號：手冊 0x30 範例與 0x31 段落相反，repo 以 0x31 為準，跨命令比對時要一致；(e) 0x92 的 ack 若遺失，不可盲目重試（outcome unknown），先讀 0x31；(f) 0x92 後 host 內所有以舊 0x31 為基準的緩存（reference_coordinate_counts、follower 模型、F5 pacer 排隊幀、endpoint 修正的上一個 sample）都要作廢。
- 不 rebase 也能避免 F5 飽和的唯一方式是不用 F5（見 Q3）。軟體位移（只在 host 把 reference 平移）無效，因為 F5 的欄位是驅動器座標而非 host 座標。

### Gaps
- 0x92 在「保持中（有未完成目標）」「F5 串流中」「F6 速度模式中」三種狀態下，對驅動器內部目標與運動的實際影響：手冊與 repo 皆無資料；需 bench。
- 0x92 的實際延遲、是否寫入 flash（若寫 flash，頻繁 rebase 有壽命顧慮；手冊僅在 42ES 說明持久化規則，42D 說「寫即生效/即存」於歸零參數，見 [08-homing-zeroing.md L5-7](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/08-homing-zeroing.md#L5)，但 0x92 是否算「歸零參數」未明）。
- 0x92 是否同時改變 0x30 的 carry、0x39 位置誤差、0x3B 歸零狀態：手冊未述。
- 0x41 restart 是否清除 0x35 累積：未述。
- 多圈 carry 在整數邊界（int32 carry、int48 合成值）的 MCU 實作細節：手冊未述，未找到第三方回報。

---

## Q3. 連續巡航／追蹤的指令選擇：F6 速度、串流 F5 滾動參考、F4 相對；對平順度、位置真值漂移、停止與限位安全的影響；專案現況

### Takeaway
專案目前把「巡航」與「追蹤」都實作成 planner 積分出位置再用 F5 串流（F6 只用在手動速度租約），所以 Pan 一旦變成無界就同時撞上 int24 與 reference 前提。建議混合架構：有界／定位類動作續用 F5（平順度已有量測依據），無限巡航改用 F6 並以 0x35 整數累計作位置真值，進出 F6 時在靜止或 F6 狀態下 rebase；F4 不建議。

### Cited Findings
- F6：`[F6, dir|speed_hi, speed_lo, acc, CRC]`，bit7 方向、speed 12 位元 0–3000 RPM、acc 0–255；acc=0 無斜坡（>1000 RPM 不建議立即停）；停止形式 `[F6,0,0,acc]`；每 RPM 步長 `(256−acc)×50 µs`；其他細分時 `actual_RPM = speed×16/subdivision` — [05-motion-commands.md L25-47](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/05-motion-commands.md#L25)、[02-specs-and-modes.md L45-56](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/02-specs-and-modes.md#L45)
- 最大轉速依模式：SR_OPEN 400、SR_CLOSE 1500、SR_vFOC 3000 RPM — [02-specs-and-modes.md L30-40](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/02-specs-and-modes.md#L30)
- F5 可即時更新目標與速度 — [05-motion-commands.md L97](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/05-motion-commands.md#L97)；F5 的 speed 欄位是驅動器內部參考的移動速度而非上限，舊做法 100 Hz 速度漣波達規劃峰值 106%（Pan），改用速度前饋（目標=planner 位置 + lead、速度=剛好抵達、acc=0）後 500 Hz 下 12–16% raw／2–5%（10–40 Hz）— [f5_feedforward.py L1-35](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/f5_feedforward.py#L1)、[gimbal-motion-control-design.md L76-84](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-motion-control-design.md#L76)
- F5 串流到「定時子程序」（SCHED_FIFO 30，2 ms deadline 最大 19 µs）並提前 20 ms 規劃以吸收 API 停頓 — [f5_pacer.py L12-20, L58-63](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/f5_pacer.py#L12)
- 程式事實：`MotionMode` 有 ANGLE/CRUISE/TRACK/STOP；CRUISE 在 planner 內以五次速度曲線積分成位置 reference，`_cruise_speed_before_soft_limit` 只在有 min/max 時才在接近軟限位前降速為 0（無界軸直接略過）— [motion_types.py L11-16](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/motion_types.py#L11)、[axis_planner.py L67-98, L228-248](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/axis_planner.py#L67)
- 程式事實：`AxisLimits` 允許 min/max 同為 None（成對規則），planner 的 `validate_angle`／`_segment_fits` 對 None 略過 — [motion_types.py L31-47](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/motion_types.py#L31)；但 `PlannedMotionRuntime.capture_reference` 若 limits 皆 None 就改用 `_f5_relative_range`（錯誤訊息還寫死 "Tilt"），Tilt 目前就是這條路徑（4:1，預設無角度包絡，由 F5 可表示範圍推導） — [motion_runtime.py L478-498, L543-548](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/motion_runtime.py#L478)、[motion_axis_profiles.py L254-262](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/motion_axis_profiles.py#L254)
- 程式事實：手動速度模式（F6）已存在：速度租約 1.5 s、網頁 0.5 s 續租、watchdog 0.2 s 檢查、租約逾時先送無 ACK 的 F6 零速並用 0x32 驗證；F6 欄位只收整數 RPM，量化一次，非零請求量化後為零會拒絕；Pan 1 RPM = 1 °/s 平台速度（一檔 1°/s）— [gimbal-can.md L186-210](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-can.md#L186)、[motion_runtime.py L395-402（f5 資訊 one_rpm_step_platform_dps）](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/motion_runtime.py#L395)
- 程式事實：F6→F5 交接已存在：`capture_reference(speed_rpm=…)` 以測得速度為 planner 初速（上限 = profile.max_velocity），不停機；進入 position 模式時軸必須已釋放速度、而 speed/zero/CAN-enable 控制在有 reference 時被阻擋 — [motion_runtime.py L522-532](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/motion_runtime.py#L522)、[tools/gimbal_control_api.py L1013](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/tools/gimbal_control_api.py#L1013)
- 程式事實：位置串流（`position_stream_*`）的 F5 mapping 要求 profile 有 soft limits，否則回 `SOFT_LIMITS_UNCONFIGURED`；且輸入角度被視為「unwrapped software-axis coordinates」，濾波器有 `max_input_delta_degrees` 跳變拒絕 — [position_stream_f5_mapping.py L160-176](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/position_stream_f5_mapping.py#L160)、[position_stream_intent.py L1-8](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/position_stream_intent.py#L1)、[position_stream_filter.py](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/position_stream_filter.py)
- 程式事實：F6 路徑的安全依賴 host 端租約與 watchdog；CAN 斷線時 host 的零速命令到不了馬達。手冊提供驅動器端心跳保護 0x98，repo 未使用 — [09-protection.md L58-65](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/09-protection.md#L58)、grep 結果（src/tools 無 0x98）

### Inferences
- F6：優點是完全沒有座標上限（驅動器速度環自己運行），沒有 int24 問題，且 0x35/0x31（int48）仍在累積，位置真值不漂移（只要不斷電）；缺點是 (a) 速度解析度 = 1 RPM = 1 °/s（Pan），低速追蹤太粗——但手冊允許用細分換算：`actual_rpm = field×16/subdiv`，細分 256 時 field 步長 = 0.0625 RPM = 0.0625 °/s，代價是上限降為 3000×16/256 = 187.5 RPM（Pan 187.5 °/s），需 bench 驗證 F6 是否同樣遵循此換算；(b) 與 F5 前饋串流的平順度未做 A/B；(c) 沒有位置終點，「停在某方位」需交接成 F5 hold 或自行用 0x35 閉環。
- F5 滾動參考（rolling reference）：把 planner 位置視為無界，每 tick 送 reference + wrapped 偏移會破壞 F5 絕對座標連續性（驅動器看到的座標是累計，不是角度），所以「滾動」只能靠 rebase 實現；若 hot rebase 可行，F5 滾動可保有現有前饋平順度與 pacer 基礎設施，且 reference 持續接近 0，飽和風險消失；若不可行，必須在串流中插入短暫停頓（停止→靜止 rebase→重啟，約數百 ms 到 1 s，含 settle 判定），對連續追蹤不可接受，應改 F6。
- F4 相對移動：座標無累計上限問題（delta 才受 int24 限制），但手冊未定義「relative to what」（實際位置？驅動器內部目標？），範例 current=0x8000 +0x4000 → 0xC000 對應實際位置語意；若以實際位置為基準，100–500 Hz 串流每筆 delta 都從「落後的實際位置」出發，會產生追不上的累積誤差，必須加閉環；且已量測的前饋模型是為 F5 絕對目標設計。不建議作為主要路徑，除非 bench 證明 F4 目標是相對於驅動器內部參考。
- 位置真值：F5 路徑下，真值以 reference(0x31) + planner 為準（驅動器內部參考即目標），0x35 做遙測；F6 路徑下 planner 不再擁有位置，應以 0x35（int48，不受 0x92 影響）為單一真值：`azimuth = wrap(base_azimuth + (raw35 − raw35_at_base)×360/98304)`；rebase 時 `base` 不需更新（0x35 不變），這是 0x35 做為真值最大的好處——**把 0x92 只當作 F5 欄位對齊手段，不當方位來源**。
- 停止／限位安全：無限 Pan 沒有物理止擋時，「軟限位」不再保護機構（只保護 F5 欄位餘裕與使用者政策）。F5 飽和 → axis fault → 逐軸送 F6 0 停止（以現行 fault 路徑，見 [gimbal-motion-control-design.md L96](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-motion-control-design.md#L96)），這是「撞牆式」停止；應改為「餘裕預警（到 70% 預約 rebase、到 90% 強制減速至靜止 rebase）」而非等 fault。F6 巡航的停止由 acc≠0 的 F6 零速完成；>1000 RPM 不建議立即停（手冊），Pan 即 >1000°/s。
- 建議以手冊的 0x98 心跳保護補足 F6 巡航在 CAN 斷續（滑環）時的失控風險；0x98 一旦啟用，所有不送指令的靜止階段也會觸發停止（只是停止，馬達本來就靜止），但 F3 保持力矩是否受影響、F5 hold 的 keepalive（repo 現有 POSITION_KEEPALIVE_SECONDS=0.5）是否滿足心跳，須 bench；注意心跳是否「卸力」手冊未說，只說 "stops automatically"。

### Gaps
- F6 與 F5 前饋串流的平順度 A/B 在本 repo 無數據（設計文件列為待做，見 [gimbal-motion-control-design.md L102-105](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-motion-control-design.md#L102)）。
- F6 在高細分下的速度換算是否與 F5 一致：手冊僅一般性敘述，未對 F6 單獨驗證。
- 0x98 觸發後的精確行為（減速或立即？是否保持力矩？）手冊未述。
- 位置真值用 0x35 時，0x35 輪詢／auto-return 在滑環環境的可靠度（見 Q5）。

---

## Q4. 無限旋轉軸的 planner 語意：最短路徑／wrap、target mod 360、跨越 wrap 的速度連續性、纜線扭轉假設消失

### Takeaway
planner 與 F5 座標層本來就在「unwrapped 角度」上運作，所以速度連續性天然成立；wrap 只應存在於 I/O 邊界（使用者輸入的方位與顯示）。需新增的是邊界轉換（最短路徑選取、方位 offset）以及移除/改寫所有假設「Pan 有界」的檢查。

### Cited Findings
- 程式事實：planner 全程使用實數 unwrapped 角度（位置、速度、加速度、jerk 的七次多項式 / S 曲線），無 modulo — [axis_planner.py 全檔](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/axis_planner.py)；位置串流契約明載角度為 unwrapped software-axis coordinates — [position_stream_intent.py L3](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/position_stream_intent.py#L3)
- 程式事實：路徑時間縮放使用「unwrapped Pan/Tilt 座標」，full turn 與多圈 Tilt 被保留（不 wrap）；`great_circle_distance_radians` 與 `_canonical_spherical_angles` 才做 `math.remainder(…,360)` 與極點歸一，且極點時 pan 無作用 — [pointing_geometry.py L10-14, L49-67, L88-100, L497-510](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/pointing_geometry.py#L88)；`coordinate_model: …unwrapped_pan_tilt` — [operator_motion_path.py L52](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/operator_motion_path.py#L52)、[motion_study_metrics.py L94-121](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/motion_study_metrics.py#L94)
- 程式事實：球極純 Pan 旋轉（單位球路徑長為零但馬達座標變動）會回報 blocked，不套用替代尺度 — [gimbal-motion-control-design.md L146-147](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-motion-control-design.md#L146)
- 程式事實：靜態目標要通過 `limits.validate_angle(target)`（超出軟限位直接 ValueError）— [motion_runtime.py L551-582](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/motion_runtime.py#L551)；多點路徑線性插值各軸 unwrapped 座標（協調 planner）— [coordinated_path_planning.py L40-90](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/coordinated_path_planning.py#L40)
- 程式事實：sine sweep 實驗要求 `|θ_center| + A + 偏差 + 5° ≤ 90°` — [gimbal-sine-sweep-protocol.md L35](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-sine-sweep-protocol.md#L35)（實驗專用，獨立於本題的連續模式）
- 程式事實：repo 文件把 Pan ±90° 描述為「軟體限制，不是實體限位或碰撞感測器」，且對使用者說明沒有歸位或絕對機械基準 — [gimbal-motion-control-design.md L118](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-motion-control-design.md#L118)、[gimbal-panel.md L83](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-panel.md#L83)
- 手冊：單圈歸零 0x9A 的 NearMode（最短路徑）／DirMode（固定方向）作用於馬達單圈（上電回零，單圈範圍內）— [08-homing-zeroing.md L63-73](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/08-homing-zeroing.md#L63)；MT6816 為 14-bit 單圈絕對編碼器，多圈靠 MCU 軟體累計 — [03-read-commands.md L7](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/03-read-commands.md#L7)

### Inferences
- 維持 planner 於 unwrapped 空間，則 wrap 邊界的速度／加速度連續性是自動的（無需特殊處理）；任何把 planner 位置做 `% 360` 的做法都會在 wrap 點產生 360° 位置跳變，進而觸發 jump 拒絕、F5 目標瞬間 ±98304 counts、與 follower 模型錯亂——這是最重要的設計約束。
- 目標轉換規則（I/O 邊界）：給定使用者目標方位 θ_t（絕對方位，度）與目前 planner 位置 p、方位偏移 o（方位 = o + p）：`Δ = math.remainder(θ_t − (o + p), 360)` → 目標 planner 位置 `p + Δ`（最短路徑，|Δ| ≤ 180）。Δ=±180 的決定需有穩定 tie-break（沿目前速度方向或固定 CCW）；另提供「指定轉向／圈數」的明確選項（例如強制再轉一圈做 360° 掃描）。因為沒有纜線扭轉，不需要「避免跨越某線」的規則；若滑環壽命／IMU 線仍有限制才需保留。
- 速度連續性：TRACK 模式的目標是持續更新的絕對方位；追蹤器（相機端）輸出 wrapped 方位時，在進入 planner 前以「相對上一個已接受 unwrapped 目標做 `remainder`」展開（類似 phase unwrapping），不能對每個樣本獨立取最短路徑相對 *目前位置*（高速時會在 ±180° 附近來回選邊）；並讓 `position_stream_filter` 的 jump 拒絕作用在展開後的差值。
- 需要改的「有界假設」：①`AxisLimits`／profile 的 ±90 預設與 UI ±60；②`capture_reference` 的邊界組合與錯誤訊息；③`PositionStreamF5Mapping` 的 soft-limit 必要性；④T_ref 路徑長度度量——對無限 Pan 應對 Pan 差值做 `remainder` 後再算球面弧長（現行保留 full turn，會把「繞一圈」算成很長的路徑而拉長時間尺度，與最短路徑目標不一致）；極點純 Pan 旋轉不再應 blocked（有限角速度仍是合法運動，但 T_ref 尺度需改用 Pan 弧度本身）；⑤snapshot／UI 的「相對 0°」顯示需分成 unwrapped（內部）與 wrapped 方位（顯示）；⑥sine sweep 與 phase1 study 的 ±60/±90 常數是實驗政策，不必改，但要確認不會因 profile 改為 None 而崩潰（`limits.validate_angle` 對 None 放行，但 `phase1_*_operation.py` 的 bounds 以 `(-60, 60)` 硬編碼 — [tools/phase1_candidate_operation.py L200](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/tools/phase1_candidate_operation.py#L200)、[tools/phase1_rate_trial_operation.py L94](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/tools/phase1_rate_trial_operation.py#L94)）。
- 「纜線扭轉假設消失」的副作用：先前 ±90° 同時扮演「不要拉斷纜線」與「保證 0x31 與 F5 欄位餘裕」兩件事，現在前者由滑環解決、後者被軟限位隱含解決的餘裕保證不再存在，必須顯式化（見 Q1/Q6 的 rebase 預算）。另外失去物理單向止擋後，**斷電或 MCU 重置後的絕對方位無法由馬達自身恢復**：14-bit 單圈編碼器在 6:1 下只能分辨 60° 平台扇區（6 重模糊），0x9A 單圈歸零同理。需要輸出軸端的零位感測（霍爾／光電 index，接 IN_1 的 0x90/0x91 原點開關歸零，手冊允許，見 [08-homing-zeroing.md L11-18, L88-93](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/08-homing-zeroing.md#L88)）才能在上電後重建絕對方位；IMU 為 6 軸無磁力計，不能提供絕對 yaw — [gimbal-motion-control-design.md L113](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-motion-control-design.md#L113)。如果產品不需要絕對方位（只相對）則可略。

### Gaps
- 專案實際想要的方位語意（絕對羅盤方位 vs 開機時相對方位）屬產品決策，無法由程式或文件推定。
- 滑環上是否仍有其他旋轉限制（如 IMU 排線、相機 USB/CSI 排線是否也過滑環）：repo 沒有機構說明。

---

## Q5. 滑環對 CAN 的影響：雜訊、接觸電阻、終端與 stub、該走哪些訊號、已知失效模式、對 encoder／auto-return 流量的影響

### Takeaway
通用做法是：CAN_H/CAN_L 用專屬、成對、屏蔽、鍍金多接點的滑環通道，與馬達電源通道實體隔離；終端電阻放在匯流排的物理兩端而不是滑環中間，滑環在主幹（trunk）上不產生 stub；電源通道多環並聯並在轉子側加本地儲能。滑環接觸電阻變化會表現為間歇性 bit error → 錯誤計數 → error-passive／bus-off，對本專案已知會 bus-off 的高頻串流（F5＋auto-return）特別敏感，必須量測。

### Cited Findings
- 插入資料線的任何元件都會因阻抗不連續而影響 BER；連接器選擇、引線與屏蔽終端、環與刷的阻抗都顯著影響資料可靠度；串擾需靠實體間距與屏蔽把雜訊通道與敏感通道隔離 — 摘自搜尋結果對 Moog 白皮書的摘要（[Moog: Data Reliability with Slip Rings in Construction Equipment](https://www.moog.com:443/content/dam/moog/literature/MCG/Data%20Reliability%20with%20Slip%20Rings%20in%20Construction%20Equipment_WhitePaper.pdf)；PDF 後續 WebFetch 回 404，無法核對原文，視為二手摘要）
- 滑動接點在轉動時一定產生電阻變化，與接點類型、速度、溫度、接觸力有關；常建議每個通道用多接點以減少電阻變化；數位資料應使用貴金屬接點；污染物與磨耗膜造成的高阻事件會導致 bit error — 同上為搜尋結果摘要（[Deublin / Moog 類白皮書搜尋結果](https://www.manufacturing.net/home/whitepaper/13118845/deublin-company-the-basics-of-electrical-slip-rings)，未全文取得）
- 供應商文件（行銷性質、無數值）：高速訊號封包遺失原因包含轉動中動態接觸電阻波動、電源與訊號混合佈線造成的電磁串擾、阻抗不匹配與屏蔽不足；對策為電源／訊號通道隔離、全層屏蔽與接地優化、低電阻穩定接觸、2–3 個有效接觸點 — [Ingiant: Two Critical Slip Ring Pain Points](https://www.ingiant-slipring.com/news/two-critical-slip-ring-pain-points-solved-eliminate-intermittent-disconnection-high-speed-data-packet-loss/)（WebFetch；該頁自身無量化數據）
- 有 CAN 專用滑環／旋轉接頭產品：Spinner 的 CAN 通道用每通道 1 對屏蔽雙絞線（AWG26），並有 1× CAN 500 kbit/s 的無接觸資料旋轉接頭（可與電源滑環組合）— [Spinner 資料表](https://products.spinner-group.com/Downloads/Spinner/636690-DS.pdf)、[Spinner 產品頁](https://products.spinner-group.com/contactless-data-rotary-joint-1x-can-500-kbit-s-with-power-slip-ring-bn637424C0003)（均為搜尋結果摘要，未全文取得）
- 終端與拓撲：CAN 需要在匯流排兩個物理端各 120 Ω（量測整體應約 60 Ω；約 120 Ω 表示只有一個終端；kΩ 級表示無終端）；終端位置不當、過多 stub、星形拓撲是常見問題；現象含網路無法啟動、間歇性故障、錯誤幀或 bus-off — [microcontrol: CAN Bus Troubleshooting](https://blog.microcontrol.net/en/can-bus-troubleshooting/)（WebFetch）
- 分裂終端（2×60 Ω + 中點電容接地）可改善共模雜訊與發射；ISO 11898 的 drop line（stub）最長 0.3 m，stub 應盡量短 — [TI SN65HVD234-Q1 datasheet 應用章節](https://www.ti.com/document-viewer/SN65HVD234-Q1/datasheet/application-and-implementation)（WebFetch）；分裂終端電容典型 4.7 nF–100 nF — 同屬搜尋摘要，來源 [All About Circuits](https://www.allaboutcircuits.com/industry-articles/overcoming-can-design-challenges-can-signal-termination-made-easy/)（WebFetch 被 403，僅搜尋摘要）
- 手冊：驅動器收發器為 TJA1051T；CAN 位元率可設 125K/250K/500K/1M；供電 12–24 V；支援 "Do not hot-plug power or signal cables" — [02-specs-and-modes.md L9-24](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/02-specs-and-modes.md#L9)、[12-errors-recovery.md L46-50](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/12-errors-recovery.md#L46)
- 手冊：低電壓時 "Low Voltage Error!"、"Reboot Again"；保護觸發會釋放軸 — [12-errors-recovery.md L12-26](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/12-errors-recovery.md#L12)
- 程式事實：目前 CAN 為 CANable（SLCAN，500 kbit/s，串列 460800 baud）；F5 持續寫入在約 400 Hz（兩軸）飽和，≥1 kHz 出現 SLCAN write timeout — [motion_runtime.py L77-81](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/motion_runtime.py#L77)、[gimbal_can.py L40-42](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/gimbal_can.py#L40)
- 程式事實／實測：驅動器回覆與主機命令同 CAN ID，高頻 F5 串流時兩者碰撞→重傳再碰撞→錯誤計數累積到 CANable bus-off（RX/TX 整段中斷、軸停半途）；對策是 0x8C 關閉 F4/F5/F6 的 ACK（寫入 flash，持久）— [gimbal-can.md L81-93](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-can.md#L81)
- 程式事實：實機已觀察到長 Tilt 轉動後 Pan 0x001 encoder 無回覆（尚在無滑環條件下）；0x31/0x32 逾時重試與 250 ms 隔離（quarantine）機制已存在；auto-return 狀態機（unknown/disabled/enabled/uncertain）與 500 ms drain window — [gimbal-motion-control-design.md L136](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-motion-control-design.md#L136)、[gimbal-can.md L121-123](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-can.md#L121)
- 程式事實：實測中 0x31 auto-return 週期曾設 2 ms（設計文件的實驗條件）；F5 pacer 子程序失敗／任一已排幀 1 s 無 receipt → 串流中的軸 fail 並送 F6 零 — [gimbal-motion-control-design.md L76, L96](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-motion-control-design.md#L96)
- 手冊：auto-return（0x01）可週期性自動回傳任何唯讀參數，period 為 ms（uint16），0=關閉 — [03-read-commands.md L92-101](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/03-read-commands.md#L92)

### Inferences
- 該過滑環的訊號：CAN_H、CAN_L（專屬雙絞屏蔽通道）、CAN 參考地（若兩側共地參考不同，需評估；TJA1051 類收發器容忍一定共模範圍，但滑環兩側各自接地迴路會造成共模，建議用屏蔽層單點接地或在轉子側用隔離 CAN 收發器）。電源（馬達 20 V 級，電流峰值遠大於信號）走另外多環並聯的通道，與 CAN 通道在環序上以間隔環或接地環隔開。分析 IMU（I²C）若放在轉子而 Pi 在底座，則 I²C 也要過滑環——I²C 對電容與接觸電阻更敏感，建議把 IMU 改 SPI 差分或把取樣放轉子側 MCU 再用 CAN/串列回傳；這取決於實體佈局（repo 未載，見 Gaps）。
- 拓撲：若 Pan 馬達固定在底座、Tilt 馬達在轉子上，匯流排為 [Pi/CANable ── Pan 馬達 ── 滑環 ── Tilt 馬達]：兩端各一個 120 Ω（CANable 端與 Tilt 端），滑環在主幹中間，不設終端、不分叉；Pan 馬達位於主幹中途且 stub 要 <0.3 m。若兩顆馬達都在轉子上，則終端在 CANable 端與最遠馬達端，滑環只是主幹的一段。SERVO42D 板上是否內建／可切換 120 Ω：手冊整理版未提（見 Gaps）。
- 失效模式與徵兆（本專案可預期）：①接觸電阻尖峰／瞬斷 → 命中某些幀 → CAN 錯誤幀 → 自動重傳；同 ID 的 F5 串流與 auto-return 回覆本來就易碰撞，一旦加上物理層錯誤，TEC/REC 累積更快，可能 bus-off（背景知識：CAN 傳送錯誤計數每次 +8、成功 −1，>255 即 bus-off，ISO 11898-1，非本次檢索所得）；②電源瞬斷 → 驅動器欠壓／重啟 → **0x35/0x31 累積值與 0x92 零點歸零或遺失**（手冊：斷電累積值丟失），方位真值丟失，這是比通訊錯誤更嚴重的後果，需要偵測（軸讀值突變、`40` 版本讀回、重新 enable 後自行回位，見 [gimbal-motion-control-design.md L162](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-motion-control-design.md#L162)）；③轉速與接觸雜訊相關（越快越容易）：F6 巡航在 CAN 斷續時停止命令無法送達 → 建議 0x98；④F5 pacer 的 1 s receipt 逾時路徑可作為軟體偵測，但物理層錯誤發生在 CANable 之後，host 端的 "write ok" 不代表驅動器收到（repo 自己也如此聲明）。
- auto-return 負載估算（算術，標準幀 8 位元組約 108 bits + 位元填充，500 kbit/s 下約 0.22–0.27 ms/幀）：單軸 0x31 或 0x35 在 2 ms 週期約佔 11–14% 匯流排；兩軸同時 + 100 Hz×2 軸 F5（各約 0.25 ms）再加輪詢，已是中高負載。在雜訊環境應降低 auto-return 頻率（例如 10–20 ms），以降低受錯誤影響的幀數與重傳碰撞機率；位置真值若改以 0x35 差分，20 ms/50 Hz 對 6 °/s…360 °/s 的巡航已足夠（需另驗證）。這屬推論，未經本機量測。
- 量測驗收項目：滑環裝好後，先 *無馬達供電* 以 CAN 分析儀（或 CANable 錯誤計數）掃描低速／高速轉動（例如 0→720 °/s）下的 RX 錯誤、重送、bus-off 次數，再 *有負載*（auto-return+F5）；檢查 CAN_H/L 差分電壓（示波器，隱性約 0 V、顯性約 2 V 差）與終端電阻量測 ≈60 Ω（靜止、各角度）。可行的物理層量測參考值來自 microcontrol 的 60 Ω／120 Ω 判讀。
- 若滑環可靠度不足，無接觸資料旋轉接頭（如 Spinner 類）或在轉子側放一顆 MCU/CAN 橋接，僅用串列／光學通過旋轉界面，是更穩的替代，但成本與尺寸不同（未評估）。

### Gaps
- 沒有取得 ST／TI 專門討論「CAN 經滑環」的應用筆記；搜尋只回傳一般 CAN 終端／分裂終端資料與滑環廠商（Moog、Deublin、Ingiant、Spinner）的一般性文件。滑環廠商文件多為行銷性質，缺乏量化的接觸電阻變化／BER 數據。
- 未找到 MKS SERVO42D 搭配滑環的論壇回報。
- Moog PDF 原文 404、AAC 文章 403，相關內容僅來自搜尋摘要，引用時應降權。
- SERVO42D 板上終端電阻（有無、是否可切換）、CAN 端收發器的共模範圍／隔離狀態、電源輸入保護：本 repo 手冊整理版未載。
- 機構佈局：哪些裝置（Pan 馬達、Tilt 馬達、IMU、Pi、風扇、相機排線）位在滑環的轉子側，repo 沒有明確描述（CAD 在 cad/，未逐一檢視）。

---

## Q6. 風險清單、最小修改集合（檔案／函式）與測試策略

### Takeaway
最小可行改動是「Pan 無界 profile + 靜止 rebase 操作 + F5 餘裕預算 + 方位 offset 與最短路徑邊界轉換」，預設單向巡航改用既有 F6 租約路徑；熱 rebase 與 F6 交接精修待 bench 驗證後再做。重點是把「F5 欄位餘裕」從隱含的 ±90° 軟限位變成顯式資源。

### Cited Findings
（本節大多為程式事實的彙整，細節來源見上面各題；以下僅列新增的關鍵位置與既有測試。）
- 假設有界的位置清單：`AxisLimits` 預設與 `build_motion_axis_profiles` 的 Pan ±90 — [motion_axis_profiles.py L216-227](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/motion_axis_profiles.py#L216)；`capture_reference` 的邊界合成與端點可表示性 — [motion_runtime.py L435-541](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/motion_runtime.py#L435)；`_f5_stream_command` 的可表示性 fail — [motion_runtime.py L785-812](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/motion_runtime.py#L785)；`plan_coordinated_waypoints`／`plan_latest_wins_retarget` 的 admission — [coordinated_path_planning.py](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/coordinated_path_planning.py)；`map_position_stream_decision_to_f5` 的 soft limit 必要性 — [position_stream_f5_mapping.py L160-176](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/position_stream_f5_mapping.py#L160)；`AxisPositionState.capture_reference` 的 `JerkLimitedAxisPlanner(initial_position_deg=0.0)` — [axis_position_state.py L73-123](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/axis_position_state.py#L73)；`F5FeedforwardFollower`（無 rebase）— [f5_feedforward.py](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/f5_feedforward.py)；UI／工具常數 ±60 — [web/v2/motor/pose.mjs L6-7](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/web/v2/motor/pose.mjs#L6)、[web/gimbal_pose_controls.mjs L392](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/web/gimbal_pose_controls.mjs#L392)、[tools/phase1_candidate_operation.py L200](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/tools/phase1_candidate_operation.py#L200)
- 既有測試落點：[tests/test_position_coordinates.py](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/tests/test_position_coordinates.py)、[test_f5_feedforward.py](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/tests/test_f5_feedforward.py)、[test_f5_pacer.py / test_f5_pacer_stream.py](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/tests/test_f5_pacer_stream.py)、[test_motion_runtime.py](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/tests/test_motion_runtime.py)、[test_position_stream_f5_mapping.py](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/tests/test_position_stream_f5_mapping.py)、[test_pointing_geometry.py](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/tests/test_pointing_geometry.py)、[test_control_safety.py L251](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/tests/test_control_safety.py#L251)（「capture 不得送 0x92」斷言）
- 一般測試約定：硬體隔離的單元測試、`uv run pytest -q`、`uv run ruff check .` — [README.md「開發與驗證」](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/README.md)

### Inferences — 風險清單（依嚴重度）
1. **R1 帶未完成目標的 0x92 造成暴衝**（未知，潛在極嚴重）：驅動器若以座標域保存目標，rebase 後會追 r counts（最多數百馬達圈），speed 欄位決定追趕速度。緩解：只在確認靜止且 hold 目標=當前 0x31 時 rebase；之後立刻 no-op F5；bench 期間限制 F5 speed 欄位到小值，必要時啟用 0x9D。
2. **R2 F5 飽和／欄位溢位**：飽和→ fault→ 撞牆式停止；wrap 風險已被 host builder 擋住，但 fault 後的恢復流程（reference 作廢、需 rebase 才能再用 F5）要設計。緩解：餘裕預算 + 預警。
3. **R3 方位真值丟失**（電源瞬斷／MCU 重置／0x41）：累積值歸零，且 6 重模糊。緩解：偵測（0x35 突變、版本/上線事件）→ 進入 `azimuth_unknown`，必要時要求原點感測歸零；UI 顯示。
4. **R4 滑環造成 CAN 間歇／bus-off**：F6 巡航 CAN 斷續時失控。緩解：0x98 心跳、降低 auto-return 頻率、物理層量測；host 把「連續 N 次 0x32/0x35 無回覆」視為停止條件（已有 timeout/quarantine 基礎）。
5. **R5 0x31 auto-return 在 rebase 瞬間的不連續**污染速度估計、endpoint 修正、settle 判定；緩解：epoch 標記、rebase 期間凍結這些消費者、速度只用 0x35 差分。
6. **R6 MCU 內部累加器寬度未知**（可能 32 位元）：長時間單向旋轉後 0x35/0x31 wrap；緩解：bench 測試 H；若確認，設計週期性 `0x41` restart（需靜止）或接受上限。
7. **R7 F6 低速解析度**（Pan 1 °/s/RPM）：慢速追蹤抖動；緩解：高細分換算（待驗證）或低速段用 F5。
8. **R8 手冊 0x30 方向範例與 0x31 描述矛盾**：使用 0x30 做方向判斷會反號；緩解：統一用 0x31／0x35 並以 F6 實測符號為準。
9. **R9 flash 壽命／持久化**：若 0x92 寫 flash，頻繁 rebase（每數分鐘）累積寫入；未知。
10. **R10 T_ref／路徑度量語意改變**導致既有 Phase 1 研究與契約測試需同步調整（避免誤用「繞一圈」長度）。
11. **R11 IMU（I²C）與其他轉子側裝置過滑環**的可靠度。
12. **R12 生命週期**：現行 `zero()` 在有 reference 時 blocked，`release_reference` 需 settle 屏障；rebase 流程要處理 coordinated path ownership（`owns_path`）與雙軸路徑中單軸 rebase 的互斥——Tilt 不應被 Pan 的 rebase 打斷（或明確允許短暫雙軸停止）。

### Inferences — 建議設計（含決策）
- D1 資料模型：`MotionAxisProfile.continuous: bool`（Pan=True）；continuous 軸的 `AxisLimits` 角度包絡為 None；新增「F5 餘裕預算」概念（取代軟限位當作 F5 保護）：`headroom_counts = 8388607 − |reference| − margin`，margin 取 lead 與減速距離的保守值；`soft_rebase_threshold`（例 60%）與 `hard_rebase_threshold`（例 85%）。
- D2 座標：維持 planner unwrapped；runtime 新增 `azimuth_zero_offset_deg`；對外 API 同時提供 `azimuth_deg`（wrap 到 (−180,180]）與 `unwrapped_deg`。
- D3 Rebase 操作（新增 runtime 方法，如 `PlannedMotionRuntime.rebase_reference(node_id)`，與 CAN 側 `rebase_position_reference()` 協作）：前置條件=該軸 `ready/settled`、非 coordinated path 擁有者、速度與位移穩定；序列同 Q2 的 ①–⑦；完成後以新 0x31 呼叫內部 re-capture（planner 以位置 0、速度 0 重建），`offset += old_planner_position`，`reference_generation`／epoch 遞增；任一步失敗→ fault 並保持不動、不重試 0x92。
- D4 巡航：continuous 軸的 CRUISE 意圖走 F6 速度租約路徑（已存在），不再積分成 F5 位置；從 F6 回到位置模式用既有 `capture_reference(speed_rpm=…)` 交接，但交接前如 |0x31| 超過 soft 閾值則先減速到靜止並 rebase。交接時以 `v × (t_start − t_read)` 補償 reference（現行 capture 沒做，高速交接會有數 ms×速度的位置誤差；程式事實：capture 只用讀到的 coordinate）。
- D5 追蹤（TRACK）：先沿用 F5 + 靜止 rebase 的「機會式 rebase」（速度 ≈ 0 的窗口且超過 soft 閾值時預約）；若 bench 證實熱 rebase 安全，再加 `F5FeedforwardFollower.rebase(delta_counts)`（同時平移 `_position/_target`）與 F5 串流的熱 rebase 路徑。
- D6 保護：啟用 0x98（F6 巡航期間）；評估 0x9D 作為 bench 保險；host 端加 Pan 專屬看門狗：auto-return/輪詢連續缺失 → 停止＋標記 `azimuth_uncertain`。
- D7 不採用：F4 串流、純 host 平移 reference、對 planner 位置 `% 360`、把 0x92 當作方位來源。

### Inferences — 最小改動集合（檔案／函式）
- `src/gimbalctl/motion_axis_profiles.py`：profile 新增 `continuous`；Pan 預設無角度包絡（或環境變數 `GIMBAL_PAN_CONTINUOUS`）；新增常數 rebase 閾值；`representable_relative_degree_range` 之上包一層「windowed range」。
- `src/gimbalctl/position_coordinates.py`：新增 `f5_headroom_counts(reference, target)`；現有 `is_f5_coordinate_representable` 保持。
- `src/gimbalctl/motion_runtime.py`：`capture_reference`（continuous 分支：不要求有界 limits，窗口由 headroom 決定；錯誤訊息改為通用）、`_f5_relative_range`（去除 Tilt 字樣）、`_f5_stream_command`（餘裕預警在 fail 之前）、新增 `rebase_reference`/`azimuth_zero_offset_deg`、snapshot 加欄位（`motion_snapshot.py` 的 TypedDict 與契約測試同步）。
- `src/gimbalctl/axis_position_state.py`：`capture_reference` 之外增 `rebase(new_reference_counts, planner_offset_deg)`（靜止專用）。
- `src/gimbalctl/f5_feedforward.py`：（階段 2）`F5FeedforwardFollower.rebase(delta_counts)`。
- `src/gimbalctl/gimbal_can.py`：既有 `set_current_position_zero_command` 已足夠；新增高階 `rebase` 序列（讀 0x32/0xF1/0x31/0x35 → 0x92 → 驗證）可放在 `tools/gimbal_control_api.py` 現有 `zero()` 旁，並放寬「有 reference 即 blocked」為「由 runtime 的 rebase 路徑呼叫時允許」。
- `src/gimbalctl/coordinated_path_planning.py`、`position_stream_f5_mapping.py`：對 continuous 軸跳過 soft-limit 必要性，改檢查 headroom；`motion_runtime._position_controller` 的雙軸路徑 admission 同樣需要 headroom（目前 admission 在 planning 時用 `coordinate_is_representable`）。
- `src/gimbalctl/pointing_geometry.py`、`operator_motion_path.py`：新增「Pan 為 continuous 時對 Pan 差值 remainder」的路徑度量選項；極點純 Pan 的 blocked 規則放寬。
- 新增 `src/gimbalctl/azimuth.py`（純函式）：`wrap_deg`、`shortest_delta(target_az, current_az, tiebreak)`、`unwrap_stream(prev_unwrapped, wrapped)`；兩軸皆可測。
- `web/v2/motor/pose.mjs`、`web/gimbal_pose_controls.mjs`、`web/gimbal_panel.html`：Pan 目標改為方位輸入（wrap 顯示，無 ±60 限制，但仍顯示 headroom／rebase 狀態）；`tools/phase1_*_operation.py` 的 ±60 實驗政策保留。
- `tests/test_control_safety.py`：把「capture 不得送 0x92」限縮為「capture 本身不送 0x92；rebase_reference 是唯一允許送 0x92 的路徑」並新增對應斷言。
- `docs/gimbal-motion-control-design.md`、`docs/gimbal-can.md`、`docs/servo42d` 相關描述需在實作時一併更新（本次未改）。

### Inferences — 測試策略
- 單元（硬體隔離）：
  - `position_coordinates`：邊界 ±8388607/±8388608、非零 reference 的對稱餘裕、headroom 隨 reference 單調、整數取整。
  - `azimuth.py`：wrap/shortest-path 屬性測試（hypothesis 或參數化）：結果在 [−180,180]、|Δ|≤180、tie-break 穩定、unwrap_stream 對多圈單調序列還原正確。
  - Planner：無界 Pan 的長時間 CRUISE（模擬 10 分鐘，確認位置、速度、jerk 連續且無 modulo），以及 F5 target 飽和前的預警順序（soft→hard→減速到靜止）。
  - `F5FeedforwardFollower.rebase`：平移後下一筆命令的 `target_counts` 與 speed field 與「未 rebase、座標系整體平移」完全一致。
  - `PlannedMotionRuntime.rebase_reference`：用 fake bus 驗證 ①非靜止被拒 ②0x92 ack 缺失→outcome unknown、不重試 ③0x31 回讀≠0 或 0x35 變動→fault ④成功後 offset/epoch/generation 正確、planner 重置、follower reset、`reference_coordinate_counts≈0`、對外 azimuth 連續（rebase 前後差 < 1 count 等值）。
  - F5 pacer：rebase 的 0x92 對該節點排隊幀 fence，且之後第一筆幀屬新座標系（沿用 `test_f5_pacer_stream.py` 的 fake clock 模式）。
  - 位置串流：continuous 軸無 soft limit 也能映射，且仍拒絕 headroom 不足；jump 拒絕作用於 unwrapped 差值。
  - 契約測試：snapshot 新欄位、`test_architecture_boundaries.py`／`test_motion_domain_imports.py`（新模組的 import 邊界）。
  - 回歸：Tilt 與有界 Pan（舊 profile）行為完全不變（既有測試全綠）。
- Bench（人工、依 AGENTS.md 授權流程；馬達先卸載、F5 speed 欄位低、GPIO17 供電確認、備好人工斷電）：
  - A（決定性）：靜止保持（hold 目標=某座標 X≠0）→ 0x92 → 觀察 0x35 是否位移、0x32、0x39、馬達是否動；重複於 hold 目標≠當前位置（慢速追趕中）與 F5 串流中、F6 速度中。結論決定熱 rebase 是否可行（R1）。
  - B：0x92 前後 0x31／0x35／0x30 同時讀（同一 read cycle），驗證 0x31 ≈ 0、0x35 不變、offset 記帳正確；重複 100 次以統計 ±counts 與延遲。
  - C：大座標邊界：reference 設在 ±8,000,000 附近，確認 host 端拒絕行為，以及（僅在安全條件下）F5 在 ±8388607 邊界的驅動器行為（unloaded）。
  - D：F6 長時間單向（例 3000 rpm 無載）確認 0x31/0x35 累計跨 2^31 counts（約 44 分鐘）與 2^32 的行為（R6）；記錄 auto-return 連續性。
  - E：F5 熱 rebase 中途的平順度（若 A 允許）：以 0x35 差分算速度漣波，與無 rebase 對照；比較 F6 與 F5 前饋的平順度 A/B。
  - F：F6 在細分 16/64/256 下的 RPM 換算與 0x32 讀回對照（驗證 field×16/subdiv）。
  - G：0x98 心跳在 F6 巡航、F5 hold、靜止時的觸發行為（是否卸力、是否影響 F3）。
  - H：滑環物理層：靜態與旋轉 0→720 °/s 的 CAN 錯誤/重送/bus-off 計數、差分波形、終端電阻 60 Ω 驗證、電源 ripple 與欠壓事件；auto-return 週期 2/5/10/20 ms 對錯誤率的影響。
  - I：斷電／欠壓注入（電源通道瞬斷）驗證方位真值丟失偵測。

### Gaps
- 以上設計未經任何實機驗證；R1 是否真實存在取決於 bench A。
- 既有 Phase 1 研究、UI、API 契約對 Pan 有界的隱含假設可能不止本筆記列出的位置（本次未逐檔搜尋 tools/ 與 web/ 全部 Pan 常數）。
- 滑環的電氣規格（通道數、額定電流、CAN 通道特性）尚未選定，無法給出具體電源環數與降額值。
