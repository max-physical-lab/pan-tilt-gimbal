# Pan-Tilt Gimbal 雲台運動控制重構設計

狀態：舊版位置控制工具曾部署至 Lyra；當時記錄的 runtime release 為 `ef0ed95cb6f178fa55c340a638560f3e571ba82fabb8ba9dfff0de940c58e799`。新的姿態研究 session API 與路徑時間壓縮方法見 [`gimbal-motion-phase1-study.md`](./gimbal-motion-phase1-study.md)，已合併但尚未部署。舊 session 與衍生報告已清除；本文件保留控制架構背景，不代表新研究結果。

## 結論

採用一個共用的「運動意圖 → 仲裁 → 軌跡規劃 → 馬達驅動」控制鏈。手動滑桿、角度移動、等速巡航、未來的物件追蹤都只能提交意圖，不可各自直接操作 CAN。控制器保留一份連續的每軸運動狀態，從最新量測位置／速度出發重新規劃；新目標取代舊目標，不排隊執行過期目標。

推薦的分層：

```text
手動速度／角度命令／相機追蹤目標
                │  同一 Motion Intent API
                ▼
       權限、序號、有效期限、模式仲裁
                ▼
       每軸即時狀態估測與軌跡規劃器
       (角度、角速度、加速度、jerk、軟限位)
          ▲                 │
          │                 ▼
 Encoder 0x35 + IMU   SERVO42D 驅動介面
          ▲                 │
          └──── 雲台機構 ◀──┘
```

網頁／物件辨識不當控制時鐘；Lyra 上的 Pi 控制程序才是唯一運動協調者和 CAN 擁有者。Pi 使用一般 Linux，應以量測過的軟即時週期運行，而不是宣稱硬即時；SERVO42D 內部 FOC／電流與速度控制迴路繼續負責快速馬達閉迴路。

程式邊界上，`PlannedMotionRuntime` 保留舊 API；它持有唯一 lock、每軸 `AxisPositionState`、Encoder／速度讀回 trace、F5 setpoint 換算和公開 snapshot。`position_controller.py` 只持有雙軸路徑的狀態，並對每條路徑判定唯一一次的結束（`value_types.PathEnd`，由控制 API 寫成事件列，見 [`gimbal-can.md`](gimbal-can.md)），透過 runtime 傳入的既有軸物件協調 waypoint admission、latest-wins、tick、共同取消、feedback settle barrier、fault 和 release，不複製軸狀態或 lock。`coordinated_path_planning.py` 負責無狀態的路徑 admission、座標可表示性驗證與 planner 建立；`axis_position_state.py` 保留單軸參考、目標、停止、到位與解除參考轉移。CAN 寫入仍只由唯一 API CAN owner 執行。

## Runtime 狀態摘要契約

`src/gimbalctl/motion/snapshot.py` 以 `MotionStatusSnapshotV1`、`MotionAxisSnapshotV1` 和 `MotionPositionRangeV1` 描述既有 motion status 字典。它們是 `TypedDict` 型別；runtime 仍在原有 lock 內直接建立普通 Python dict，保留時計、統計與協調路徑狀態的既有所有權。此 V1 是內部型別版本，不新增 JSON `schema_version` 欄位。動態 planner path 摘要保留為 `dict[str, object] | None`，避免把不同 planner 的欄位誤稱為封閉 schema。現有路由沿用標準 JSON 序列化；欄位和值、插入順序都由契約測試鎖定。

## 同一介面的命令語意

每筆意圖至少有：軸、遞增序號、來源、模式、平台座標系目標、有效期限，以及伺服器接收時間。客戶端的延遲封包若序號較舊就丟棄；追蹤資料過期就停止追舊畫面。速度／加速度／jerk 上限採伺服器端已驗證的軸設定，不接受瀏覽器任意放大。

| 模式 | 輸入 | 控制器語意 |
|---|---|---|
| 角度移動 | 一次性的絕對平台角度 | 從目前狀態產生受限速、加速度、jerk 和軟限位約束的平滑軌跡；新的角度可無縫改道 |
| 等速巡航 | 平台角速度（含正負方向） | 速度作為持續目標；起步、改速、反向與停止都經過同一軌跡規劃，不是把滑桿值直接跳送給馬達 |
| 物件追蹤 | 最新的絕對平台角度／角度偏差、序號、信心與量測新鮮度 | 只追最新目標，對影像雜訊做死區／濾波／預測；目標失效時減速停止，不追逐過時影格 |
| 停止 | 明確停止意圖 | 走受限的減速軌跡；不自動切 GPIO17 馬達電源 |

滑桿只是「等速巡航」意圖的操作介面：按住時送目前速度目標，放開時送零速度。後續相機追蹤器呼叫同一個意圖介面，不得複製一份 CAN 控制流程。

每軸只允許一個有效控制來源。建議手動命令可暫時接管自動追蹤；停止高於所有來源；來源失聯或期限到期後由 Pi 本地收尾。伺服器回覆需區分「意圖已接受」、「規劃值」、「CAN 實際已寫入」和「感測器實際量到」，不可把其中一個冒充另一個。

## A→B 單自由度時空規劃

對固定的起點 `A`、終點 `B` 與曲線形狀 `p`，位置參考寫成 `q(t) = A + (B − A) p(t/T)`。速度、加速度與 jerk 上限決定所需時間尺度 `T`；短距離動作可能在到達終點前就必須減速，因此不能把速度 cap 當成實際峰值。每次研究需同時列出路徑時間、規劃峰值、cap 是否達到，以及可取得的馬達或 Encoder 讀回。

單軸 rest-to-rest 沿用七段式 jerk-limited S 曲線。雙軸多點路徑固定使用 waypoint 位置幾何，以共用時間軸穿過每個目標點；Pan、Tilt 各自的速度、加速度、jerk 和位置包絡共同決定時間縮放。中間點若某軸反向，該軸速度會降至零；只有路徑起點與終點要求兩軸都停穩。此法針對已選定的路徑形狀做時間縮放，不宣稱對所有可能路徑幾何作全域最短時間最佳化。

規劃峰值由軌跡離散取樣計算；雙軸路徑再留 0.2% 時間尺度餘裕。這些數字是規劃器輸出，不是機械量測值。面板的「cap 已達」表示規劃峰值至少為 cap 的 90%，不代表硬體已實際達到該速度。

## SERVO42D 指令策略

兩種原生命令各有不同優勢。架構上只保留一個運動規劃器；opcode 是內部 adapter 選擇，不是兩套產品控制：

- `0xF5` 絕對座標：最貼近角度移動和追蹤；手冊明載可在上一個動作執行中即時更新目標。適合作為位置追蹤候選，但必須實測重複更新時的實際跟隨誤差、CAN 回應衝突、延遲和機構振動。
- `0xF6` 速度命令：最貼近等速巡航；驅動器具有自己的速度控制和加減速參數。若用它完成角度移動／追蹤，Pi 還必須以新鮮 Encoder 位置做外層位置回授，不能只積分命令速度就宣稱到位。

**首選方案：以平台角度參考 `q_ref` 作為共用軌跡輸出，先用 `0xF5` 驅動。** 一次角度目標直接產生 `q_ref`；等速巡航把目標角速度積分成持續變化的 `q_ref`；追蹤器不斷更新同一個最新目標，由同一個 jerk-limited 規劃器平順追上。F5 是 SERVO42D 的絕對多圈座標命令，文件明載移動中可即時更新，且與 Stewart 目前的「本地軌跡 → F5」做法相近。這讓操作者、巡航和視覺追蹤共用同一個位置軌跡與馬達位置閉迴路，而不是把三種來源變成三套控制器。

每軸把平台角度換算成馬達座標：

```text
motor_counts_target = zero_counts + direction × platform_degrees / 360 × 16384 × gear_ratio
```

齒輪比、方向和零點分軸配置。軌跡器每個固定 tick 產生 `(q_ref, v_ref, a_ref)`，Pi 的單一 CAN worker 按實測可承受的頻率送最新 F5 座標；驅動器的 FOC／位置迴路負責更快的內環。Pi 不等待每一次 HTTP 請求來充當時鐘。

### F5 串流：速度前饋（`src/gimbalctl/motion/f5_feedforward.py`）

F5 的 speed 欄位不是上限而是驅動器內部參考的移動速度。舊做法每 tick 送「目前參考位置 + 固定 3000 rpm + acc 255」：驅動器衝向每個新目標再煞車；acc≠0 時只要煞車距離超過一 tick 的前置量就提早減速，更新率越高前置量越小、反而越卡。2026-10-07 Lyra 實測（SR_CLOSE、T_ref 0.5 s、Pan 40°／Tilt 180°、0x31 auto-return 2 ms）：100 Hz 舊做法速度漣波達規劃峰值的 106 %（Pan）／39 %（Tilt），中段 10–25 % 樣本近乎停頓。

現行做法：目標取規劃曲線 max(2 個更新週期, 30 ms) 後的位置（協調路徑直接取樣 planner；單軸以 Taylor 外插且不越過目標），speed 欄位 = |目標 − 驅動器內部參考模型| / 前置時間（整數量化後由模型積分），acc 欄位 = 0（無內部斜坡）。驅動器因此以規劃速度連續移動、下一幀到達前不會抵達目標；晚到一幀只延長當前等速段。同條件 500 Hz：10–40 Hz 頓挫約 2 %（Pan）／3–5 %（Tilt），停頓樣本 ≈ 0，接近驅動器自身等速漣波底線。acc=255 搭配前饋仍會卡（驅動器斜坡邏輯與串流衝突），acc=0 是必要條件。速度上限仍由各軸設定的 F5 speed cap 限制；端點 keepalive 維持慢斜坡。

幀間隔規律性同樣是必要條件（2026-10-07 Lyra 實測）：

- 驅動器在「新幀到達時已接近上一個目標」會短暫掉速。以 API 程序實際的 F5 間隔（p90 3.4 ms、最大 8.9 ms）重播 300 rpm 等速串流，前置 10 ms 時 10–40 Hz 頓挫為 2.9 %；前置 20 ms 為 0.27 %，與完全規律幀相同。因此前置下限取 30 ms。規律幀下 10–50 ms 前置的平順度無差別，代價只是驅動器相對規劃曲線提前約半個前置時間。
- 每幀的 speed 欄位會持續到下一幀才更新。間隔 g 期間若路徑在加速 a，速度就落後 a·g，前置再長也無法消除。整條 T_ref 路徑重播 API 間隔時，前置 30 ms 約 5 %，規律幀約 3 %。
- 單一程序內的「先寫後算」（tick 一開始寫出上一 tick 規劃好的 setpoint）無法消除抖動：API 程序的 HTTP／RX／status 執行緒共用一個 GIL，迴圈整個 tick 被跳過，500 Hz 幀間隔仍落在 2／4／6 ms（p90 3.9 ms、最大 9 ms）。這條路徑保留為無定時子程序時的 inline 後備。

### F5 定時子程序（`src/gimbalctl/can/f5_pacer.py`、`src/gimbalctl/can/f5_pacer_stream.py`）

F5 的寫出時刻改由獨立子程序負責，與 API 的 GIL 脫鉤：

- 已開啟的 bus 上第一段需要串流的軌跡，由控制迴圈呼叫 `CanBusSessionService.ensure_pacer()`（每個 bus 只嘗試一次），以 `python3 -m gimbalctl.can.f5_pacer` 啟動子程序（Lyra 約 180 ms）。開啟或重開 bus 本身從不等子程序，所以停止、清理、斷電前的寫入在新 bus 上都立即以 inline 送出。子程序透過 `pass_fds` 繼承已開啟的 SLCAN fd（TIOCEXCL＋flock 禁止重開），以 AF_UNIX socketpair 通訊。子程序要求 `SCHED_FIFO` 30（低於 IRQ 執行緒的 50；unit drop-in 給 `LimitRTPRIO=30`，被拒時降回 SCHED_OTHER 並在 status 註明）。select 睡到 deadline 前 200 µs，spin 到 deadline，同一 deadline 的兩軸幀以一次 `os.write` 寫出。Lyra 實測 FIFO 子程序 2 ms deadline 最大延遲 19 µs（一般程序 1.4 ms）。
- 控制迴圈每趟把 `F5_PACER_PLAN_AHEAD_SECONDS`（50 ms）內的精確格點全部規劃好：在每個格點以 `step(period, now=deadline)` 推進 runtime，送出帶 deadline 的幀。runtime 的前饋模型與路徑時鐘因此與驅動器實際收到的完全一致；迴圈本身的醒來抖動不再影響線上時序，也不再 spin。迴圈停頓超過 horizon 時，格點重新錨定，跳過的格點計為 missed deadline。新串流從 now＋1 ms 起算，但不早於上一串流最後一幀之後一格，所以不會插隊到舊串流尾端之前。串流被斷電或 fault 截斷、迴圈轉為 idle 時，錨點會清掉，下一段路徑不會把停機期間算成「漏掉的格點」去追。4 ms 內到期的幀規劃完就立即送出，不等整個 horizon 規劃完；這在 Pi 上避免起始幀晚到。paced 迴圈至少每 12.5 ms（horizon／4）補一次佇列，不受更新率影響（100 Hz 時 10 ms 的週期不夠）。
- 已排入的幀是軌跡的過去式，stop、cancel、retarget 和新路徑都不丟棄它們，變更從下一個規劃格點生效，命令軌跡保持連續。代價是 stop／retarget 相對 inline 多最多一個 horizon（50 ms）的延遲。只有 fence 會丟棄已排入的幀：軸 fault／離開串流狀態、GPIO17 斷電、迴圈例外，以及任何非唯讀的 relay 寫入。
- 子程序是 bus 唯一的寫入者。`SlcanBus.send` 把其他所有幀（0x35 輪詢、0x32、hold、F6 停止、0x01 設定…）relay 給子程序，並同步等待回覆。opcode 不是 0x00、0x01、0x30–0x3F 的 relay 寫入，會先 fence 該節點的佇列；CAN ID 0 則 fence 全部。所以停止、停用或歸零之後，不會再出現較舊的串流目標，線上順序是單一全序。
- 佇列有兩種排程幀：F5 與 POLL（`KIND_POLL`，隨 schedule 與 receipt 往返）。帶 `encoder_poll_hz` 的路徑讓串流在每 N 個格點，
  把每軸一個 `0x35` 查詢排在該格點所有 F5 之後、使用同一個 deadline，所以子程序一次 `os.write` 送出 `[F5 n1][F5 n2][poll n1][poll n2]`，
  servo 只在被問時回覆，auto-return 可在路徑期間保持關閉。POLL 永遠不閘控、延遲或讓 F5 失敗：保留不到 ticket 就略過那一次輪詢，
  POLL 的 receipt 只決定它 ticket 的下場（確認或取消），不進 F5 write attempt、emission lateness 或 `frames_*`，也不在排空屏障內。
  fence 一視同仁丟掉兩種幀。細節與計數見 [`gimbal-can.md`](gimbal-can.md)「在 F5 格點上輪詢 Encoder」。
- 子程序的 TX receipt（deadline、實際寫出起訖 ns）依寫出順序轉成 runtime 的 write attempt，`timing_source="can_tx_receipt"`，attempt 起點取 deadline。被 fence 的幀不產生 attempt。處理 receipt 時若 generation 已改變，該筆記為 `stale_generation_at_completion`；這是合法狀態，因為寫入發生在變更之前。
- 排空屏障：某軸還有幀在佇列中時，不做 endpoint 讀回、keepalive hold，也不判為 idle。runtime 會比線上提早最多一個 horizon 進入 settling，此時驅動器還在接收路徑最後幾幀。
- 子程序寫入失敗後會進入 failed 狀態，佇列中所有幀回報 ERROR，之後所有請求都被拒。父程序將此視為 CAN 寫入失敗（`F5PacerError` 是 `OSError` 子類），沿用既有路徑：fail 串流中的軸、逐軸送 F6 0（若 bus 已被 drop，F6 在重開的 bus 上直接寫出，不等新的子程序）。子程序死亡，或任何已排入的幀超過 1 s（`F5_PACER_REPLY_GRACE_SECONDS`）仍沒有 receipt，也走同一條失敗路徑，不會讓排空屏障無限期卡住 settling。請求的回覆寬限同為 1 s：Lyra 上觀察到 API 程序有 50–60 ms 的 GC／GIL 停頓，太短的寬限會把健康的子程序誤殺；逾時的 relay 寫入由子程序自己拒寫，所以晚到的回覆仍然正確。
- bus 被其他執行緒 drop 時，舊子程序佇列中的幀隨之消失，事件記為 `f5_pacer_frames_orphaned`。路徑在新 bus 上從下一個格點繼續，等同 inline 在重開期間漏掉的 tick。若 `drop()` 因 auto-return 清理失敗而保留 bus 與 owner，下一段串流會替這個 bus 再啟動一個子程序。
- 子程序忽略 SIGTERM／SIGINT／SIGHUP，因為 systemd 停止服務時會對整個 cgroup 送訊號，而 API 的有序收尾仍要靠它串流停止曲線。它在 SHUTDOWN 或控制 socket EOF（父程序消失）時結束；`drop()` 會先關子程序，再關 owner 和 bus。環境變數 `GIMBAL_F5_PACER=0` 可停用子程序；啟動失敗會記錄 `f5_pacer_unavailable` 事件，並改回 inline 後備。執行狀態見 `/api/status` 的 `can_transport.f5_pacer`：排程類別、計數、emission lateness p50／p99／max。

這是有依據的首選，不是未實測就保證的結論：SERVO42D 手冊寫有 F5 移動中可更新目標，但 Pan-Tilt Gimbal 實際有 CANable、SLCAN、Pi 排程和機構負載，必須驗證新目標是否造成內部減速重啟、跟隨誤差或共振。第一個硬體階段要用相同低速短行程比較 F5 連續更新與 F6 速度回授；若 F5 在同等條件下較差，保留同一 Intent API 和軌跡器，只替換 adapter。

F6 是有意義的候選／診斷路徑：

- `0xF6` 是驅動器連續速度模式，最貼近巡航；但若用它做角度／追蹤，Pi 必須再以新鮮 Encoder 位置做外層位置回授，不能只積分已命令速度就宣稱平台到位。
- 若 F5 連續目標在機構上不順或 CAN 更新品質不夠，改由同一軌跡器輸出 `v_ref` 給 F6；不得另做第二個 UI/API 控制系統。

## IMU：先成為可信回授，再進入控制

IMU 本身不會讓雲台變順。目前 LSM6DS3 固定在 Pan 平台，會跟著 Pan 轉動，但不會跟著 Tilt 負載相對 Pan 的運動。因此它只能作為 Pan 角速度及 Pan 平台振動的候選量測，不能用 Tilt 動作測它是否正常，也不能拿來代表 Tilt 或相機負載的姿態。使用前仍須校正感測器方向、零速偏移、時間戳和軸間耦合；如果要量 Tilt，需讓另一顆感測器與 Tilt 負載同轉。

LSM6DS3 預設仍是 52 Hz 觀測，可由操作者切到硬體 FIFO 最高 1660 Hz（實測 1689 sets/s、0 overrun，需 I²C 400 kHz）；GPIO27 的 INT1 未接入取樣。下游串流仍是 52 Hz 降採樣，高頻原始資料只經 `/raw-capture` 落檔，可用於辨認 26 Hz 以上訊號。下一階段應將短期原始資料與 Encoder、實際 F5/F6 寫入時間對齊，先做頻譜與延遲量測，再決定是否把 IMU 角速度以低頻、限幅的修正量併入外迴路。

這顆 6 軸 IMU 有加速度計和陀螺儀、沒有磁力計。陀螺儀適合短期角速度量測；加速度計只在重力主導且動態加速度被排除時，能低頻校正傾斜。它不能單獨長期提供絕對 yaw；積分陀螺儀必須處理零速偏移與漂移。故 IMU 不直接當無漂移角度真相，也不在未識別機構頻率前做高增益振動補償。

## 必須分軸校正的物理量

控制協定統一使用平台端度數與度／秒；每軸 adapter 各自配置馬達方向、參考座標、齒輪比、Encoder 尺度、最大角度、最大速度、加速度和 jerk。Pan 使用已確認的 6:1，軟體包絡與 Tilt 相同（無預設角度窗，只受 F5 24-bit 座標限制）。Tilt 使用使用者確認的 15:60，也就是馬達每轉 4 圈、平台轉 1 圈；位置參考擷取時依 SERVO42D F5 signed 24-bit 座標計算全部可表達的多圈範圍。這不是實體機械限位：沒有歸位或絕對機械基準時，操作者仍須確認擷取位置與所選行程安全。實機隨機測試會選用保守的有限多圈範圍，不會直接跑完整數值範圍。

共用校正表將 Pan（CAN ID 1）設為 6:1、Tilt（CAN ID 2）設為 4:1。位置控制從當前 `0x31` 座標建立臨時參考，絕不暗中送 `0x92` 或執行歸位；capture 會確認整個所選行程可表示於 F5 signed 24-bit 座標。齒輪比只在共用校正表維護，UI 與 API 不各自存一份常數。

角度軟限位需用「目前位置＋目前速度＋減速距離」提早煞車；不能只在碰到 ±90° 時突然送零。急停軟體命令、正常減速停止與人工 GPIO17 斷電是三種不同操作；自動流程不切實體電源。

## 實作與驗收階段

1. **命令流與量測基線**：修正 UI 尾端 debounce；確認每軸實際 subdivision、齒輪比／正負方向、Encoder 尺度、F5/F6 ACK 行為及 10–50 Hz CANable 實際吞吐。保存起步、定速、改速、反向、停止的同步時間序列。
2. **共用 Motion Intent + Pi 本地規劃器**：HTTP 只更新每軸最新意圖；Pi 使用單調時鐘固定週期更新 jerk-limited 參考，一個 CAN worker 單獨寫匯流排。保留序號、TTL、來源仲裁、速度租約、軟限位和可回溯事件。運行時不依賴瀏覽器每 50 ms 恰好準時。
3. **選定 actuator adapter**：對同一組軌跡，A/B 比較 F5 絕對座標即時更新與 F6 速度回授。測量位置誤差、速度誤差、超調、穩定時間、命令／回覆延遲、控制 tick p50/p95/p99/max、CAN 忙碌與丟樣；低速通過後才逐步擴大至允許平台角度和速度。
4. **IMU 回授資格化**：先確認 IMU 與要量測的軸剛性同轉；目前單顆 IMU 只對 Pan 軸符合此條件。完成軸向／零偏校正、至少 200 Hz 實際新樣本與新鮮時間戳後，再量機構共振與訊號雜訊；先只觀測，再用離線回放／模擬調整低增益修正，最後才小角度實機閉環驗證。Tilt 評估需增加與 Tilt 負載同轉的感測器。
5. **接物件追蹤**：攝影端只輸出帶信心和量測時間的新目標；追蹤器不得直送馬達。用相機幾何／視角標定將像素誤差換成平台角度，再交給同一 Intent API。測試丟框、延遲、遮擋、信心下降、重新捕捉與軟限位。

平順度驗收以感測資料而非主觀「看起來順」為準：命令與實際角度／角速度誤差、角加速度和 jerk 峰值、穩態波動、最大延遲、回授資料年齡、掉樣／晚到目標、反向超調和限位煞停距離。診斷波形放在短期記憶體環形緩衝；只有明確事件才持久保存，避免為了觀測不停寫 SD 卡。

## 本輪已知缺陷與範圍

- 已新增 `src/gimbalctl/motion/value_types.py`、`axis_planner.py`、`coordinated_planner.py` 作為**離線、純數學的軌跡核心**：共用 `MotionIntent`（angle / cruise / track / stop）、每軸遞增序號 latest-wins mailbox、角度更新用七次多項式接續位置／速度／加速度／jerk，巡航用五次速度曲線；新軌跡要通過速度、加速度、jerk、軟限位的數值檢查才會建立。`tests/motion/test_motion.py` 覆蓋軌跡限制、重定目標連續性、過期輸入減速與限位。
- **第一版已接到 API、CAN 擁有者與網頁的獨立位置模式。** Pi 控制 worker 目前以 100 Hz 排程逐筆輸出 F5，速度／加速度／jerk 受伺服端設定限制；行程末端用 Encoder 與速度回讀確認，而不是把軌跡參考值當成實際到位。200 Hz pilot 的 F5 寫入約 180–189 Hz、出現 16–18 次 deadline miss，並在 0x31 到位回讀逾時。100 Hz 實機兩次測試的 F5 軌跡約 92–100 Hz，已完成 pilot 與各 2–3 組隨機往返，端點誤差不超過 0.11°；兩次也都在長 Tilt 轉動後遇到一次 Pan `0x001` Encoder 無回覆。這證明路徑和定位可運作，但 CAN 回讀耐受度仍不足，不能宣稱完整測試、震動或噪音驗收通過。現在只在位置模式的到位回讀對單次 `0x31` timeout 重試一次，並記錄成功重試；再次無回覆仍進入 fault。
- 舊滑桿採 55 ms 尾端 debounce，使用者持續拖動時會不斷重設計時器，因此可能要停手才真的送速度命令。本輪改為最新值優先、最多 20 Hz 的節流，零速停止不等一般節流；這只修正輸入傳輸，不等於本文件的本地軌跡器已完成。
- 目前 API 每個速度請求同步送 `0xF6` 並讀 `0x32`；已量過的一次低速命令 CAN 寫入約 0.2 ms、回讀約 13.8 ms、總計約 14.1 ms。回讀證明不是馬達控制頻率，應與控制寫入分離排程。
- 目前診斷 Encoder 歷史約 5 Hz、IMU observer 52 Hz；這足以暴露慢速掉樣／漂移，不能證明高頻振動已被控制。
- 本次實機階梯使用 200 Hz；Pan 15°/s 組實測更新率 197.78 Hz、F5 寫入錯誤 0、端點誤差 0.103°，deadline miss 3.37%，0x32 讀回錯誤比例 58.71%。Tilt 15°/s 組實測更新率 195.47 Hz、F5 寫入錯誤 0、端點誤差 0.049°，deadline miss 3.44%，0x32 讀回錯誤比例 74.21%；一次有效讀回為 11 RPM，即 16.5°/s。控制器因此停止 30°/s 後續階梯。Encoder 到位與 F5 寫入通過，但速度讀回的缺口與 cap 超出結果仍需查明；目前不能宣稱高速、振動或噪音驗收通過。原始 session `5bd45fc6-cc78-4720-96d2-9471cd2b9846` 已下載並驗證全部 18 個檔案的 SHA-256。

### Phase 1 工具實作狀態

- Pan、Tilt 各有獨立 velocity／acceleration／jerk 與角度包絡設定；透過 `GIMBAL_PAN_MAX_VELOCITY_DPS`、`GIMBAL_PAN_MAX_ACCELERATION_DPS2`、`GIMBAL_PAN_MAX_JERK_DPS3`、`GIMBAL_TILT_MAX_VELOCITY_DPS`、`GIMBAL_TILT_MAX_ACCELERATION_DPS2`、`GIMBAL_TILT_MAX_JERK_DPS3` 程序環境變數覆蓋。速度上限不能超過 960°/s；未設定時，速度默認由驅動器最大 RPM（3000）與齒輪比計算（Pan 約 3093°/s，Tilt 約 4639°/s），加速度與 jerk 默認各為 100,000°/s²、100,000°/s³（測試環境在 conftest.py 緊縮至 15°/s、20°/s²、80°/s³）；Pan 與 Tilt 同一套模型，包絡預設皆由 F5 signed 24-bit 座標推導（Pan 可無限旋轉）。此設定不改變既有 F6 單軸速度模式。
- F5 速度欄位與 `0x32` 速度讀回以整數馬達 RPM 表示。速度階梯現在使用 1.0 命令比例，避免原 0.97 比例加上向下取整，讓 30°/s 在 Pan 只得到 29°/s、Tilt 只得到 28.5°/s 的人為上限。每組都記錄規劃 cap、F5 RPM 欄位及 `0x32` 讀回；實測峰值要落在 cap ±1°/s 才算達標，30°/s 因此明確要求 29–31°/s。讀回超過 cap+1°/s 會受控停止；峰值未達 cap−1°/s 會記錄結果並繼續後續安全組別。
- 每級速度 cap 同時是該級的即時上限：安全包絡使用「當級 cap + 1°/s 讀回容差」，不可借用更高速級的全輪上限。15°/s Tilt 若讀到 16.5°/s，超出 16°/s 邊界，必須停止且不進下一級。舊版曾將此結果記為失敗、但仍因 31°/s 全輪安全上限而續跑；此行為已修正。
- 位置迴圈保留 100 Hz 預設，閒置時可選 100／200／500 Hz；它量測每軸 F5 寫入間隔、F5 CAN 寫入耗時、排程 tick、忙碌 tick、missed deadline，另以 10 Hz 的 `0x32` 讀回紀錄驅動器速度。200／500 Hz 是可選的排程目標，尚無本分支實機結果。
- 路徑請求另須帶 `wait_seconds`（送出者願意等多久，見 [`gimbal-can.md`](gimbal-can.md)）；規劃完才發現已過期就不啟動。
- `POST /api/motion/position/path` 的 operator start request 為 `{action:"start", waypoints:[{pan_degrees, tilt_degrees}], t_ref_seconds, update_rate_hz}`；服務以兩軸 settled software reference pose 和 unwrapped 目標座標計算單位球座標路徑長 `L`，按 `T_ref × L / π` 將時間尺度交給既有協調 planner。response/status 的 `time_scaling` 診斷包含 `L`、requested duration、planner configured-limit minimum 及兩者比較；requested duration 不是安全時間，也不是實機到位時間。一般 operator request 不接受 `requested_duration_seconds`，該欄位仍限既有研究 owner 內部使用。
- 完全相同的 motor coordinates 回傳 `already_at_target`，不建立零時長 planner；若單位球路徑長為零但 motor coordinates 變動（例如球極純 Pan 旋轉），回傳明確 blocked 原因，不套用替代尺度。`GET /api/motion/position/path/status` 回傳 `capabilities.t_ref_path_scaling`，並附規劃與進度；`POST` 的 `action:"cancel"` 保留既有 payload。`POST /api/motion/position/update-rate` 設閒置更新率；`GET /api/motion/position/speed-trace?axis=1|2` 讀回 `0x32` 速度樣本。F6 單軸操作保持原樣。
- 更新率與速度上限分開控制。變更 100／200／500 Hz 不會改變 Pan／Tilt 的速度 cap；提高速度 cap 也不會自動提高命令更新率。
- `tools/reports/position_experiment_report.py` 會先驗證 `SHA256SUMS-FINAL`，再從位置 trace、segment 與 IMU JSONL 重算摘要。它唯讀來源目錄；校驗失敗時不輸出報告。

## Phase 1 姿態研究

- 舊 duration-policy runner（`/api/experiment/motion-duration-study`，先固定路徑比較 100／200／500 Hz，再逐步縮短路徑時間）已退役：base/status/POST 回 `410 Gone`，只保留歷史 session 的 manifest／artifact 唯讀 GET。現行研究入口為 `/api/experiment/phase1-rate-study`。背景流程見 [`gimbal-motion-phase1-study.md`](./gimbal-motion-phase1-study.md)。
- 每個候選組別都在 session 內保存位置命令、Encoder、驅動器速度讀回、UTC／monotonic 時間戳、組別摘要及 SHA-256。失敗和取消時也保留已取得的資料。
- 每組結束先確認零速，再停用兩軸 CAN 以降低閒置保持發熱；若停止或卸力讀回失敗，保留 owner 並停止後續研究。
- 新研究程式已合併，目前尚未部署；實機研究 session 尚未開始。

### 實機操作備註（F5 定時子程序）

- 驅動器在 `enable` 後會短暫自行回位；立刻擷取 position reference 會抓到移動中的座標，軸停在 `settling` 並反覆出現 `no CAN response 0x31/0x32`。`enable` 後等約 5 s 再擷取。
- 同一個 commit 的 release 目錄已存在時（例如 rollback 後想重新部署），`verify --preflight` 的 `release_destination_is_unused` 會失敗；需要新的 commit 才能重新部署。

### 狀態讀取與網頁延遲（`status_response_cache.py`）

- `/api/status`、`/api/health` 由 API 內共用一份已序列化的回應（TTL 1 s，任何寫入操作、記錄的事件、以及每次 CAN 狀態掃描發布結果（含寫入後被重置的「refreshing」占位）都會立即讓它失效，所以寫後讀不會讀到舊值，也不會把占位多留一個 TTL）。之前每個請求都重算 68 KB：deep copy、持有規劃器鎖的 runtime snapshot、JSON 編碼，約 3.4 次/s（面板、TFT、風扇、IMU 各自輪詢），每次占 GIL 約 100 ms，使控制迴圈單趟拉長到 15–38 ms，也使網頁卡頓。
- API 改用 HTTP/1.1 keep-alive；回應帶 ETag（`If-None-Match` → 304）並在客戶端接受時回 gzip。面板代理對 Pi 服務保持上游連線（閒置 20 s 後丟棄，只有 GET 會在陳舊連線上自動重試，POST 結果不明時照舊回報給呼叫端），並對網頁資源與 `/api/*` GET 做 gzip 與 ETag 重驗證。
- 實測（經 Tailscale HTTPS）：`/api/status` 300–520 ms／68 KB → 約 80 ms／13 KB；首頁 677 ms／153 KB → 約 90 ms／44 KB。F5 單趟最大間隔中位數 16 ms → 2.0 ms。

### 已否決：deadbeat 速度欄位（2026-10-09 實機 A/B）

- 假設：現行速度欄位 = 到規劃 30 ms 後位置的缺口 ÷ 30 ms，等於把規劃做一階低通（約 5 Hz）並讓驅動器參考在加速時超前 ½·a·L²（Tilt 峰值約 2 度），所以殘差與加速度成正比。改成「到規劃下一幀位置的有限差分」（deadbeat，30 ms 點只當柵欄），模擬中參考誤差降到 1 count 以下（現行約 370 counts）。
- 實機（Lyra，T_ref 0.5 s，500 Hz，A-B-A-B 各 16 條，面板正常輪詢）：deadbeat 在兩輪、兩軸都**更差**。Pan 高頻殘差中位數 86→219、55→94 mdeg，Tilt p90 1203→3248、648→2571 mdeg，10–40 Hz 頻帶與殘差 jerk 也上升。
- 解讀（推論）：模型是開環，與驅動器實際的內部參考有落差；deadbeat 的增益是 1/dt，把每幀的模型誤差放大成速度指令的抖動。現行的「遠前置＋低通」反而因為不追模型誤差而平滑。程式已移除，需要時從 git 歷史（`cab1eb8`）取回。
- 殘差與加速度成正比這一點仍成立（Tilt 加速／減速段約 200–280 mdeg，等速中段約 100 mdeg），原因待查：驅動器本身的加速度相關轉矩雜訊、機構共振，或量測基準（`cmd_pos` 為規劃位置，包含 lead 模式的追蹤動態）。
