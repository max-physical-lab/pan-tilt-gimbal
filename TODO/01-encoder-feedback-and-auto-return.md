# Encoder 回授、Polling 與 Auto-return

本計畫的檔案責任和共通架構門檻以 [05 — 軟體架構與檔案責任](05-software-architecture-and-file-scope.md) 為準。

## 目的

修復目前最重要的觀測缺口：Pi 可以高速送 F5 位置命令，但研究期間 Encoder 回讀稀疏且可能漏掉主要運動區段。目標是得到具實際接收時間戳、足夠新鮮、可重算的 Pan/Tilt 位置序列，並確保讀回不阻塞位置發送。

本工作首先改善**可觀測性**，不預先宣稱它會自動提高馬達速度或平順度。只有取得可信回授後，才評估是否用它修正外層軌跡。

## 初步檔案範圍

- 主要現有接點：`src/gimbalctl/gimbal_can.py` 的 protocol/transport、`tools/gimbal_control_api.py` 中的 F5 和 feedback 排程、`tools/gimbal_control_core.py` 的 hardware owner composition，以及 `src/gimbalctl/motion_runtime.py` 的狀態與 feedback 消費。
- 新增的 protocol codec、CAN transport/RX dispatcher、TX scheduler、Encoder cache/estimator 應分開成小型責任模組；確切 package/file 名稱在實作前根據 import graph 定案，不把新職責加到上述大型檔案。
- API/facade 只轉換 request/state contract；不得直接解析 SLCAN 或持有另一條接收執行緒。唯一 CAN owner 仍在 control-core process。
- 對應測試放 protocol、dispatcher、scheduler、feedback estimation 和 core integration 的責任層；文件更新 `docs/gimbal-can.md` 與 `docs/servo42d/` 的 runtime 支援說明，不把手冊能力誤寫成已支援功能。

## 現況與設計原則

- Gimbal 目前由 Pi 對 SERVO42D 發送 Encoder 查詢；研究時的程式目標間隔為 100 ms，另有速度回讀排程。這與數 kHz 設定下的 F5 寫入不在同一觀測尺度。
- SERVO42D 協定文件記載 `0x01` 可設定 read-only 參數週期回傳；`0x31`／`0x35` 是不同 Encoder 資料格式。必須先以實際安裝的 SERVO42D 韌體確認 `0x35` 主動回傳行為、週期單位、可用範圍及停用方式。
- 現有唯一 CAN 控制擁有者原則必須保留。禁止另外開 probe、API worker 或第二個服務搶 CANable。
- 接收迴圈與發送迴圈分離；收進的資料先更新每軸 latest-value 快照和有界環形緩衝，不等待面板或研究 API。
- 保存 raw count、frame 來源、CAN ID、控制器實際收件 monotonic timestamp、UTC、序號／缺口、有效性和接收錯誤。不得只存濾波後角度。
- 將「規劃命令」、「F5 實際寫出」、「驅動器 `0x32` RPM」、「Encoder raw position」和「由 Encoder 時間差推導的速度」分開；不可互相代替。

## 工作包 A — 收發排程基礎

1. 盤點 CAN backend 和控制核心的 TX、RX、SLCAN 序列埠讀取及鎖的所有者，畫出目前一筆 F5 和一筆 Encoder 的時序。
2. 抽出單一 RX dispatcher：能同時辨認 polling response、auto-return frame、F5／`0x32` response 和錯誤 frame；以 CAN ID + opcode 分派給訂閱者。
3. TX scheduler 接受最新 F5 setpoint、poll query 和 auto-return 設定命令，套用明確優先序及 deadline。位置 setpoint 過期時採 latest-wins，不排隊補送舊角度。
4. 為每軸提供 timestamped latest sample、有限長度 raw sample ring、讀取間隔與 age 指標；控制路徑讀快照，不直接同步等待序列埠回覆。
5. 設定樣本逾期、RX backlog、CAN 寫入逾時、連續漏讀等可觀測狀態。硬體錯誤需明確呈現，不得由估算值填補成看似連續的量測。
6. RX dispatcher 和 TX scheduler 使用窄介面及注入的 clock/transport；解析、排程及 latest-sample 狀態各能單獨測試。控制 tick 不做檔案 I/O。

## 工作包 B — Polling 基線

1. 先在不動馬達時測兩軸輪詢；記錄每軸實際回讀率、往返延遲、timeout、讀回年齡、RX 排隊及對 CAN 位置命令可用時間的影響。
2. 再做單軸低速短行程，逐步提高 query rate。Polling 回覆與位置命令交錯排程，禁止同步等待一筆回覆才允許下一筆 F5。
3. 最後做雙軸輪詢及 F5 併行負載，確認每軸頻率、兩軸公平性和寫命令 deadline。以實收 frame 時間統計，不用設定值當結果。
4. 建立 polling 回退模式，用於韌體不支援 auto-return 或 auto-return 失效時；回退需顯示資料新鮮度降低。

## 工作包 C — Auto-return 驗證

1. 單軸靜止時以單一 CAN owner 設定 `0x01` 回傳 `0x35`，從保守週期開始；讀回每個 frame 的實收 monotonic 時間，確認實際週期、抖動、重複／漏幀和錯誤率。
2. 測試回傳週期變更、停用、控制服務正常停止／重新啟動後的狀態。若設定會跨重啟或斷電保留，建立明確清理流程，避免下次 session 暗中沿用高速回傳。
3. 單軸低速運動時同時發 F5 和收 auto-return；分別觀察 TX write 間隔、RX 到達間隔、回傳延遲、serial/CAN backlog、encoder age 與 setpoint deadline misses。
4. 對每軸個別測試後再開雙軸，從 20 ms（50 Hz）開始逐級縮短週期。只有實際資料率穩定、位置命令沒有被明顯擠壓、無連續錯誤時才升級。
5. Polling 和同 opcode auto-return 的 A/B 比較分開執行，避免同一軸同時收到請求式及主動式重複 Encoder frame，混淆來源和時間。

## 工作包 D — 位置讀寫節奏

採事件驅動而非阻塞式「送出後等 Encoder 回覆」：

1. 排程 tick 開始時讀取目前最新 Encoder 快照，並檢查 age／sequence。
2. 規劃器從靜態目標及最新可信狀態產生下一個平滑位置 setpoint。
3. TX scheduler 發送最新 F5；記錄排程時間、實際寫入開始／結束時間與目標序號。
4. RX dispatcher 持續接收上一段運動期間到達的 Encoder frame，記錄實收時間和 raw counts。
5. 下一 tick 使用最近的有效回讀；沒有新資料時明確標示 stale，不能把上一個值複製成新樣本。

這保留「讀上一個、發一個新的、再讀上一個」的節奏感，但不強迫每次 F5 都有一筆一對一 Encoder 回覆。回傳事件率和命令率分別量測；若硬體只能低頻回傳，不製造假的對齊資料。

## 分析與驗收

- 從原始 Encoder counts 和其實際接收時間重算角度、速度、更新間隔與到位時間；速度估算採時間戳差分及明確的濾波設定，raw 和 filtered series 都保留。
- 報告每軸設定頻率及實測頻率、inter-arrival p50/p95/p99/max、freshness age、缺序／錯誤數、TX/RX 負載、F5 deadline miss、命令寫入延遲和 Encoder 差分速度。
- 至少覆蓋靜止、正向、反向、短行程、雙軸同動、起停，以及從 auto-return 回復 polling 的狀態。
- 驗收要求：RX 不阻塞 F5 tick；每筆資料來源和實收時間可查；高回傳頻率下寫命令的時序有獨立統計；取消／故障後 auto-return 狀態可預期；重算工具能由 raw JSONL 重現結果。
- 不以 `0x32` 整數 RPM 作為位置軌跡真值；它可當獨立比較訊號。沒有足夠的運動中 Encoder 樣本時，結果必須標成峰值無法確定，而不是把讀回最大值稱為真實峰值。

## 離線 Encoder JSONL 分析器（2026-10-03）

新增 `tools/gimbal_encoder_log_report.py`，只讀解析 `gimbal_sweep_runtime` 封存的 `encoder.jsonl`；不開 CAN、不要求硬體，也不修改輸入檔。輸入需包含 `node_id`、`raw_encoder_sample_available`，以及可用樣本的 `raw_encoder_counts_0x35`、`raw_encoder_sample_sequence`、`raw_encoder_sample_source`、`raw_encoder_received_monotonic_ns`、`observed_monotonic_ns` 和 `raw_encoder_age_seconds`。執行例：

```sh
uv run python tools/gimbal_encoder_log_report.py /path/to/run/encoder.jsonl --stale-after-ms 50 --format json
```

報告依 node 與來源分類可用／不可用／不完整列、封存中唯一樣本的接收間隔與觀測率、快照觀測率、保存及由 monotonic 時間重算的樣本年齡、重複／倒退序號、封存未記錄的序號缺口，以及使用明確 `--stale-after-ms` 門檻得到的 stale 觀測數。缺少收件時間戳的樣本會列入缺失數；間隔只由相鄰序號計算，不跨過缺時間戳的樣本，且只有所有唯一樣本都有有效且遞增的收件時間戳才報告封存觀測率。Stale 判定優先用有效的重算年齡，否則使用封存年齡。Malformed JSON 會保留行號並列為診斷；不完整或時間戳無效的列不會補值。

**判讀限制：**既有 `encoder.jsonl` 記錄的是 API 當時取得的 latest sample snapshot，不保證封存每一個收到的 0x35 frame。因此報告頻率名稱是「archived-observation rate」，不能當成馬達完整 CAN RX 率；序號缺口表示該序號未出現在這份封存，不能據此宣稱 CAN 丟幀。Monotonic 時間只可在同一主機開機／session 範圍內比較。速度階梯工具的 `encoder-readbacks.jsonl` 是 0x31 motion trace，不是這個工具的輸入。

這個離線工具與合成 fixture 測試完成，只完成可重算分析的軟體基礎。Lyra 已完成多輪 50 ms 設定的靜止 polling canary；較早兩輪與後續複驗的重算結果均記於下方。這些資料都不代表 polling 最大速率或運動負載已驗證。

## Phase 1 full-frame Encoder archive 報表（離線軟體切片完成）

新增 `tools/phase1_encoder_archive_report.py`，輸入 Phase 1 evidence session 的 `encoder-evidence/<session-id>/` 目錄，讀取實際 `pan-tilt-gimbal.phase1-study.manifest.v1`、`events.jsonl` 和 `samples.jsonl`。它和上方既有工具分析不同資料契約：舊工具分析 `gimbal_sweep_runtime` 的 latest-snapshot `encoder.jsonl`；此工具分析 Phase 1 capture drain 的完整封存樣本與 gap events，不修改或取代舊工具。

執行例：

```sh
uv run python tools/phase1_encoder_archive_report.py /path/to/encoder-evidence/<session-id> --format json
```

報表核對 manifest schema、兩個 JSONL 檔的 SHA-256／大小／行數和 `SHA256SUMS`；依軸列出 `0x35` 封存樣本來源、有效接收間隔 p50／p95／p99／max、封存觀測率、由相鄰樣本 raw-count 差與有效接收時間差計算的 motor-encoder counts/s，以及缺列／格式錯誤／重複序號／時間戳異常。每筆 raw frame 會重用 CAN 協定解碼器驗證 MKS checksum、0x35 signed-48 count 是否與 `raw_counts` 一致，並以封存的 node_id 作 checksum 輸入；frame data 本身不含 CAN arbitration ID，因此不能獨立認證實際傳送節點。frame 不合格時該筆 count 不參與速度統計，資料完整度降為 partial。counts/s 是兩筆已封存端點間的平均斜率，不是瞬時速度。raw `0x35` 沒有和 `0x31` 平台座標或齒輪比對齊，所以只報 counts/s，不換算 Pan／Tilt 平台角速度。可用區間跨過 process-sequence gap 時會保留區間數值並標成 partial；缺少、重複或倒退時間戳不會補值，整體速率在不具備至少兩筆無歧義遞增時間戳時標為 unavailable。manifest／檔案完整性未驗證時，即使可讀列能算出數值，也只標 partial。

報表另外整理 `encoder_ring_gap`、`encoder_archive_incomplete` 的捕捉／寫檔失敗資訊、manifest 的 accepted/written 差額及跨兩個 JSONL 檔的 archive ingestion sequence 缺口。process sequence gap 和明確 ring-gap event 可能描述同一批缺列，不可把不同欄位直接相加。`software_receive_sequence` 是此控制 process 配發的接收樣本序號，不是 SERVO42D 裝置 frame counter；archive／ring 缺口表示軟體擷取或保存沒有留下某些記錄，不能單獨證明 CAN 線上丟包。即使 manifest 雜湊完整，封存觀測率也不是完整 CAN RX 頻率或驅動器實際發送頻率。

**完成邊界：**這完成 manifest.v1 full-frame evidence 的離線完整性檢查和可重算統計工具，對合成的完整、partial、缺欄、錯誤 JSONL、缺 artifact、重複／倒退 timestamp、process/ring/archive gap cases 有專項測試。工作包 B 現有多輪 Lyra owner-backed 靜止 polling canary，但不包含運動中的 polling；工作包 C 的 auto-return 實際週期、A/B、停用與重啟清理，以及工作包 D 的低速／雙軸負載 RX/TX 交錯和資料新鮮度仍待實測。因此 TODO/01 仍未完成。

## 軟體接線與發布閉包進度（更新 2026-10-04）

已在既有 monolithic CAN owner 的 `ApiState.bus_session()` 接入 `CanOwnerRuntime`，由同一個 `SlcanBus` 組裝 RX dispatcher、`EncoderFeedback` 和 TX scheduler；F5 setpoint 與 0x35 query 走有界寫入介面。位置 tick 先記錄最新已收快照，再發 F5，最後才以每軸 20 ms 軟體間隔盡力輪詢；遇到 TX 忙碌或 tick 餘裕不足時丟棄 query，不排隊。輪詢寫入預算最多為週期 10%，並不超過下一 tick 餘裕的一半。此快照僅供 telemetry，沒有回饋到 trajectory planner。既有狀態、實驗讀值和速度估計改用 0x35 回覆的原始 counts、sequence 與實際接收時間，避免同一 opcode 同時被同步讀取及訂閱器消費。

軟體接線、owner-bound auto-return 設定／讀回端點及 fake-bus/API contract tests 已存在。Encoder/CAN 模組 `can_owner_runtime.py`、`can_rx_dispatcher.py`、`can_tx_scheduler.py`、`encoder_feedback.py`、`encoder_velocity.py` 均已列入 canonical monolithic control-runtime artifact closure。Lyra control-runtime release `eeaf0fa…`（source `22dc9f47df27fa22871eb677d22b96d6ad19401c`）包含 owner-bound `POST /api/motor/encoder-auto-return` 設定／讀回 endpoint，以及靜止 auto-return raw-frame capture API；該版本已完成一次 ACK-confirmed 靜止雙軸 canary。此證據只涵蓋本次設定、封存觀測和停用清理，不代表 polling/auto-return A/B、動態負載或最大回傳頻率已驗證。

Lyra 已完成多輪 owner-backed 靜止 polling capture，實測細節見下方。靜止 auto-return raw-frame capture API 也已發布：`POST /api/experiment/encoder-auto-return-capture`（start/cancel/finalize）及 `GET /api/experiment/encoder-auto-return-capture/status`。它只透過既有 CAN owner 設定 0x01、要求 ACK 和狀態讀回，使用同一個 RX ring 保存來源標記為 `auto_return` 的完整 0x35 frame，結束時 ACK 停用並確認 readback 後才封存 complete；poll/source 混淆、owner 變更、ring/archive gap、設定／停用或 worker 失敗都只能得到 partial。此 API 不發馬達命令。下方另記錄一輪靜止雙軸 auto-return canary；它是工作包 C 的初始實機證據，不代表整個工作包完成。

尚未完成低速／運動中的 polling 或 auto-return、雙軸 F5 負載下 TX/RX 頻率與 sample age、polling/auto-return A/B、auto-return 週期變更和控制服務重啟後的狀態驗證。不得把設定間隔或 auto-return 請求週期當成實際收到的頻率。Poll 和 auto-return 仍是 telemetry，不提供和每筆 F5 一對一的回讀，也不是 planner 閉迴路回授；本計畫維持未完成。

## Owner-backed 靜止 polling capture（已發布並完成一輪實機 canary）

透過既有 monolithic CAN owner 增加 `POST /api/experiment/encoder-poll-capture`（`start`／`cancel`／`finalize`）及 `GET /api/experiment/encoder-poll-capture/status`。服務只向 owner 的有界 poll scheduler 提交 0x35 查詢，再由既有 RX ring 與 Phase 1 append-only evidence/archive 保存每筆實收 frame；不另開 CAN、也不切換馬達電源、使能或位置。預設每軸請求間隔 50,000 µs；新欄位 `poll_interval_us` 接受 1,000–1,000,000 µs，舊 `poll_interval_ms` 呼叫仍接受 20–1,000 ms，兩欄不能同時提供。這些值只表示排程目標，不代表實際收到頻率。起始檢查須讀回 GPIO17 開啟、兩軸 CAN disabled、RPM=0、沒有 position reference／motion／速度 lease，且每軸 auto-return 已確認 disabled。擷取期間保留單一 session，阻擋一般馬達、位置、auto-return 與 GPIO17 變更；取消或安全 stop 會使 session 以 partial outcome 封存。Owner 更換、capture ring 缺序和 archive 丟列會保留為明確 partial 原因。每筆 frame 保存收到時間、來源、process receive sequence、request sequence 與完整 0x35 frame bytes。

無資料缺口且操作者正常 finalize 時，manifest 以 `stationary_encoder_capture_completed` 標為 complete；這只表示靜止取樣證據封存完整，不代表 Phase 1 動態研究完成。取消、owner 更換、ring gap 或 archive loss 仍標為 partial。此 outcome 透過 archive sealer 的明確 opt-in 加入，既有 frozen motion-study outcome 集合維持不變。

### Owner-bound polling 排程里程碑（程式切片，尚待合併與實測）

`StationaryEncoderCaptureSession` 為每個 CAN node 維護獨立 monotonic absolute deadline，deadline 以整數微秒表示；Pan/Tilt 各自根據該軸實際 poll attempt 推進，下軸寫入耗時不會改寫另一軸的相位。首次 poll 安排在 session 起始時間加一個完整週期，讓 owner 先前的每軸 `last_poll_requested_at` guard 自然走完；`CanOwnerRuntime` guard 保留為最後一道防線，若發生 `rate_limit_not_due`，它仍會在 `poll_attempt_outcomes` 中獨立計數。若 worker 落後至少一個完整週期，過期 slot 會計為 `poll_deadline_misses`，deadline 直接跳到未來，不補送一串 catch-up polls。微秒設定與每軸排程 miss 數會寫進 session status 和 evidence event；`poll_interval_ms` 只對整數毫秒提供相容值，非整數毫秒時為 null。

離線假時鐘驗收門檻包括：50 ms 雙軸長序列不因共同 cycle 使 Tilt 系統性被 guard 拒絕；12,500 µs（80 Hz）每軸沒有提前排程且無補送 burst；延遲週期有可核對 miss 計數；起始時距 owner 最近輪詢不足一週期也不會提早查詢。設定更快週期只能用來量測能力，是否達標依封存 Encoder receive timestamps 的實測率和 deadline/rate-guard 統計判斷。

**實測界線：**此程式切片本身不含 Lyra deploy 或硬體測試；當時既有的 50 ms capture 都由舊共同-cycle scheduler 產生，不能當成 per-axis deadline 修正的驗證。後續已完成 12,500 µs 靜止雙軸 capture，結果列於本文件 2026-10-04 cadence ledger；實測約 73 Hz／軸，低於 80 Hz 排程目標，故只記為完整的靜止量測，不列為「80 Hz 可用」。較快週期結果同樣見該 ledger。F5 併行負載和動態資料新鮮度仍待實測；不得把 fake-clock 通過寫成實機達標。

### 實機靜止 polling canary（2026-10-04）

- 發布：Lyra release ID `f0682202529fca4b971c83f5652759a4ebd32fb090e14515cbaf1e4c13fb1b32`；source commit `55bf658fae9ec49c850a31d06a771b9154f5a6c0`。
- Session：`stationary-encoder-7c19e7c3128d470c8fa21c1fded38137`，UTC `2026-10-04 04:40:21.860` 至 `04:41:38.224`；每軸請求間隔設定 50 ms。當時 GPIO17 為 on、兩軸 driver disabled 且 0 RPM，auto-return 確認 disabled；本輪沒有下達馬達位置或速度命令。
- 封存 2,846 筆 raw `0x35` frame：Pan 1,517、Tilt 1,329；報表估算 archived-observation rate 分別為 19.875 Hz、17.410 Hz。每筆 frame checksum 與 signed-value 驗證通過；manifest、檔案雜湊均驗證完成，ring gap、archive gap、缺列與 accepted-but-not-written 數均為 0。
- Pan 接收間隔 p50／p95／p99／max：50.021／53.447／72.497／79.863 ms。Tilt：50.664／100.066／102.078／664.405 ms。Tilt 有一個觀測區間的 process request-sequence delta 為 2；其 raw encoder count 沒有變化。
- 資料目錄：`experiments/research/stationary-encoder-7c19e7c3128d470c8fa21c1fded38137/`，包含 `REPORT.md`、`REPORT.json` 與原始 `encoder-evidence/`。`experiments/` 受 `.gitignore` 排除，原始資料留在本機，不會隨本文件 commit。

**判讀限制與未完成項目：**以上是控制 process 封存的觀測，不是 CAN 線上的完整 RX frame 總數，也不是馬達提供的裝置 frame counter；即使所有封存 raw frame 都通過 checksum，也不能由此證明沒有未被程式觀測到的線上 frame，或推定可達的最大 polling rate。此結果只代表一次靜止 50 ms polling canary，不能外推到運動期間。尚未完成 polling／auto-return A/B、auto-return 實際週期和停用／重啟清理驗證，也未完成低速運動或雙軸 TX/RX 負載測試；這些仍是本計畫後續工作。

### 實機靜止 polling 延遲 canary（2026-10-04）

- 發布：Lyra control-runtime release `87533709f2fc7f6097e7741a9a81e729fb7be42873c8a3f587890ff153b1de42`；source commit `2afa16f6745cc1d3c39d0107e73a9383c41850c1`。
- Session：`stationary-encoder-95ffe73729a24baf99cf8bf7d205dc3b`，UTC `2026-10-04 06:06:01.381851` 至 `06:07:31.333147`（約 89.951 秒），每軸 poll 間隔目標 50 ms。開始前 GPIO17 開啟、兩軸 CAN disabled、0 RPM、auto-return disabled；沒有位置或速度命令。結束時兩軸仍為 disabled、0 RPM。
- Manifest state `complete`，3,316 個 raw `0x35` samples（Pan 1,783、Tilt 1,533）全數封存。兩軸 raw frame checksum 均通過，archive/hash 完整性驗證通過；沒有 invalid/incomplete sample、frame checksum error、ring/archive gap 或 accepted-but-not-written 記錄。
- Poll 排程接受／跳過：Pan 1,718／69；Tilt 1,481／306。Pan archived-observation rate 19.824 Hz，接收間隔 p50／p95／p99／max 為 50.033／54.500／75.723／121.118 ms。Tilt rate 17.051 Hz，間隔為 50.691／100.339／101.333／606.266 ms。
- 新增的 matched software poll request-to-receive latency：Pan 1,783 個有效匹配，p50／p95／p99／max 為 1.458／2.927／5.250／8.502 ms；Tilt 1,533 個有效匹配，為 1.360／2.901／4.843／12.261 ms。Tilt request sequence 缺口為 425，且有一次 timeout，因此 latency 分類為 `partial`，即使所有已封存的樣本都可以驗證。此缺口與 timeout 是 poll 請求／回覆層的證據，不是 archive 丟列或 CAN 線上丟幀的直接證明。
- 資料目錄：`experiments/research/stationary-encoder-95ffe73729a24baf99cf8bf7d205dc3b/`，含 analyzer 產生的 `REPORT.md`／`REPORT.json`、本次 `SESSION.md` 復盤摘要和原始 `encoder-evidence/`；`experiments/` 為 gitignored 本機研究資料。Worker 的 accepted/skipped 計數和封存樣本數是不同統計，不假定它們一對一。

**判讀限制與未完成項目：**Latency 是從軟體 `PollTicket` 建立時的 monotonic timestamp，到 control process 收到 0x35 frame 的 monotonic timestamp；它不是 wire-level exact RTT，因 SERVO42D `0x35` response 沒有 query sequence，配對依賴唯一 owner 內的軟體 pending ticket。Archived-observation rate 只描述封存樣本，不等於完整 CAN RX 率或馬達發送頻率。雖然這輪顯示已匹配 polling response 的 process latency 約為數毫秒，接收率仍落後 50 ms 目標，尤其 Tilt 有大量 scheduler skips、一次 timeout 和 425 request-sequence gap；目前不能把它歸因為某個單一硬體瓶頸。此靜止測量沒有 F5 運動負載，無法回答資料新鮮度及公平排程在位置命令並行時的表現。Polling 排程、freshness 和原因定位仍未解決；TODO/01 維持未完成。

### Auto-return preflight failure diagnostics（獨立待辦）

Auto-return capture preflight 若因軸狀態不符回 HTTP 409，目前 API 只保留錯誤字串；原始逐軸 readback、接收時間／age 和已成功讀到哪些軸沒有進入 append-only archive，難以復盤服務回報與直接 preflight 讀值矛盾。後續應獨立加入 typed failure contract：每軸保存 readback 原值、source、request/receive monotonic timestamp、freshness、軸狀態摘要，以及成功／partial／failed outcome 和穩定 reason code；以現有 capture archive 寫入 terminal partial/failure event，HTTP 409 同時提供穩定 error code 與結構化 details。API 層只序列化 typed result，不在 `gimbal_control_api.py` 加 logging/研究判定。此診斷待辦尚未實作，也不代表要以重試取代矛盾調查。

### 單一 polling producer 修正後的 50 ms 靜止 canary（2026-10-04）

- 修正：擷取期間抑制背景 `motor_status` 更新呼叫 `request_next`，避免 status refresh 和 capture worker 同時當 polling producer；狀態端仍回報 owner 的最新 Encoder sample。部署 release `2788e462913475aed5575c22749c0e1fe73e98ea5b1d74bbbf3ec646f42d4f21`，source commit `e2b3d26f19a21767501c22e89ae237db46b111e7`；`verify --manifest` 通過。
- Session：`stationary-encoder-b7fb8013a36c4c3e865c59301427748f`，UTC `2026-10-04 06:27:00.770` 至 `06:29:21.974`（約 141.2 秒），Pan／Tilt 輪詢間隔目標均為 50 ms。起始時 GPIO17 開啟、兩軸 driver disabled 且 0 RPM、auto-return disabled；沒有位置或速度命令。
- 封存完整：manifest accepted/written 5,246/5,246（含 5,242 個 samples、4 個 events），無宣告遺失；下載的 `samples.jsonl`／`events.jsonl` SHA-256 與 manifest 相符，離線報告 integrity `verified`。
- Pan：2,800 個 observation，19.824 Hz；間隔 p50／p95／p99／max 為 50.186／52.584／56.529／99.070 ms；匹配 software request-to-RX latency 為 1.515／3.419／6.281／13.742 ms。poll worker 接受／跳過 2,800／1。
- Tilt：2,442 個 observation，17.295 Hz；間隔為 50.691／100.365／102.904／603.964 ms；匹配 latency 為 1.412／3.453／6.237／20.006 ms。poll worker 接受／跳過 2,443／358；另有一個 request sequence（1793）沒有出現在 archive，故 latency 證據為 partial。
- 判讀：背景 status producer 被抑制後，Pan 幾乎達到 50 ms 設定週期；Tilt 仍有大量 worker skips 和一筆 request／response 對不上，因此第二個 producer 不是唯一原因。已匹配回覆的軟體延遲仍低，剩餘問題偏向排程／背壓造成的取樣機會缺失，並可能有一筆未觀測回覆；由於 0x35 沒有 query sequence，不能據此認定 CAN 線上丟幀或精確判定該筆回覆歸屬。完整復盤、原始證據和重算報告留在本機 gitignored 目錄 `experiments/research/stationary-encoder-b7fb8013a36c4c3e865c59301427748f/`。
- 收尾：兩軸仍 disabled、0 RPM；手動關閉 GPIO17 後讀回 physical level low，關電前 F6 stop readback 均為 0 RPM、兩軸 disable ACK 成功、auto-return disable 已 ACK/readback。斷電後狀態 API 將 auto-return 標為 unknown，這是掉電後無法讀回的預期狀態，不代表關電前停用未確認。

**後續：**下一步應針對 Tilt scheduler/backpressure 的跳過條件和單一 producer 下的 request／response 對應作小範圍量測；在釐清前，不把 50 ms polling 當成兩軸都穩定可用的讀取率，也不進入高頻位置閉迴路研究。此 canary 是靜止測量，尚未驗證 F5 TX/RX 共存、運動時資料新鮮度、polling／auto-return A/B 或 auto-return 重啟清理；TODO/01 維持未完成。

### 實機靜止 auto-return canary（2026-10-04）

- 發布：Lyra control-runtime release `eeaf0fa…`；source commit `22dc9f47df27fa22871eb677d22b96d6ad19401c`。capture 由該版本的既有 monolithic CAN owner 執行。
- Session：`stationary-auto-return-322f23b90ad74d4e819c2f456ca678d8`，UTC `2026-10-04 05:39:31.144162` 至 `05:40:25.970256`（54.826 秒），兩軸設定 50 ms。開始前兩軸 auto-return 均由 ACK/readback 確認 disabled；擷取前置檢查讀回 GPIO17 開啟、兩軸 CAN disabled、RPM=0。整段沒有位置或速度命令。兩軸啟用設定均收到 ACK 並讀回 50 ms；結束時兩軸停用均收到 ACK 並讀回 disabled，cleanup confirmed。
- 封存 Pan 1,097、Tilt 1,099 個 raw `0x35` frame。archived-observation rate：Pan 20.046335 Hz、Tilt 20.094510 Hz。接收間隔 p50／p95／p99／max：Pan 49.8853／50.6292／51.9689／57.3425 ms；Tilt 49.7648／50.6066／52.8933／56.7966 ms。所有封存 frame checksum／signed count 驗證通過；0 invalid timestamp、0 process-sequence gap、0 ring/archive loss。Manifest state 為 complete，samples/events 雜湊均驗證通過。
- 本機資料：`experiments/research/stationary-auto-return-322f23b90ad74d4e819c2f456ca678d8/`，含 `REPORT.md` 和原始 `encoder-evidence/`。目錄受 `.gitignore` 排除，原始資料留在本機。

**判讀限制與未完成項目：**這是控制 process 封存的 archived-observation rate，不是完整 CAN wire RX 數或馬達裝置 frame counter；checksum 與 archive 完整只能驗證已封存資料。這輪是馬達靜止、無 F5 負載的 50 ms 雙軸設定 canary，不能證明動態追蹤、F5 共存時序、可達最大頻率、CAN 漏幀率或 polling 相對 auto-return 的優勢。雖然本輪停用 ACK/readback 成功，仍需驗證週期變更、polling/auto-return A/B 及控制服務重啟後狀態。TODO/01 仍未完成。

### 2026-10-04 post-deploy polling canary attempt (capture did not start)

- **發布驗證：**Lyra 已部署 runtime source commit `61fcbcb`，release ID `2cea39f…`；部署後 `release verify` 通過。這只證明 release/runtime gates 通過，不代表 canary preflight 或 polling capture 成功。
- **啟動結果：**20 秒 canary harness 在 client 端先查 `/api/status`，之後因狀態檢查失敗而中止；它沒有送出 `POST /api/experiment/encoder-poll-capture`，專用 capture endpoint 與其 preflight 均未執行。每次開啟馬達電源後，API 自動做 unknown-state reconciliation，等待 node 1 的 `0x01` ACK 逾時。可用證據只能確認當時 `/api/status` 未能確認兩軸都 disabled 且 0 RPM；沒有可引用的逐軸 status 數值。
- **受控重試：**等待 1.5 秒後手動設定 `period_ms=0`，Pan、Tilt 都收到 ACK，並開始收到 polling samples。隨後 client 再查 `/api/status`，仍未能確認兩軸都 disabled 且 0 RPM，因此 harness 在發出 capture POST 前中止。capture endpoint／preflight 沒有被呼叫；這些 samples 只證明有 polling 回覆到達，不構成可用的靜止基線或完整 session。
- **安全收尾：**停止重試後執行 power-off cleanup，依序為：送 F6 零速度命令；讀取 `stop_readback_rpm`，得到 Pan 52 RPM、Tilt 13 RPM；送 F3 disable 命令，兩軸均收到 ACK；最後關閉 GPIO17 並實際讀回 low。沒有再做 power-on 或 capture retry。
- **判讀限制：**沒有足夠穩定、可對齊的 Encoder 證據確認期間是否發生實際機械運動，因此不宣稱馬達有移動。非零速度讀回代表當時狀態異常且不能視為安全停穩，需在後續操作前查明；driver disable ACK 本身也不能推翻該速度讀回。由於電源已關閉且沒有後續穩定樣本，不能據此定位成 CAN、驅動器或馬達故障。

**後續狀態：**本次沒有有效 polling capture，也沒有新增可分析的完整 session。當時裝置維持 GPIO17 low。後續以有界 `0x01` disable 重試修正啟動時序並通過一次短暫實機 canary，詳見下方；polling capture、資料新鮮度及運動期間收發共存仍未驗證，TODO/01 維持未完成。

### 有界 power-on reconciliation retry 與實機 canary（2026-10-04）

- **程式切片：**commit `ba75c8a1b1a1b372a717a87f7e5ebaafd18f83a3`。唯一 CAN owner 對每軸 `0x01` disable ACK timeout 最多重試一次，兩軸共用 2 秒總操作預算；dispatcher 對未排序 ACK 的 quarantine 會先隔離晚到 ACK，避免晚 ACK 被誤認成重試回覆。任一軸狀態仍未知時，owner 全域禁止 Encoder polling；兩軸都 ACK 後才解除。例行 reconciliation 遇到已知停用狀態不會暫停 polling。
- **離線驗收：**`test_can_owner_runtime.py` 21 項通過；加上 motion API、stationary capture 和 encoder feedback 整合測試共 146 項通過。Ruff 與 `git diff --check` 通過。4 個 socket `ResourceWarning` 出現在既有 power-on API 測試的清理階段，沒有測試失敗。
- **部署：**Lyra release `42baf870c44e1816ddc28d4a1e389df078cdfa03bed509b250acfd8a4c25174f`，來源 `ba75c8a`。正式 `verify --manifest` 通過；control API 與原先已 active 的 panel 均恢復 active。運行身分、release artifacts 和 API health 一致；部署未送 CAN／馬達命令，GPIO17 維持 low。之後的短 canary 是獨立操作。
- **實機 canary：**2026-10-04 07:33:58.225–07:33:59.500 UTC。啟動前新鮮狀態確認 GPIO17 low、experiment idle、沒有 coordinated path。送出 power-on 後 API 回傳 `power_on_encoder_state=disabled_acknowledged`，確認兩軸 `0x01` auto-return disable ACK；約 1.22 秒後觀察到 CAN axis response。期間未送位置或速度命令，未啟動 polling capture。隨即以 manual power-off 收尾：Pan、Tilt 各自 F6 零速度後的速度讀回均為 0 RPM，各自 F3 disable ACK 收到 `[1]`，GPIO17 physical readback 為 low。canary 約 1.26 秒供電，沒有留在保持狀態。
- **判讀邊界：**這次證明實機 power-on reconciliation 可在延遲 CAN 啟動期間恢復並取得兩軸 disable ACK，且安全收尾讀回成功；沒有 Encoder frame capture、polling rate 或 F5 運動負載，不代表 polling／auto-return A/B、資料新鮮度或移動中的 TX/RX 共存已驗證。下一步在相同受控前置條件下重試專用靜止 polling capture，且只有 endpoint 自己的 preflight 通過才開始保存樣本。

### Polling capture 重試成功：靜止雙軸 50 ms canary（2026-10-04）

- **部署與啟動狀態：**部署 source commit `4282b3f`，release ID `a2fd8abbdf763493eaab240779d204d58bc4deab63de63b4fdbee3922ebc6ba5`；線上 `verify` 通過，運行 PID `1737560`。部署期間 GPIO17 未被改動。power-on reconciliation 回報 `disabled_acknowledged`；兩軸 F3 disable 均收到 `[1]` ACK，`stop_readback_rpm` 均為 0，之後才啟動靜止 polling capture。
- **Session 與封存完整度：**`stationary-encoder-aaab21f3941a4f00a64584b1a554d7be`，每軸 interval 設定 50 ms，UTC `2026-10-04T07:48:48.999428Z` 至 `07:49:31.342841Z`（約 42.34 秒）。Manifest 為 complete/sealed；1,547 個 Encoder samples accepted/written（Pan 842、Tilt 705），archive/ring gap 均為 0，檔案 checksum 和 `SHA256SUMS` 驗證通過。原始封存位於 gitignored 本機目錄 `experiments/research/stationary-encoder-aaab21f3941a4f00a64584b1a554d7be/encoder-evidence/stationary-encoder-aaab21f3941a4f00a64584b1a554d7be/`。
- **Pan：**封存觀測率 19.904 Hz；接收間隔 p50／p95／p99／max 為 49.986／51.827／55.088／62.057 ms。匹配的軟體 poll-ticket 建立至 process RX 時間 p50／p95／p99／max 為 1.455／2.660／5.068／10.578 ms。
- **Tilt：**封存觀測率 16.661 Hz；接收間隔 p50／p95／p99／max 為 50.639／100.446／102.003／110.845 ms。匹配的軟體 poll-ticket 建立至 process RX 時間 p50／p95／p99／max 為 1.446／2.815／4.818／10.104 ms。Capture poll-ticket 計數為 705 accepted、137 `rate_limit_not_due`。
- **不可混用的另一組計數：**capture finalize 後 API cumulative Encoder feedback 計數為 Pan 899、Tilt 762，對應量測率 9.50／8.05 Hz；兩軸各 0 timeout、1 backpressure。這是 API 累積 feedback/rate-limit 計數，範圍與統計口徑不同於本 session 的 archive samples、capture poll-ticket accepted/skipped 計數；不可互相替代或合併計算。
- **重試結果與判讀：**這是修正啟動時序並部署後，成功重試的完整靜止 polling capture。Tilt 仍有較低封存觀測率、約 100 ms 的常見間隔及 `rate_limit_not_due`；匹配回覆的軟體延遲則約數毫秒。完整封存和 checksum 只驗證應用程式觀察並寫入的資料，不證明 CAN 線上所有 frame 均已收到，也不等於實際馬達發送頻率。

**未完成項目：**本次僅是靜止 50 ms polling canary。Polling/auto-return A/B、速率與 backpressure 成因、運動期間 Encoder freshness，以及動態 F5 TX/RX 共存仍未驗證；TODO/01 維持未完成。

### 2026-10-04 靜止 Encoder 讀取間隔複驗（50／12.5／10／5 ms）

對本機 `experiments/research/` 中所有符合本輪目標間隔的 8 份封存重新執行 `tools/phase1_encoder_archive_report.py`，並逐份用 `shasum -a 256 -c SHA256SUMS` 重驗原始 `events.jsonl`、`samples.jsonl`。8 份報表均為 `integrity=verified`、無 diagnostics；manifest 均為 complete、accepted=written、沒有宣告資料遺失，所有封存樣本的 0x35 frame checksum／signed-count 驗證通過，沒有封存 sequence gap 或無效樣本列。以下的「觀測率」都只表示**控制 process 留在 archive 的 distinct Encoder observations**，不代表 CAN 線上完整 RX 率、裝置實際發送頻率或馬達可達上限。各輪均為靜止擷取，不能外推到運動或 F5 負載。

表中每軸欄位依序是「封存觀測率 Hz；收件間隔 p50／p95／p99／max ms」。

| 模式與排程目標 | Session ID | Pan | Tilt |
|---|---|---|---|
| Polling 50 ms | `stationary-encoder-7c19e7c3128d470c8fa21c1fded38137` | 19.875；50.021／53.447／72.497／79.863 | 17.410；50.664／100.066／102.078／664.405 |
| Polling 50 ms | `stationary-encoder-95ffe73729a24baf99cf8bf7d205dc3b` | 19.824；50.033／54.500／75.723／121.118 | 17.051；50.691／100.339／101.333／606.266 |
| Polling 50 ms | `stationary-encoder-b7fb8013a36c4c3e865c59301427748f` | 19.824；50.186／52.584／56.529／99.070 | 17.295；50.691／100.365／102.904／603.964 |
| Polling 50 ms | `stationary-encoder-aaab21f3941a4f00a64584b1a554d7be` | 19.904；49.986／51.827／55.088／62.057 | 16.661；50.639／100.446／102.003／110.845 |
| Auto-return 50 ms | `stationary-auto-return-322f23b90ad74d4e819c2f456ca678d8` | 20.046；49.885／50.629／51.969／57.342 | 20.095；49.765／50.607／52.893／56.797 |
| Polling 12,500 µs (80 Hz target) | `stationary-encoder-8c6227db6e274a63a468fd738306ecb8` | 73.337；13.332／17.699／22.018／37.828 | 72.891；13.290／18.137／22.885／52.391 |
| Polling 10,000 µs (100 Hz target) | `stationary-encoder-488ec220b6b14627bd1859417ee51d3e` | 91.107；10.245／15.852／21.348／50.181 | 88.998；10.341／15.900／25.315／527.606 |
| Polling 5,000 µs (200 Hz target) | `stationary-encoder-1ebeff76f1ae48979def07e4a466ba25` | 159.315；5.308／11.572／20.600／47.958 | 152.099；5.321／12.105／22.978／519.143 |

這些值顯示排程目標縮短時，平均封存觀測率有上升；但兩軸都沒有達到目標率，且尾端間隔不穩。尤其 10 ms 的 Tilt 和 5 ms 的 Tilt 各有一次超過 0.5 秒的最大間隔；即使其它百分位較短，不能把中位間隔當作穩定週期。50 ms polling 的 Pan 約 19.8–19.9 Hz，而 Tilt 約 16.7–17.4 Hz；Tilt 約 100 ms 的 p95 在四輪中重複出現。唯一 50 ms auto-return 靜止樣本在兩軸都約 20.1 Hz，間隔尾端也較集中；但它不是同時段、同條件的 polling A/B，不能據此判定 auto-return 優於 polling。

**5 ms / 200 Hz polling 細節：**session 約 30.38 秒，Pan／Tilt 分別封存 4,808／4,589 筆 observation，觀測率約為目標的 79.7%／76.0%。中位間隔約 5.31／5.32 ms，但 p95 已為 11.57／12.11 ms，p99 為 20.60／22.98 ms，最大間隔為 47.96／519.14 ms。poll scheduler 記錄接受 4,808／4,590 張 ticket、跳過 379／486 次；期限漏失為 230／315 個 slots。跳過 outcome 分別包含 Pan `response_pending=243`、`tx_deadline=135`、`feedback_deadline=1`，以及 Tilt `response_pending=208`、`response_quarantine=43`、`tx_deadline=235`。Pan／Tilt 的 matched request sequence 缺口為 135／236，因此 software request-to-RX latency 僅能列為 partial；`0x35` 沒有裝置 query sequence，這些記錄不能證明 CAN 線上丟幀，也不能把 `ticket_returned` 當成逐筆裝置 frame 計數。此輪證明 5 ms 排程下存在明顯的軟體 deadline／回覆可配對壓力，沒有證明可持續 200 Hz 的有效回讀。

**資料位置：**各 session 都在 gitignored 原始目錄 `experiments/research/<session-id>/encoder-evidence/<session-id>/`，例如本輪 200 Hz 原始封存為 `experiments/research/stationary-encoder-1ebeff76f1ae48979def07e4a466ba25/encoder-evidence/stationary-encoder-1ebeff76f1ae48979def07e4a466ba25/`。原始資料未修改；重算報表只輸出至工作目錄外的暫存檔。此 ledger 只補上靜止頻率證據，沒有做 polling／auto-return 同條件 A/B、運動中收發、F5 負載或資料 freshness 驗證；TODO/01 仍未完成。
