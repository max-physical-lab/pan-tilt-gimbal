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

## 目前進度與實機證據 ledger（2026-10-04）

### Source snapshot

- 本文件依據的 repository snapshot：`772a3767530fdcc8e5412b623a5d338740bc62be`（包含 polling/auto-return 基礎設施、preflight failure evidence 與 auto-return capture startup-race 修正）。
- 10／5／2／1 ms auto-return 初始階梯使用 Lyra source `e929d6c08e4b26e3b7687b2e1e466979b20913fe`，release `93f2fbb61d027eb34f9ca7c9a134ab989507b3d2299cdfd2997745fe13e8cfad`。2／1 ms 重測是在 `772a3767530fdcc8e5412b623a5d338740bc62be` 修正部署後完成；研究筆記沒有記下這次部署的 release ID。20 ms A/B 筆記未記錄 source commit/release ID，因此不替它補猜版本。
- 本機 ignored evidence 在 `experiments/research/`，不是 Git 追蹤檔。原始 archive 不搬移、不改寫；每份 archive 的 `SHA256SUMS` 保留於原目錄。

### 軟體接線與 preflight diagnostics

現行 monolithic `ApiState.bus_session()` 以單一 `SlcanBus` 組裝 `CanOwnerRuntime`、RX dispatcher、`EncoderFeedback` 和 bounded TX scheduler。RX 與 F5 寫入分離；motion telemetry 保留 raw 0x35、來源、sequence、接收時間與 age。這是 telemetry，不是 0x35 閉迴路 planner 回授。主程式與測試指標：`src/gimbalctl/can_owner_runtime.py`、`can_rx_dispatcher.py`、`can_tx_scheduler.py`、`encoder_feedback.py`、`motion_runtime.py`；相關測試在 `tests/test_can_owner_runtime.py`、`tests/test_encoder_feedback.py`、`tests/test_stationary_encoder_capture.py`。

原先寫成「尚未實作」的 auto-return preflight failure diagnostics 已有窄型別與不可覆寫的獨立記錄：`src/gimbalctl/stationary_capture_preflight_evidence.py`；HTTP 409 保留舊 message 並附逐軸 enable/speed 條件，測試涵蓋 raw readback、重試及 create-exclusive 寫入（`tests/test_auto_return_encoder_capture.py`、`tests/test_stationary_capture_preflight_evidence.py`）。**仍是部分完成：**紀錄有整體 preflight monotonic 起訖時間及原始 callback payload，但沒有每軸獨立 request/receive timestamp、來源與 freshness，也沒有完整的 typed outcome/reason-code contract。這個紀錄不是 capture archive，避免把未開始的捕獲偽裝成 session。

Auto-return capture startup race 已在 `772a376` 修正：兩軸 0x01 ACK/readback 完成後才開啟 evidence cursor；setup/evidence startup 失敗會嘗試對所有已知 node 發送 disable 並確認讀回。嚴格的 `unknown` source 檢查維持不變。回歸測試在 `tests/test_auto_return_encoder_capture.py`，包括配置期間的 transition frame、setup 失敗清理與 evidence startup 失敗。

### 靜止實測 ledger

以下數字是控制 process 收到並封存的 0x35 observations，以 host monotonic receive timestamps 計算；不是 CAN 線完整 RX 計數或硬體時間戳。所列成功 archive 的 raw hash 已在本機驗證。所有這些實驗皆為靜止、無 F5 位置負載。

| 實驗 | 實測摘要 | 判讀／限制 | 證據 |
|---|---|---|---|
| Polling 50 ms | 四輪約 Pan 19.8–19.9 Hz、Tilt 16.7–17.4 Hz；Tilt 多輪有約 100 ms 常見間隔或較長尾端。 | 靜止輪詢基線；不是可持續 rate 上限，也沒有 F5 負載。 | `stationary-encoder-{7c19e7c3128d470c8fa21c1fded38137,95ffe73729a24baf99cf8bf7d205dc3b,b7fb8013a36c4c3e865c59301427748f,aaab21f3941a4f00a64584b1a554d7be}` |
| Polling 12.5／10／5 ms | 12.5 ms 約 73.3／72.9 Hz；10 ms 約 91.1／89.0 Hz；5 ms 約 159.3／152.1 Hz（Pan／Tilt）。5 ms 有大量 skip/deadline miss；Tilt 長尾曾超過 500 ms。 | 目標間隔不等於收到率；200 Hz 排程未達穩定 200 Hz 回讀。 | `stationary-encoder-8c6227db6e274a63a468fd738306ecb8`、`488ec220b6b14627bd1859417ee51d3e`、`1ebeff76f1ae48979def07e4a466ba25`；完整 50/12.5/10/5 ms 摘要見本機 report `experiments/research/stationary-encoder-*/REPORT.md` 或 `REPORT.json`（有檔者）。 |
| Polling vs auto-return 20 ms | 同 Lyra、bus、軸與靜止條件，兩種方式分開 capture。Auto-return 約 50.13／50.28 Hz；polling 約 47.32／47.18 Hz（Pan／Tilt）。auto-return 最大間隔約 28–29 ms；polling 約 58–73 ms。 | 此次靜止條件支持 auto-return 時序較集中；不能推論動態或 F5 負載下較佳。 | `experiments/research/20ms-encoder-readout-ab-20261004.md`；sessions `stationary-auto-return-ee3f389cbfee45918c4de3fe39e8956a`、`stationary-encoder-8fa3657043374d4fb6444ab0e2e27115`。報告未記錄 source release。 |
| Auto-return 10／5 ms | 約 100／200 Hz per axis；10 ms P95 約 10.8–11.0 ms，5 ms P95 約 6.9 ms。 | 已在雙軸靜止設定下收到並封存；最大間隔分別仍約 18–23 ms、15–18 ms。 | `stationary-auto-return-ad6175dacddf4f7aad83c0f937380fe1`、`f4e0edabe8774630abe52ad4e1e62dec`。 |
| Auto-return 2／1 ms 首輪與修正重測 | 首輪 2／1 ms archive 因 setup 期間 `source=unknown` 各有 2／4 筆而被正確標 partial。修正後重測 complete：約 501／503 Hz 與 1003／1006 Hz（Pan／Tilt）。1 ms 重測 P95 約 4.8 ms、最大間隔約 21.6 ms，且接收明顯 bursty。 | `772a376` 修 cursor 啟動時序，沒有放寬 source 驗證。平均約 1 kHz 不等於均勻 1 kHz；不能據此推論 F5 feedback quality。 | 初始 partial：`stationary-auto-return-f21286284c514b339eb392e0decffdb0`、`e39c689eadda40a2acfb5590b50e74a5`；修正後完整：`a81d87e6badf44dd84edfbb9cbe09b32`、`9b7eccb8b1d94cfdbf16b55f52d16f29`。完整 period ladder 與 SHA-256 摘要見 `experiments/research/auto-return-period-ladder-20261004.md`。 |

20 ms polling/auto-return A/B 的完整方法、間隔統計和 setup 記錄在 `experiments/research/20ms-encoder-readout-ab-20261004.md`。1–10 ms 階梯、burstiness、初次 partial 原因與修正後重測在 `experiments/research/auto-return-period-ladder-20261004.md`。原始 capture archives 分別在各 session 的 `raw/`；不可因這份摘要而覆寫或重建 raw data。

### 工作包 A–D 完成邊界

- **A 收發基礎：部分完成。**單一 owner、RX dispatcher、bounded latest-position TX、raw ring/age/error telemetry 與注入時鐘測試已存在。auto-return `0x01` 尚未由 TX scheduler 提供獨立優先序；RX backlog 深度/延遲狀態及時序圖也未完整交付。
- **B polling：部分完成。**完成靜止多速率 polling；未做單軸移動、雙軸 F5 併行負載，亦未驗收 auto-return 故障後帶 freshness 降級標示的 polling fallback。
- **C auto-return：部分完成。**完成靜止 20 ms polling A/B 與 1–10 ms 雙軸靜止 period ladder，並驗證 ACK setup/cleanup 和 startup race 修正。未做單軸運動、F5 共存、逐軸 rate qualification 或服務重啟後狀態驗證。
- **D 位置讀寫節奏：部分完成。**軟體已有非阻塞 RX、F5 write receipt、raw motion trace/age；尚未在實機運動時驗證 TX/RX cadence。0x35 尚未成為 planner feedback，也沒有以 stale 0x35 資料控制 planner 的行為。

### 下一步與總驗收缺口

下一個實機階段應用可復盤的單軸低速短行程，並行保存 F5 write receipt 與 0x35 raw receive trace；先測一個保守 auto-return 週期，逐步提高，再做雙軸 F5 負載。必須分開報告 F5 requested/start/completed 時刻、Encoder receive interval/age、poll/response skip、deadline miss 與原始資料完整度。這些實驗需先用新鮮 Lyra status 確認 owner、供電與軸狀態；本文的靜止 canary readback 不是目前即時狀態。

尚缺的驗收包括：運動正反向／短行程／起停、單軸及雙軸 F5 TX/RX 共存、運動中 freshness 與 deadline、auto-return↔polling 回復及服務重啟清理。無這些運動中 Encoder samples，就不報動態峰值速度或跟隨誤差。離線 analyzer 可核對 raw frame、archive hash、samples、接收間隔與 counts/s；0x35 沒有已驗證的平台角度零點／齒輪比映射時，不把 raw counts 假稱為平台角度。

**結論：**TODO/01 未完成。現有實機結果證明靜止條件下 polling/auto-return 的讀取特性及 auto-return 1 ms 設定可收到約 1 kHz 平均資料，但尚未回答最重要的動態 F5 共存與位置控制回授品質。
