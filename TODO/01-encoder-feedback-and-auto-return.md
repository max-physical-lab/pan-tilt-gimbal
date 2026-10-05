# Encoder 證據與設計附錄：Polling 與 Auto-return

> **文件用途，不是獨立執行任務：**本文件保留 Encoder 收發設計、軟體接線、離線分析方法及歷史 capture。Phase 1 reducer 已把運動中 `0x35` rate/freshness/gap 指標列為更新率 qualification 的必要證據，並用 `0x31/0x32` 判讀位置與停穩；因此所有剩餘動態 capture、來源比較和驗收只由 [P1-HW](02-tref-motion-planning-and-phase1.md) 統籌。不得另排一個 TODO/01 動態實驗，也不得把同一 session 算成兩份完成證據。下方 dated status 文字保留各歷史時間點的判斷；目前執行歸屬以本說明及 TODO/README 為準。

**目前狀態：**靜止 captures、RX/TX 軟體接線及分析工具都有歷史證據；缺少的是運動期間收件品質。這個缺口尚未完成，但現在是 P1-HW 的一個驗收部分，不是額外排程的 TODO。

## 狀態摘要（證據整理至 2026-10-05）

本節綜合 source 與歷史 capture，不是即時 Lyra status；本次整理未重讀運行中的服務。

程式與部署節點已包含 polling／auto-return capture、拒絕證據保存及 `0x01` TX arbitration；TODO/06 記錄近期的 software extraction 與 release。Lyra 曾在 source `071c607`／release `0b389289` 真實觸發馬達電源關閉時的 auto-return preflight refusal，並讀回 v2 refusal evidence；這只驗證拒絕與證據保存，不是 Encoder capture。後續 `c26fd35`、`6891699` 等部署 readback 沒有執行 capture。最新有效的 refusal exercise 見本文末，較早的「尚未觸發」文字只描述各自 readback 當時狀態，不能代表目前累積證據。

P1-HW 仍缺運動期間 polling／auto-return 的即時收件率、freshness 和 F5/RX 共存證據；閒置背景 polling 約 1 Hz 和 auto-return 靜止 canary 不能替代。此缺口集中由 [TODO/02](02-tref-motion-planning-and-phase1.md) 驗收。最近記錄的 Lyra release/readback 摘要見 [TODO/06](06-five-module-refactor-deep-dive.md)；它不是本次即時狀態。

本計畫的檔案責任和共通架構門檻以 [05 — 軟體架構與檔案責任](05-software-architecture-and-file-scope.md) 為準。

## 子系統目的與技術背景

修復目前最重要的觀測缺口：Pi 可以高速送 F5 位置命令，但研究期間 Encoder 回讀稀疏且可能漏掉主要運動區段。目標是取得有實際接收時間戳、足夠新鮮、可重算的原始 `0x35` telemetry，並確認讀回不阻塞位置發送。`0x35` 原始座標沒有與 `0x31` 位置參考對齊，不能當 Pan/Tilt 平台位置誤差或閉迴路 feedback；路徑與停穩由 P1-HW 以配對 `0x31/0x32` 判定。

本工作首先改善**可觀測性**，不預先宣稱它會自動提高馬達速度或平順度。只有取得可信回授後，才評估是否用它修正外層軌跡。

## 現行責任與變更邊界

- Lyra 目前受支援的 CAN owner 仍是 monolithic `tools/gimbal_control_api.py`。`ApiState.bus_session()` 用同一個 `SlcanBus` 組裝 `CanOwnerRuntime`；owner 再組合 RX dispatcher、Encoder feedback 與 bounded TX scheduler。`tools/gimbal_control_core.py`／split control service 不是目前的 Lyra owner，不能在本計畫中假定已部署或改由它接管 CAN。
- 協定與傳輸在 `src/gimbalctl/gimbal_can.py`；RX 分派在 `can_rx_dispatcher.py`；回讀樣本、來源、輪詢 ticket 和 auto-return 狀態在 `encoder_feedback.py`；位置與輪詢寫入排程在 `can_tx_scheduler.py`；owner composition 在 `can_owner_runtime.py`；motion telemetry 消費在 `motion_runtime.py` 和 monolithic API。
- 保留唯一 SLCAN reader 和現有 owner。HTTP route 只轉換既有 capture／狀態契約，不新增 CAN worker、直接序列埠存取或第二個 owner。split core/facade 仍須另行處理 owner handoff 及部署支援，不能藉本計畫繞過。
- 測試按 protocol、dispatcher、scheduler、feedback/capture、monolithic owner integration 分層；新增職責放在窄型模組，不把 RX、排程或 archive 工作塞回大型 API/runtime 檔案。

## 現況與設計原則

- 舊研究流程曾以 100 ms 作為 polling 目標。現行 owner 提供可設定的 polling capture；2026-10-04 Lyra 閒置 `/api/status` snapshot 中，背景 polling 實收約 1.05 Hz／軸。這是閒置讀回率，不能當成運動期 polling rate 或 capture rate。
- SERVO42D 文件記載 `0x01` 可設定 read-only 參數週期回傳，`0x31`／`0x35` 是不同 Encoder 格式。Lyra 韌體在 20、10、5、2、1 ms 靜止 captures 中已 ACK 確認 `0x01` 設定與停用，最高測到約 1 kHz 平均封存接收率；這沒有證明 1 ms 是韌體下限，也未證明服務重啟後持久狀態或運動期間頻率。
- 現有唯一 CAN 控制擁有者原則必須保留。禁止另外開 probe、API worker 或第二個服務搶 CANable。
- 接收迴圈與發送迴圈分離；收進的資料先更新每軸 latest-value 快照和有界環形緩衝，不等待面板或研究 API。
- 保存 raw count、frame 來源、CAN ID、控制器實際收件 monotonic timestamp、UTC、序號／缺口、有效性和接收錯誤。不得只存濾波後角度。
- 將「規劃命令」、「F5 實際寫出」、「驅動器 `0x32` RPM」、「Encoder raw position」和「由 Encoder 時間差推導的速度」分開；不可互相代替。

以下 A–D 是早期設計分包和技術背景，不代表四個仍待執行的工作；程式現況及缺少的實機證據分別見後面的工作包狀態與 P1-HW 唯一驗收計畫。

## 歷史設計分包 A — 收發排程基礎

1. 盤點 CAN backend 和控制核心的 TX、RX、SLCAN 序列埠讀取及鎖的所有者，畫出目前一筆 F5 和一筆 Encoder 的時序。
2. 抽出單一 RX dispatcher：能同時辨認 polling response、auto-return frame、F5／`0x32` response 和錯誤 frame；以 CAN ID + opcode 分派給訂閱者。
3. TX scheduler 接受最新 F5 setpoint、poll query 和 auto-return 設定命令，套用明確優先序及 deadline。位置 setpoint 過期時採 latest-wins，不排隊補送舊角度。
4. 為每軸提供 timestamped latest sample、有限長度 raw sample ring、讀取間隔與 age 指標；控制路徑讀快照，不直接同步等待序列埠回覆。
5. 設定樣本逾期、RX backlog、CAN 寫入逾時、連續漏讀等可觀測狀態。硬體錯誤需明確呈現，不得由估算值填補成看似連續的量測。
6. RX dispatcher 和 TX scheduler 使用窄介面及注入的 clock/transport；解析、排程及 latest-sample 狀態各能單獨測試。控制 tick 不做檔案 I/O。

## 歷史設計分包 B — Polling 基線

1. 先在不動馬達時測兩軸輪詢；記錄每軸實際回讀率、往返延遲、timeout、讀回年齡、RX 排隊及對 CAN 位置命令可用時間的影響。
2. 再做單軸低速短行程，逐步提高 query rate。Polling 回覆與位置命令交錯排程，禁止同步等待一筆回覆才允許下一筆 F5。
3. 最後做雙軸輪詢及 F5 併行負載，確認每軸頻率、兩軸公平性和寫命令 deadline。以實收 frame 時間統計，不用設定值當結果。
4. 建立 polling 回退模式，用於韌體不支援 auto-return 或 auto-return 失效時；回退需顯示資料新鮮度降低。

## 歷史設計分包 C — Auto-return 驗證

1. 單軸靜止時以單一 CAN owner 設定 `0x01` 回傳 `0x35`，從保守週期開始；讀回每個 frame 的實收 monotonic 時間，確認實際週期、抖動、重複／漏幀和錯誤率。
2. 測試回傳週期變更、停用、控制服務正常停止／重新啟動後的狀態。若設定會跨重啟或斷電保留，建立明確清理流程，避免下次 session 暗中沿用高速回傳。
3. 單軸低速運動時同時發 F5 和收 auto-return；分別觀察 TX write 間隔、RX 到達間隔、回傳延遲、serial/CAN backlog、encoder age 與 setpoint deadline misses。
4. 對每軸個別測試後再開雙軸，從 20 ms（50 Hz）開始逐級縮短週期。只有實際資料率穩定、位置命令沒有被明顯擠壓、無連續錯誤時才升級。
5. Polling 和同 opcode auto-return 的 A/B 比較分開執行，避免同一軸同時收到請求式及主動式重複 Encoder frame，混淆來源和時間。

## 歷史設計分包 D — 位置讀寫節奏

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

## 歷史實作與 Lyra readback（2026-10-05；source `c26fd35`）

目前支援的 control runtime source 為 `c26fd35`，release ID `29e78ebd669cc2b70c175935dad2e6ceeabdf61106068e4c4598c966f044db17`。fresh verify/status 回報 87/87 artifacts match、health `ok`、API active、panel active/restored、GPIO17 `LOW`、experiment idle、no CAN/motor commands。UTC readback 時刻未隨本次交接提供；此段只代表該次 readback，不外推為現在之後的狀態。

`c26fd35` 已部署 auto-return preflight failure evidence v2：`stationary_capture_preflight_evidence.py` 保存獨立、不可覆寫的 v2 refusal record；`stationary_capture_preflight_probe.py` 透過既有 owner 對各軸分別讀 enable／speed，為每筆 readback 保存來源及 UTC／monotonic 起訖時間，並保留 partial read failures。一次 `EncoderFeedback.metrics()` 讀取也會帶時間與來源，再將各軸結果分別附入 evidence。穩定 `error_code` 與原有 HTTP `message` 相容欄位並存；missing auto-return axis metrics 和存在但未知／不完整的狀態會以不同錯誤碼診斷。這是程式與部署證據：本次沒有觸發 capture 或 preflight failure，沒有進行 polling／auto-return rate capture，也沒有馬達移動。它不證明 auto-return 速率或 Phase 1 qualification。

**歷史狀態（`c26fd35` readback）：**該次部署沒有觸發 refusal exercise；此陳述已由本文末 `071c607`／`0b389289` 的實際拒絕讀回更新。當時 Encoder 實機驗收仍未完成，因為 refusal exercise 沒有收集 Encoder frame，也沒有完成 polling／auto-return rate、freshness 或運動期 F5/RX 共存量測。以下截至 2026-10-04 的 raw capture 與重算結果保留為歷史量測，沒有被新 readback 取代或重新解讀。

## TX-arbitration software/release node（2026-10-04T22:04:37Z；source `6891699`）

Auto-return `0x01` 設定與停用的實際 CAN write 已納入既有唯一 owner 的 bounded TX arbiter。實體 write-slot 優先序為 F5 位置命令 > `0x01` auto-return 設定 > 可丟棄的 `0x35` polling；等待 auto-return ACK 發生在 slot 外，因此不會佔住後續 F5 的傳送機會。單一 absolute monotonic deadline 從排程器一路傳給 SLCAN transport，避免在序列埠 write timeout 中重新延長期限；既有 ACK 判定、quarantine 和 uncertain cleanup 語義維持不變。此能力沿用 `CanTxScheduler`，沒有新增模組、API schema 或第二個 CAN owner。

此 source node 為 `68916994b7fab1c5b7fb36d004bb314d594b80e0`；完整 `uv run pytest -q` 通過 1,540 tests，Ruff 與 `git diff --check` 通過，獨立 review 無 P1/P2。Lyra `gimbal-control-runtime` release `1e56d442e9ec5372692c72c6ebe6cb1bbc9af460c1a5f22c2c3374edb108867b` 已通過 verifier，87/87 artifacts hash 相符。2026-10-04T22:04:37Z fresh release status 對上 source `6891699`；API healthy/active、panel active/restored、GPIO17 實體 readback LOW、experiment idle、沒有 leases 或 CAN/motor commands。直接 API readback 為 `ok`；兩軸因馬達供電關閉而 offline，encoder feedback `not_started`、CAN transport `not_required`。收據與 verifier：`/tmp/gimbal-auto-return-arbitration-release-receipt.json`、`/tmp/gimbal-auto-return-arbitration-verify.json`、`/tmp/gimbal-auto-return-arbitration-preflight.json`。

這次只驗收了 bounded TX arbitration 的程式、部署與閒置狀態讀回；該次 readback 沒有啟動 polling 或 auto-return capture，也沒有量測 Encoder rate／freshness、F5/RX 動態共存或移動馬達。auto-return preflight refusal evidence exercise 不在本次 readback 中，但後續已在 Lyra 實際完成，見下方 `071c607`／`0b389289` 記錄。因此該次節點不能證明回傳頻率、Encoder 資料新鮮度或馬達跟隨效果已改善；依當時的計畫歸屬，這些實機缺項仍待補齊。

## 歷史實機與 source 證據 ledger（captures 截至 2026-10-04）

### 版本與證據分層

- 此次文件狀態更新的 main 基底為 `b130697bb78fc4ee926ea7fda83f9350327fd896`；其中 encoder runtime source 仍為 `f36526f0ff281581c983c13507304ae758245487`。文件基底與 runtime source 是不同 commit 身分，不可混稱為一個 runtime 版本。
- Lyra release status 取樣於 2026-10-04 14:46:37 UTC（命令：`./deploy/release-gimbal.sh status --compare f36526f --json`）；詳細讀回列在下方獨立快照段。此為版本身分證據，不是運動測試證據。
- 10／5／2／1 ms auto-return 初始階梯使用 Lyra source `e929d6c08e4b26e3b7687b2e1e466979b20913fe`，release `93f2fbb61d027eb34f9ca7c9a134ab989507b3d2299cdfd2997745fe13e8cfad`。2／1 ms 重測是在 `772a3767530fdcc8e5412b623a5d338740bc62be` 修正部署後完成；研究筆記沒有記下這次部署的 release ID。20 ms A/B 筆記未記錄 source commit/release ID，因此不替它補猜版本。
- 本機 ignored evidence 在 `experiments/research/`，不是 Git 追蹤檔。原始 archive 不搬移、不改寫；每份 archive 的 `SHA256SUMS` 保留於原目錄。

解讀本 ledger 時請保持以下證據邊界：

1. **Source／test** 證明目前程式組裝與離線測試契約；不證明 Lyra 或實機的行為。
2. **Runtime status/readback** 證明特定 UTC 時刻的服務、owner、驅動器狀態快照和收到的樣本；不證明位置命令已發出、馬達正在動或軌跡跟隨品質。
3. 下表的 **polling 與 auto-return captures 全是靜止、無 F5 位置負載**。實測率指控制 process 收到並封存的 host monotonic 0x35 observations，不是 CAN 線完整 RX 計數、硬體 timestamp 或位置回授率。
4. **目前沒有實機運動中 0x35/F5 同步 capture**，因此沒有動態 TX/RX 競爭、位置跟隨或動態峰值的通過證據。polling 的結果不可代替 auto-return，auto-return 的結果也不可代替 polling。

### 歷史 Lyra 只讀快照（2026-10-04；後續 readback 見 TODO/06）

- 下列是兩次分開執行、非原子且不可視為同一時刻的 Lyra 讀回快照，時間均為 **2026-10-04 UTC**：release status 在 **14:46:37 UTC**；API status 與 phase1-candidate status 在 **14:56:30 UTC**（相隔約 9 分 53 秒）。
- **Release status 快照（14:46:37 UTC）：**`./deploy/release-gimbal.sh status --compare f36526f --json` 回報 `pan-tilt-gimbal-api.service` active/running，PID `2933021`，runtime source `f36526f`，64 個 control-runtime artifacts 全匹配、health `ok`，active release `09ec1851e7e3ccc59a75fb42f86bb835a17003574e22c94a9fe641d9fa898368`。
- **API status 快照（14:56:30 UTC；API status cache age 0.889 s）：**`GET /api/status` 回報兩軸 driver `can_enabled=false`、`speed_rpm=0`，GPIO17 讀回 HIGH，experiment idle、coordinated motion path 為 null。Encoder feedback owner 為 running，兩軸 `auto_return_state=disabled`，最新來源為 polling，實收率約 Pan 1.053 Hz／Tilt 1.058 Hz，timeout 為 0，position TX count 為 0。同一時間檢查 `GET /api/experiment/phase1-candidate/status` 為 idle。
- 這些是狀態與快取讀回，不是實機移動或 torque 測量；GPIO17 HIGH 不表示量到電壓或保持力矩，idle poll 率也不代表 capture／運動期間頻率。release status 的版本身分不能推成 9 分 53 秒後 API 快照的原子證明；兩筆讀回也都不能證明曾有位置命令或軌跡跟隨。
- **運動 clearance 尚未解除。**依 [`TODO/02`](02-tref-motion-planning-and-phase1.md) 的現行前置條件，實際機構、線路和周圍空間尚待操作人員現場確認，並須完成受監督的 torque-release canary。完成並記錄此 clearance 前，不開始本計畫任何實機運動、位置更新率資格測試或 `T_ref` 搜尋；可繼續離線程式整合、fake-port 測試及唯讀 archive 分析。

### 軟體接線與 preflight diagnostics

現行 monolithic `ApiState.bus_session()` 以單一 `SlcanBus` 組裝 `CanOwnerRuntime`、RX dispatcher、`EncoderFeedback` 和 bounded TX scheduler。RX 與 F5 寫入分離；motion telemetry 保留 raw 0x35、來源、sequence、接收時間與 age。這是 telemetry，不是 0x35 閉迴路 planner 回授。主程式與測試指標：`src/gimbalctl/can_owner_runtime.py`、`can_rx_dispatcher.py`、`can_tx_scheduler.py`、`encoder_feedback.py`、`motion_runtime.py`；相關測試在 `tests/test_can_owner_runtime.py`、`tests/test_encoder_feedback.py`、`tests/test_stationary_encoder_capture.py`。

以下實作狀態按 source `c26fd35` 更新；其部署身分和 readback 見本節開頭。`stationary_capture_preflight_evidence.py` 定義獨立 `auto-return-capture-preflight-failure.v2` schema、typed reason code、逐軸 typed readback 與 create-exclusive evidence record。`stationary_capture_preflight_probe.py` 分別記錄每軸 enable／speed readback 的來源、UTC／monotonic 起訖時間與逐項錯誤；單次 `EncoderFeedback.metrics()` 讀取也保留時間、來源，再將每軸 metric 附入對應 evidence row，因此部分失敗仍可保留成功讀回欄位。HTTP 409 同時提供穩定 `error_code` 和既有相容 `message`。Auto-return metrics 缺少軸資料時回報 `auto_return_status_axis_unavailable`；軸資料存在但 state／uncertainty 不完整或未知時回報 `auto_return_status_unknown`。專屬測試涵蓋 schema 相容、raw readback、partial failures、重試及 create-exclusive 寫入（`tests/test_auto_return_encoder_capture.py`、`tests/test_stationary_capture_preflight_evidence.py`、`tests/test_motion_api.py`）。這份記錄仍是 preflight refusal evidence，不是 capture archive；**在 `c26fd35` 當次 readback 尚未於 Lyra 觸發，後續實際拒絕驗證見文末 `071c607`／`0b389289` 記錄。**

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

### A–D 分包的程式與實機狀態

- **A 收發基礎：部分完成。**已實作並部署單一 monolithic owner、RX dispatcher、bounded latest-position／poll TX、raw ring、age/error metrics 和注入 clock tests。仍缺 auto-return `0x01` 在 TX scheduler 的獨立優先序、RX backlog 深度/延遲指標及完整時序圖。`F5` 以 TX write receipt 記錄，沒有逐筆 drive ACK 可供 RX 配對。
- **B polling：靜止基線完成，整包部分完成。**完成多週期靜止 polling 與分軸統計；未做單軸運動、雙軸 F5 併行負載，也未驗收 auto-return 故障後顯示 freshness 降級的 polling fallback。
- **C auto-return：靜止設定/接收完成，整包部分完成。**完成雙軸靜止 20 ms polling/auto-return 分開 A/B、10/5/2/1 ms auto-return period ladder，以及 ACK setup/cleanup 與 startup-race 修正。最高週期結果是 bursty 平均接收率，不代表平滑等間隔。未做單軸運動、F5 共存、逐軸先行資格化或 service restart/persistence 驗證。
- **D 位置讀寫節奏：軟體 telemetry 完成，實機動態驗收未做。**每個 motion tick 會先保存先前的 0x35 snapshot，再規劃／送 F5，之後才 best-effort 排 poll；TX receipt 和 RX receive metadata 分開保存。這些 0x35 欄位仍是 telemetry（`planner_feedback=false`），planner 不以它規劃或修正路徑；沒有在實機移動中驗證 TX/RX cadence 或 stale-feedback 行為。

目前離線 archive analyzer 能核對 manifest/hash、raw-frame checksum、source、sequence/gap、receive interval/rate、matched polling request latency 與 motor-encoder counts/s。這不能換算平台角度/速度：0x35 raw 累計座標未與 0x31 歸零座標對齊；也不能聲稱有 CAN 線完整 frame count 或瞬時速度。動態 raw／filtered series、平台 tracking error、F5 deadline miss 與首次到位/停穩只能在取得對應動態 capture 後驗收。

### 尚待補齊的證據（執行歸屬：P1-HW）

歷史資料顯示靜止條件下 polling／auto-return 的讀取特性，也顯示 1 ms 設定可收到約 1 kHz 平均資料，但資料可能 bursty，不能外推成運動期間表現。剩餘問題是：動態 `0x35` 的實收時間、來源、freshness、間隔與缺口如何變化，以及同期間 F5 寫入時序是否受影響。

以上不另組 TODO/01 實驗。P1-HW 先核對本文件已有的靜止原始 evidence，再用正式 Phase 1 session 逐項收集動態 capture；polling 與 auto-return 必須在分開 session 設定，切換來源要經唯一 owner 確認停用 ACK 與狀態 drain。這一段只驗收 telemetry/TX 共存，不把 `0x35` raw counts 當成 `0x31` 平台位置、路徑跟隨誤差或停穩證據。

P1-HW 的後續 rate qualification 才判定各級更新率是否同時具備足夠 F5 時序、`0x35` 接收品質和 `0x31/0x32` 運動／端點證據；`T_ref` 搜尋只在 rate gate 通過後開始。每筆 capture 只在同一 Phase 1 session 中計算一次，不會再以 TODO/01 名義重複驗收。

## F5 command-writer extraction release (`071c607`, 2026-10-04T22:14:38Z)

位置 setpoint generation 檢查、owner-bound F5 batch write 與 attempt evidence recording 已抽至 `tools/position_command_writer.py`。`ApiState` 仍負責位置 gate、tick/scheduling、失敗處理及 stop orchestration；hold 與 trajectory writes 共用同一寫入路徑，沒有建立第二個 CAN owner。此切片整理了 F5 寫入責任邊界，沒有改變 Encoder RX/capture 或位置回授策略。

Source commit `071c60746a8607ab60eb1c03f5d2c0656cfc84af` 的完整測試為 1,543 passed（68.73s），Ruff 與 `git diff --check` 通過，獨立 review 無 P1/P2。pytest 結束後的 Python threading teardown 卡住；在測試已回報通過後以 Ctrl-C 終止該清理階段。Lyra `gimbal-control-runtime` release `0b3892891f95ba34eb075b68c0c2ed0ae71b132ff312e340e03170615d76fb9c` verifier 通過，readback 時刻 `2026-10-04T22:14:38Z`，process `629171`／instance `9aad567de74747758f2c0a8c03db8a9d`，檢查全通過，87/87 artifact hashes 相符；新 writer 的 SHA-256 為 `9f41763e8fbff8aa25658839f8f4bd4a7139d1623d378baf5fab4f2474caabb7`。API active、panel active/restored，GPIO17 維持 LOW、experiment idle、沒有 CAN/motor commands，Encoder capture 未啟動。

本節只驗收 writer 抽取的程式、release artifact 與閒置服務讀回。沒有 Encoder capture、動態 F5/RX 共存、位置跟隨或馬達運動，因此不構成 Encoder freshness/rate 或回授效果的實機驗證。該時間點的動態缺口仍開啟；目前由 P1-HW 統籌補齊，不另開 TODO/01 硬體路線。

## Lyra auto-return capture preflight refusal readback（source `071c607`；release `0b389289`）

在 Lyra 的真實 API 路徑執行了一次 auto-return capture 啟動請求，驗證馬達電源關閉時 preflight 會拒絕 capture 並保存 refusal evidence。這是**preflight refusal exercise，不是 Encoder capture**。

請求前的 fresh status：owner instance `9aad567de74747758f2c0a8c03db8a9d`、control runtime release `0b3892891f95ba34eb075b68c0c2ed0ae71b132ff312e340e03170615d76fb9c`（source `071c607`）、GPIO17 實體讀回 LOW、experiment idle、CAN `not_required`、encoder feedback `not_started`，capture API state idle。呼叫 `POST /api/experiment/encoder-auto-return-capture`，body 為 `{"action":"start","period_ms":50}`；API 按預期回傳 `error_code=motor_power_gpio17_is_off` 與 schema `auto-return-capture-preflight-failure.v2`。

拒絕證據寫入 `/var/lib/pan-tilt-gimbal-imu-observer/experiments/auto-return-preflight-failures/stationary-auto-return-49d30f170a5845d985beb26833a39756.json`，session `stationary-auto-return-49d30f170a5845d985beb26833a39756`，SHA-256 `230eaa06dd2c99c6f36d9e8e94fd8eeabf8cc1600f570ecdb1d34bccc8a125eb`，`evidence_error=null`。請求後 fresh status 確認 owner/release 未變、GPIO17 仍 LOW、experiment idle、CAN `not_required`、encoder feedback `not_started`；capture state 為 failed（預期的拒絕結果），沒有 evidence capture stream。整個過程沒有 CAN／馬達命令，也沒有機械移動。

因此只把 **preflight refusal 路徑與 v2 refusal evidence 保存**列為已實機觸發並讀回；它沒有驗證 auto-return frame、polling／auto-return 接收率或 freshness、capture stream，也沒有驗證動態 F5/RX 共存。該次記錄時，靜止與運動 capture、資料率／新鮮度及動態命令共存仍待驗收；目前這些剩餘驗收統一歸入 P1-HW。此前「refusal contract 尚未由實際 refusal exercise 驗證」的狀態已由本次結果更新；其餘歷史 capture 結果及限制維持不變。

## EncoderCaptureCoordinator lifecycle extraction and Lyra release (`359afd8`)

新增 `tools/encoder_capture_coordinator.py` 作為 polling 與 auto-return stationary capture 的共同 lifecycle coordinator。它集中管理 capture reservation、模式 start/finalize/cancel、stop/shutdown cancellation，以及 owner-close admission：若 worker 尚未結束、archive 尚未 sealed，或 auto-return disable ACK 尚未確認，維持 fail-closed 並阻止 CAN owner 關閉。Polling/auto-return capture engines 仍各自負責取樣和 evidence；API 仍組裝唯一 owner 與 service，不新增 CAN reader/owner。

Source commit `359afd881eb5aabedd1ca9b1f2486bcc00069666` 的完整 `uv run pytest -q` 通過（1,583 tests），獨立 review approved。Lyra `gimbal-control-runtime` release `d7f732f084ca509293de40d4a5e9c91e527db16c4613868b0b9bb3c2691ef530` verifier 通過，部署 runtime source commit/hash 對應 `359afd8`。部署時 GPIO17 physical readback 確認 LOW，沒有送出 CAN 或馬達命令。

此節點只證明 capture lifecycle coordination 的程式測試、release 與部署期間安全狀態；**沒有**驗證 polling/auto-return 實際回傳率、CAN sampling、capture hardware qualification、capture worker 的實機收資料，或任何馬達移動。依該時點計畫，實機收件率／新鮮度及運動中 F5/RX 共存仍待驗收；目前執行歸屬統一由 P1-HW 負責。
