# Phase 1 整合實機驗收：更新率與 `T_ref`

> **唯一實機驗收任務（P1-HW）：**本計畫統籌 Phase 1 的完整硬體證據：運動期間 `0x35` polling／auto-return 資料品質和 F5 共存、100/200/500 Hz qualification、用 `0x31/0x32` 判定路徑位置與停穩，以及 rate 通過後的 bounded `T_ref` 搜尋與重現性。Encoder 子系統歷史、raw frame 限制及離線分析工具見 [01 證據附錄](01-encoder-feedback-and-auto-return.md)，但 TODO/01 不再有獨立動態驗收。Phase 0 基線須先通過；舊研究 runner 的程式退役及正式版本讀回由 [P1-SW](DONE/07-phase1-legacy-study-retirement.md) 負責。不得把 P1-HW 的同一 session/capture 重複列作其他任務通過。

## 硬體驗收狀態（最後記錄的本計畫 readback：2026-10-05T01:31:54Z）

以下是歷史 readback，不是本次整理的即時狀態；TODO/06 另記錄較晚的 2026-10-05T03:08:32Z 閒置 readback。本次未重新查詢 Lyra。

Phase 1 rate qualification 與 bounded `T_ref` search 已整合進 production study workflow，並由受支援的 monolithic CAN owner 提供；省略 stage 的舊請求仍是 rate-only。Lyra 當次部署 source `f2d4345`、control API healthy/active，0 個 artifact 差異；該讀回沒有運動或研究 session。實際路徑、更新率、`T_ref` 與停穩的硬體驗收尚未完成。早先 `c26fd35` readback 只描述該次部署，不能覆蓋本次讀回；兩者都不代表已通過實機研究。

開始任何運動前仍須完成實際機構／線材淨空檢查及監督下 torque-release canary。計畫資料沒有這兩項門檻的通過紀錄；本次未做現場核對，因此不可宣稱目前已可開始 Phase 1 硬體試驗。

## 2026-10-05 implementation and release status — combined workflow deployed; hardware qualification pending

### Current production wiring — combined rate qualification and bounded `T_ref` search

`Phase1StudyService.start()` accepts `rate_qualification_only` or `rate_and_t_ref_search`; old requests that omit the stage remain rate-only. The combined stage builds `Phase1StudyCandidatePort` from the already reserved study session, pinned monolithic owner, and immutable session path; both stages share one `Phase1StudyApplication`, cleanup/recovery lifecycle, and append-only archive. The coordinator runs rate qualification first and starts candidate search only after a usable update rate is selected. This source was integrated at main `c26fd35`; historical release/readback nodes are recorded below and in TODO/06. Deployment is not experimental acceptance: no hardware movement, rate qualification, or `T_ref` result has been produced.

**Phase 1 is not complete.** The rate-only and combined workflows are wired through the existing monolithic API/CAN owner: validated two-axis round-trip input, server-derived curve length/minimum duration/segment-time fractions from one instance of the actual normalized smooth planner, shared `Phase1StudyApplication` lifecycle, start/status/cancel/cleanup-recovery, metadata read and streamed archive artifact download. Each trial captures fresh 0x31 origins, verifies Encoder source joins, attributes successful F5 writes to planner segments, and appends raw F5/Encoder/read-cycle rows on success and partial failure. Per-trial cleanup records both axes' disable command response, ACK/readback and monotonic timestamps; an unconfirmed release makes the trial fail. Manual GPIO17 power-off places an admission barrier, cancels and joins outside the CAN gate, and on timeout releases the owner lease only after GPIO17-off readback, archiving CAN disable/readback as unknown. The rate-only operation remains the default; the combined stage uses the same reservation, owner binding, session and archive, and performs search only after rate qualification passes. The `c26fd35` and later `e8521ca` readbacks recorded service health and idle status but no hardware movement, rate qualification or `T_ref` search. `study_session_started.v3` records the selected stage.

- The rate-only stage, including the fixed 100/200/500 Hz qualification sequence, remains the compatibility default. The optional combined stage continues to bounded `T_ref` search only after qualification passes. Neither sequence has been run on hardware.
- The combined search is integrated and deployed through `Phase1StudyCandidatePort` and the existing application/archive lifecycle; it reuses the study reservation, owner binding, session and archive rather than starting another study.
- Production trial and application code has fake-only tests, including operation cancellation/timeout/owner-loss, raw archive recovery, torque-release ACK/readback archive evidence, GPIO17 power-off cancellation/fallback, bounded malformed JSONL reads, and rate-gated candidate search. No physical motion, encoder-rate qualification, torque-release canary, or real archive was run; real-motion qualification remains incomplete.
- The `d252fbb` runtime snapshot below is historical context only. It does not establish the latest Lyra source, process, API endpoints, or hardware state.

- The production API exposes `GET /api/experiment/phase1-candidate/status` and `POST /api/experiment/phase1-candidate` for one single-axis candidate, plus `/api/experiment/phase1-rate-study` with optional stage selection and status/archive/artifact routes. Omitting `stage` preserves the deployed rate-only request contract.
- The candidate operation uses the existing monolithic CAN owner, captures fresh references and candidate feedback, performs controlled stop/settle and driver cleanup, and writes append-only evidence. The API accepts a boolean torque-release canary acknowledgement; it does not perform the planned multi-trial workflow on the operator's behalf.
- The deployed release composes `Phase1RateQualificationWorkflow` with the monolithic owner. `Phase1TRefSearchWorkflow` is also connected behind the explicit combined stage and rate-pass gate; both write through the same study application/archive.
- **Historical readback, 2026-10-04 14:45 UTC:** the official status check then reported source/process `f36526f`, 64 artifacts with no differences, and a healthy service. GPIO17 was high and idle Encoder polling was approximately 1 Hz. These facts describe that earlier release only; they were superseded by the later `c26fd35` readback recorded below.
- **Historical Lyra readback, 2026-10-05 (`d252fbb`):** release ID prefix `3d5dff4b…`; API commit `d252fbb`; 86/86 artifacts match; health `ok`; GPIO17 `LOW`; CAN/motor command flags `false`. This records that earlier release only.
- **Historical Lyra readback (`c26fd35`; 2026-10-05, exact UTC time not provided):** release ID `29e78ebd669cc2b70c175935dad2e6ceeabdf61106068e4c4598c966f044db17`; 87/87 artifacts match; health `ok`; API active; panel active/restored; GPIO17 `LOW`; experiment idle; no CAN/motor commands. This confirms the named deployment and reported runtime state only, not supply voltage, holding torque, physical clearance, or motion quality. This deployment did not trigger a capture, polling/auto-return rate capture, or motor movement; no rate or `T_ref` qualification result exists.
- The recorded readbacks did not include a physical-clearance inspection or supervised torque-release canary. Before any movement trial, an operator must verify the actual mechanism, wiring and surrounding clearance and complete that canary. Until confirmed, do not start hardware motion or qualification; offline review remains available.

> **歷史狀態（較早的 `f2f8414` source snapshot）：**當時的紀錄指出 production candidate API 與 CAN adapter 尚未接入、尚未部署。後續提交已完成並部署單次 candidate vertical slice；該歷史紀錄不能用來描述目前狀態，也沒有記錄 Phase 1 的實機運動結果。

本計畫把速度尺度定義為沿固定規劃曲線走完單位球上 `π` 弧度所需時間 `T_ref`。實驗先比較位置命令更新率，再固定通過的更新率、路徑與曲線，逐步縮短 `T_ref`，找出最快且可重現到位、停穩的尺度。

> **現行政策：**不跑逐級速度 cap 階梯，也不要求實際峰值達到 960°/s。運動速度是固定曲線與 `T_ref` 共同產生的結果；硬體、行程、F5 座標可表示性、driver／thermal 及現有安全和規劃可行性檢查仍然有效，見「獨立安全與可行性邊界」。舊 cap 計畫只保留在文末作為已取代的歷史註記。

## 操作尺度與比較原則

- 對同一條視線路徑，令單位球路徑長度為 `L` 弧度，則規劃時間為 `T_path = T_ref × L / π`；尺度速度為 `π / T_ref` rad/s。`T_ref` 越小，路徑的時間尺度越快。
- 比較候選時固定路徑、起始參考、軸校正、規劃曲線版本、driver 設定與 CAN owner。縮短 `T_ref` 是唯一運動速度尺度變因；位置更新率在 `T_ref` 搜尋期間固定。
- 同一條路徑若 waypoint 形狀或雙軸分配不同，實際各軸峰值也會不同；不可只用路徑長度推斷峰值。記錄規劃速度、實際 CAN 寫入、driver 回讀與 Encoder 差分時，必須分清證據來源。
- `T_path` 是規劃器的時間參數，不代表機械到位時間或停穩時間。這兩個時間要由實際讀回分別量測。

## 獨立安全與可行性邊界

取消 cap 階梯只取消「每級指定並要求達到某角速度」的實驗目標，不取消任何安全限制或現有可行性檢查。

- 標準研究路徑以每次擷取的 Encoder 參考為零點；`Phase1StudyPath` 將 Pan waypoint 限在 reference 的 ±60°，Tilt 不另加任意角度窗。這是軟體研究路徑範圍，不代表機構在任何安裝狀態都留有足夠淨空。每次仍須確認實際行程、線材與周邊空間。
- 目標座標必須可由 F5 signed-24-bit 位置欄位表示，並通過現有軸校正、機械／軟體行程及 planner/runtime admission 檢查。超出範圍或規劃器判為不可行時，不送出命令、不靜默裁切或改寫成較慢候選；記為「未執行／不可行」，不能當成馬達運動失敗來縮小搜尋區間。
- 保留現有 driver／motor 使用範圍、供電、CAN owner、fault、停止與讀回檢查。遵守實際 driver／motor 的熱限制；只有存在可信溫度量測時才可回報溫度，未量測不能宣稱通過 thermal 檢查。每組到位後按流程解除保持力矩，避免長時間閒置發熱；若讀回或安全狀態不確定，受控停止並先排除問題。
- Driver 命令欄位的數值可表示範圍是協定／編碼邊界，不代表馬達能安全或實際達到該速度。研究不以此欄位上限當目標，也不繞過現有速度、加速度、jerk 或其他 runtime 可行性限制。

## `T_ref` 定義

- 姿態目標是 Pan/Tilt 共同形成的視線。路徑幾何先投影到單位球，長度為 `L` 弧度；若之後研究完整相機姿態而非視線，須另定義 SO(3) 距離，不把視線球面距離稱為完整姿態距離。
- `T_ref` 是使用同一條規劃曲線及起終點停穩規則，走完單位球 `π` 弧度的參考時間。固定路徑形狀時，`T_path = T_ref × L / π`。
- 面板只提供 `T_ref` 作為速度尺度，不提供單次動作 duration 作為另一個速度控制項。API／archive 可記錄由路徑和 `T_ref` 推導的 `T_path`，供復盤使用。

## Phase 1 實驗流程

### A. 凍結可比較條件

1. 選一條明確路徑，固定 Pan/Tilt waypoints、方向、起始姿態、軸校正、規劃曲線版本、driver 設定與唯一 CAN owner。每次 session 重新讀取兩軸 Encoder 參考，不做歸位或馬達零點重設。
2. 對路徑做 reference → waypoints → reverse waypoints → reference；中間點連續通過，只有起點和終點要求停穩。操作者先確認真實機構行程及線材淨空。
3. 研究前由操作者監督 torque-release canary，確認解除保持力矩後沒有下墜、可見移動或線材受力。這是操作員確認，不是感測器證明；canary 未完成或結果不確定時不得開始自動動作。
4. `T_ref_start` 使用同一路徑的 planner minimum 和路徑長度作保守 baseline：`T_ref_start = 2 × π × T_min / L`。它只用來選初始規劃尺度，不是實際最快速度或物理極限的估計。

### B. 先找可用的位置更新率

1. 固定路徑、曲線及 `T_ref_start`，依序測 100、200、500 Hz。這是更新率比較，不是速度 cap 階梯；每個速率最多三次相同 round trip，各次分別判定，不用平均掩蓋單次失敗。
2. 同時記錄 F5 實際 write receipt 間隔、成功命令率、write interval p95、late interval 比例，以及獨立的 Encoder 實際接收率、sample-age p95 和最大 gap。更新率設定值、F5 寫入率與 Encoder 回傳率是不同量，不互相替代。
3. 現行離線資格政策是：每次命令率至少達目標的 90%；F5 write interval p95 不超過 1.5 個 target period，late interval 比例不超過 1%；Encoder rate 至少達目標的 80%，sample-age p95 不超過 2 個 target period，最大 Encoder gap 不超過 3 個 target period。每個 rate level 的三次 trial 須逐次通過。
4. 選出最高一個同時通過命令時序與 Encoder feedback 證據的更新率，後續 `T_ref` 搜尋全程固定此值。Encoder source 必須按 polling 或 auto-return 分別標示；不得把不同來源混合計算，也不得把設定週期當實收頻率。資料不足標為 `insufficient_feedback`，不是運動通過。

### C. 固定更新率，逐步縮短 `T_ref`

1. 以通過更新率階段的 `T_ref_start` baseline 為首個候選。之後每次將 `T_ref` 乘以 0.8；總候選最多 10 個，包含 baseline。整個比較期間只改 `T_ref`，路徑、曲線、更新率和其他設定保持不變。
2. 若候選超出現有 planner/runtime 的安全或可行性檢查，不送命令、不把 planner 自動裁切後的結果冒充原候選。這是未執行或不可行，不是實測 motion failure，也不能形成搜尋 bracket。
3. 一次動作需無 F5 write error，runtime 回報 settled；最後三筆不同 CAN read cycle 的新鮮 Encoder 誤差各 ≤0.35°、driver speed 絕對值各 ≤0.25°/s、sample age ≤0.5 s，且樣本橫跨至少 0.2 s。運動中每軸最大 tracking error ≤`max(0.35°, 0.10 × 該軸本 session 最大目標偏移)`；零位移軸不套用此條。缺少有效讀回不可判 pass。
4. 只用有完整資料的真實運動品質失敗（tracking、端點或 settle）形成 bracket；命令時序、F5 故障、資料不足、feedback 不足及 sample-resolution 結果都不可冒充 motion failure。最多做 4 次二分 refinement，通過與失敗尺度差距到 10% 內即可停止 refinement。
5. 若候選尺度低於每個 planner segment 至少 5 筆成功 F5 writes 的 sample floor，不送命令，記為 `blocked_by_sample_resolution`。它代表目前觀測解析度不足，不代表馬達運動失敗。
6. 對目前最快的可行候選再做三次重現；三次全部到位、停穩且 evidence 完整，才記為 `fastest_reproducible_t_ref`。若 10 個候選先用完且尚未實測 sample floor，最多只能報「已測候選中最快且通過重現」或 `candidate_limit_reached`，不能宣稱已找到物理極限或真正最快值。

### D. 每組結束後解除保持

確認 fresh Encoder settle 後，由同一 CAN owner 釋放位置 reference、停用兩軸 driver，並讀回 `enabled=false`。若停止／disable 沒有確認，保持使能並終止 session，不進下一組；下一組由同一 owner 重新使能、讀回並擷取新位置參考。保存解除保持結果與任何可用的溫度讀數，不能用固定等待時間取代硬體讀回或熱限制判斷。

## 資料與判讀

- 每個 session 保存程式版本／設定 hash、路徑與起始 reference、軸校正、曲線版本、`T_ref`、推導 `T_path`、目標及實際更新間隔、CAN write receipts、Encoder raw counts／source／sequence／接收時間／sample age、0x31/0x32 read-cycle joins、fault、missed deadline、跟隨與端點誤差、首次到位和 settle 時間，以及組間解除保持結果。
- 原始 trace append-only，不覆寫；摘要由 raw data 重算並保存 SHA-256。失敗、取消及資料不完整的 session 也要封存並清楚標成 partial/failed。
- 分開報告規劃 `T_path`、最後一筆 moving F5 write、Encoder 首次進入 endpoint deadband、確認 settled 和 driver disable。讀回不足時不能宣稱達峰值、到位或停穩。
- Phase 1 評估高速、平順到位及可重現性；不把噪音、IMU 或震動分析列為通過條件。相機只供即時監看，不錄影。

## 完成條件

- 固定路徑的更新率比較完成，並選定有完整 F5/Encoder 證據支持的穩定更新率。
- 在該更新率下，取得最快可重現且能到位停穩的 `T_ref`，同時公布路徑適用範圍與實際停穩時間；不外推到未測路徑或軸。
- 生產 adapter 透過唯一 CAN owner 組合離線 workflow；研究 session 有可呼叫入口、可靠取消、原始資料封存與離線重算，且通過部署後運行版本讀回和實機驗證。
- 研究協調層保持薄；規劃、硬體動作、回授分析和 persistence 由窄介面分責並能各自測試。source code、offline tests 或 static operator API 都不代表研究 workflow 已部署或實機完成。

## 已取代的舊速度 cap 計畫（歷史註記）

早期草案把 15→960°/s 的逐級 cap 與「達到指定速度」混入 Phase 1，並把當時一次 F5 設定讀值約 14°/s 寫成開始研究前必須解決的 gating mismatch。這套實驗目標已被 `T_ref` 時間尺度搜尋取代：不再逐級設定 velocity cap，也不要求 960°/s 實測峰值。舊讀值只屬於當時的設定快照，不代表目前 Lyra 或硬體狀態。移除此速度目標不會取消本文件的機械行程、F5 可表示性、driver／thermal、CAN、停止、讀回或 planner 可行性限制。
