# Phase 1 姿態目標高速到位研究規程

> **Source/API 契約核對（repository `main` `3a9e5d9`）：**本文件的 API 欄位與路徑依此 source snapshot 核對，不代表 Lyra 正在執行這個版本；之後 source 有更新且行為有改變（例如 Pan 自 commit 651d3a8 起不再具有預設的 ±90° 包絡），因此程式碼而非本快照為準。前述文件（已在 commit d1b4545 移除，可從 git 歷史復原）記錄的 Lyra readback 為 `f2d4345`（2026-10-05T01:31:54Z），只能證明該次部署與閒置狀態；本文不據此推定目前運行版本。該次及本文引用的研究紀錄都沒有實機移動、rate qualification 或 `T_ref` 搜尋結果。Phase 1 硬體驗收仍未完成；開始運動前仍需新的機構／線材淨空檢查與監督 torque-release canary 證據。

靜態 operator 姿態路徑 contract `POST /api/motion/position/path` 使用 `t_ref_seconds` 和 `update_rate_hz`，提交雙軸目標路徑，不建立研究 session。研究 session 使用 `/api/experiment/phase1-rate-study`；另有單次單軸 canary endpoint `/api/experiment/phase1-candidate`，兩者用途與請求格式不同。所有 `/api/experiment/` POST mutation 都須帶一個 `Idempotency-Key` header。

舊的 `/api/experiment/motion-duration-study` 硬體 workflow 已退役，不能當作現行 `T_ref` Phase 1 研究方法；只在下方以歷史相容性註記描述。舊 archive report/reader 是另一項唯讀相容用途。

本文件說明研究方法與 source/API 契約。Source、部署/readback 和實機試驗需分開報告；repository 內容與歷史 readback 都不能證明目前 Lyra 的版本或 Phase 1 硬體驗收已通過。

## 研究問題與時間語義

給定固定起點和可重現路徑，先找出可靠的位置命令更新率；再固定通過的更新率，縮小路徑尺度 `T_ref`，找出目前組合下可重現地到位並停穩的最快設定。刷新率和 `T_ref` 分階段變動，不同時調整。

- `T_ref` 是單位球上走完 `π` 弧度的**參考時間尺度**，是路徑速度尺度輸入，不是每次動作的 duration 欄位。
- 對長度 `L` 弧度的固定路徑，planner duration 為 `T_path = T_ref × L / π`；相應速度尺度為 `π / T_ref` rad/s。
- `T_path` 只描述規劃曲線。它不等於最後一筆移動命令時間、Encoder 首次到達目標時間、Encoder 確認停穩時間，或驅動器解除保持時間。這些事件必須分別記錄。
- 沿用現有 jerk-limited planner。velocity／acceleration／jerk 設定用於基準曲線和診斷；本研究不以加速度平均化或某個峰值角速度作為通過目標。
- 位置 runtime 的可配置軸速度上限是軟體 admission limit（目前 source ceiling 為 960°/s），不是本研究的目標速度、F5 可表示範圍或馬達實際速度量測。Phase 1 不設定 960°/s 階梯，也不使用獨立 `command_scale` 作研究變因；既有每軸速度、加速度、jerk 與其他安全／可行性檢查仍生效。超出 AxisLimits 的規劃峰值只作診斷，不單獨作為 `T_ref` 候選的運動失敗判據。

## 固定路徑與安全前置

1. 每次 session 使用操作者明確提供的 1–12 個雙軸 waypoint，並以本次新鮮 Encoder reference 表示相對座標。每組依序走 `reference → waypoints → reverse waypoints → reference`。不執行歸位或清零，不使用隨機路徑。
2. 每組 Pan waypoint 必須在該組 reference 的 ±60° 內。Tilt 不另加任意角度窗，但目標 Encoder count 必須能以 F5 signed-24-bit 絕對座標表示。這些是 frozen research bounds，不代表已量得完整機械安全行程；操作者仍須在移動前確認周圍、線材及相機有足夠空間。
3. 研究開始前先確認唯一 CAN owner、健康狀態、軸參考及新鮮 Encoder 回讀。研究工具必須由支援的 legacy monolith/CAN owner 執行；不得另開 CAN client 或讓 split core 接手。
4. 自動研究前要由操作者監督 torque-release canary：在安全位置解除保持後，親自確認沒有下墜、可見移動或線材受力。未完成或結果不確定時，不開始研究。Study start source contract（預設 rate-only）要求操作者提供精確字串 `TORQUE_RELEASE_CANARY_OK` 和 UTC timestamp，session path event 會保存此聲明；這是人工作業聲明，不得寫成感測器量測結果。
5. 每組先受控停止並確認 fresh Encoder settle，再由同一 CAN owner 解除位置 reference、停用兩軸 driver，並讀回 `enabled=false`。若明確回覆 `motor_is_still_moving`，每 50 ms 重試、最多 5 秒；其他錯誤或期限內未確認時保留 enable 並停止 session，不開始下一組。下一組由同一 owner 重新 enable、確認讀回，再擷取 reference。

## 第一階段：位置更新率資格

固定 waypoint、規劃曲線和保守 `T_ref_start = 2 × π × T_min / L`，其中 `T_min` 是基準曲線的 limits-based minimum duration，`L` 是該曲線單位球長度；依序測 100、200、500 Hz，每級最多三次相同 round trip。此階段只改位置命令更新率，不能把設定值當成實測值。

### 時序與回讀門檻

- 每軸 moving F5 successful write 的實際平均頻率須至少為目標頻率的 90%；成功 write 間隔 p95 不超過目標週期的 1.5 倍；late interval 比率不超過 1%。三項均通過才算時序合格。只用 moving writes 計算，hold 和 endpoint wait 不進頻率分母，但仍保存 trace。
- 每軸 Encoder 證據須達到該級目標頻率的 80%；sample age p95 不超過兩個目標週期；不得有超過三個目標週期的連續缺口。未達標標為 `insufficient_feedback`，保存已收資料並終止 session；不可繼續升頻或進入 `T_ref` 搜尋。
- 每次路徑須無 F5 write error 並由 runtime 到達 `settled`。最後三筆來自不同 CAN read cycle 且非 stale 的 Encoder 樣本，各自需符合位置誤差 ≤0.35°、driver speed 絕對值 ≤0.25°/s、sample age ≤0.5 s，且三筆樣本跨越至少 0.2 秒。
- 每個有移動的軸，運動中的最大 Encoder tracking error 須 ≤`max(0.35°, 0.10 × 該軸本 session 最大絕對目標偏移)`；零位移軸不套用此動態門檻。回讀不足以覆蓋運動區間時標為 `insufficient_feedback`，不可判通過。
- 時序或運動未通過時，該級不能成為可用更新率。單純時序不合格本身不代表硬體危險；F5 write error、interlock／health 改變、端點失敗、停止未確認或回讀不足，依 frozen session policy 受控終止。若 100 Hz 也沒有任何合格級，終態應為 `no_qualified_update_rate`，不進入時間尺度搜尋。

報告每軸設定與實測 F5 rate、inter-arrival 分布、late／deadline miss、CAN 寫入耗時、Encoder 實際收樣率／age／缺口、tracking error 和 endpoint verdict。讀取率與命令率分開計算，不建立假的一對一配對樣本。

## 第二階段：固定更新率，搜尋 `T_ref`

選第一階段中時序與運動證據都通過的最高更新率，固定該 rate、reference、waypoints、校正、規劃器版本和 CAN owner。候選搜尋順序如下：

1. 以該路徑的 planner baseline 推得 `T_ref_start`；所選更新率下已完成的三次 `T_ref_start` round trip 算作第一個候選。固定 `T_ref` 時先比較更新率，通過後才縮小 `T_ref`。
2. 候選總名額最多十個，已通過的 `T_ref_start` qualification 結果佔第一個名額，因此後續最多再測九個較短候選；每次將 `T_ref` 乘以 0.8。每次仍依上一節相同的實測 endpoint、feedback 與跟隨條件判斷。
3. 解析下限為每個 planner segment 至少五筆成功 F5 updates。由 `T_path = T_ref × L / π`、segment fraction `s_i` 和已選 rate `r` 得到 `T_ref_sample_floor(r) = π/L × max_i(5/(s_i × r))`。低於此下限不送命令，標為 `blocked_by_sample_resolution`；實際 segment 寫入不足則標為 `insufficient_command_samples`。兩者都不是機械運動失敗邊界。
4. 遇到真實運動品質失敗時，可在最近通過與該失敗值間二分，最多四次，或直到差距不超過最近通過值的 10%。時序失敗、Encoder 不足、資料無效、安全停止失敗不得當成運動失敗上界，也不得繼續縮短。
5. 若真實運動品質失敗形成通過／失敗 bracket，先在 bracket 內做有界 refinement（最多四次或縮至最近通過值的 10% 內），再把選出的最快通過候選額外連跑三次。只有三次都通過時序、跟隨、終點和受控釋放，才報 `fastest_reproducible_t_ref`；有這種 bracket 時必須 refinement，不得改用其他搜尋終態。
6. 若沒有真實運動失敗 bracket，只有在實際送出精確解析下限 `T_ref_sample_floor` 候選並通過時序與運動檢查後，才報 `fastest_within_tested_floor`。若依序用完十個候選名額（已通過的 `T_ref_start` 加最多九個後續候選），仍未測解析下限且沒有真實運動失敗 bracket，報 `candidate_limit_reached`；它表示預定搜尋名額用盡，不代表已測到解析下限或物理極限。若下一個乘 0.8 的候選會低於解析下限，且候選名額尚有剩，就以解析下限取代並實測；不能送低於下限的候選。`insufficient_command_samples`、回讀不足、資料無效或安全／時序故障不等同於運動失敗，也不能證明解析下限通過。
7. 候選動作需包含返程，並遵守每組停止、settle 和保持力矩解除流程；不可在前一組尚未確認停止和釋放保持力矩時開始下一組。

### 搜尋終態與 outcome 契約

三種搜尋結果的優先順序取決於實際證據，而不是候選耗盡這個事件本身：

目前 source 的 `StudyOutcome` 值為 `rate_qualification_completed`、`fastest_reproducible_t_ref`、`fastest_within_tested_floor`、`candidate_limit_reached`、`no_qualified_update_rate`、`insufficient_feedback`、`insufficient_data`、`insufficient_command_samples`、`no_acceptable_candidate`、`reproducibility_failed`、`cancelled` 和 `failed`。`invalid_data` 不是目前定義的 outcome；資料問題要依實際 result outcome、reason 和各項 evidence 欄位呈現。此處只定義前三種 `T_ref` 搜尋 outcome 的判定方式。

搜尋終態與證據封存狀態分開判定：即使搜尋符合 `candidate_limit_reached`，只有 Encoder capture 正常啟動並關閉、運動清理已確認、archive 計數和 SHA-256 驗證全部通過，session archive 才能標為 `complete`。缺少 capture、資料遺失或完整性檢查失敗時，仍須封存為 `partial`。

1. **`fastest_reproducible_t_ref`**：觀察到真實運動品質失敗，形成最近通過值與失敗值的 bracket；先完成規定次數／精度內的 refinement，再對選出的最快通過值追加三次確認，全部通過才成立。任何真實運動失敗 bracket 都必須走這條 refinement 路徑，即使下降候選數已達上限。三次確認中若任何一次未通過，session outcome 為 `reproducibility_failed`，不得回報上述成功搜尋 outcome；較早通過的尺度仍保留為證據。
2. **`fastest_within_tested_floor`**：沒有更短的真實運動失敗 bracket，且精確 `T_ref_sample_floor` 候選已實際執行並通過時序及運動驗收。只算到下限、跳過下限、或在較長候選遇到 `insufficient_command_samples` 都不能使用此結果。
3. **`candidate_limit_reached`**：十個候選名額（第一個是已通過的 `T_ref_start`，後續最多九個較短候選）都已用完，解析下限仍未實測，而且沒有真實運動失敗 bracket。它是有界研究的正常完成原因之一，不能表述成找到最快物理速度或已通過解析下限。

取消、failed/manual-recovery 狀況、feedback 或 command evidence 不足，以及 reproducibility confirmation 失敗，都是終端結果，優先於以上三種成功搜尋 outcome；不得重新標成 `fastest_reproducible_t_ref`、`fastest_within_tested_floor` 或 `candidate_limit_reached`。時序故障、feedback 不足、資料無效、安全停止失敗和取消不能被視為真實運動失敗上界。`insufficient_command_samples` 保持自己的結果分類；它既不建立運動失敗 bracket，也不等於解析下限已測並通過。

`T_ref` 的比較不以「規劃峰值剛好等於某數字」為目標。需同時報 planner time／peak、實際 TX、Encoder 運動覆蓋、tracking、首次到達、停穩和解除保持結果；缺少足夠回讀時只能報證據不足。

## 時間戳、原始資料與摘要

目前 Phase 1 archive event/sample schema 會保存 study stage、planner minimum、球面路徑長度、waypoints、canary 聲明、各次 rate／`T_ref` 候選與 verdict、capture samples、read-cycle feedback、cleanup 和封存完整性資料。`T_ref` 候選記在對應 trial/candidate events；不可假設所有欄位都集中在 session-start event。UTC／monotonic anchor、append-only raw records、manifest 和 SHA-256 由 archive lifecycle 管理；失敗、取消及資料不完整也會保留為非 complete 的封存結果。具體欄位以現行 versioned event/sample schema 和前述文件（已在 commit d1b4545 移除，可從 git 歷史復原）為準，不能把計畫清單當成已驗收的實機資料。

運動 tick 不可同步等待檔案 I/O。取消或 sample queue／磁碟／sequence 完整性失敗時走單一受控 stop；不能記錄 incomplete data 卻繼續下一組。規劃曲線、CAN write、Encoder 首次到達、settle 和 torque release 是不同的事件時間線。

## Phase 1 研究介面與 source 狀態

以下是 repository `main` `3a9e5d9` 的 source contract，不是對 Lyra runtime 的即時 readback，也不是硬體驗收結果。研究 session API 在目前 monolithic API/CAN owner 中接線；rate-only 為預設 stage，combined stage 只有在 rate qualification 通過後才進入 bounded `T_ref` search，兩者共用一個 reservation、owner binding、session lifecycle 和 archive。

| Method / route | Source contract |
|---|---|
| `GET /api/experiment/phase1-rate-study` 或 `/status` | 回傳 Phase 1 study service snapshot。 |
| `POST /api/experiment/phase1-rate-study` | JSON `action` 為 `start`、`cancel` 或 `recover_cleanup`。`start` 欄位為 `action`, `waypoints`, `torque_release_canary_confirmation`, `torque_release_canary_acknowledged_at_utc`，可選 `stage` (`rate_qualification_only` 或 `rate_and_t_ref_search`)。省略 stage 為 rate-only。Waypoint 為 `{pan_degrees, tilt_degrees}`；路徑須有 1–12 點且實際涵蓋兩軸。Canary 確認必須是 `TORQUE_RELEASE_CANARY_OK`，時間戳需為 UTC ISO timestamp。`cancel` 接受可選 `session_id`；`recover_cleanup` 要求 `session_id`。 |
| `GET /api/experiment/phase1-rate-study/archive?session_id=…` | 回傳該 session manifest、完整性、行數、格式錯誤數與診斷。 |
| `GET /api/experiment/phase1-rate-study/archive/artifact?session_id=…&name=…` | 只允許 `manifest.json`, `events.jsonl`, `samples.jsonl`, `SHA256SUMS`。 |
| `GET /api/experiment/phase1-candidate` 或 `/status` | 回傳單次 candidate session snapshot。 |
| `POST /api/experiment/phase1-candidate` | 單次單軸 canary。Start 欄位必須恰為 `action`, `axis`, `target_degrees`, `t_ref_seconds`, `update_rate_hz`, `torque_release_canary_confirmed`; canary 欄位是 boolean `true`。Cancel 接受可選 `session_id`。這不是多組 rate qualification / `T_ref` 搜尋 workflow。 |

所有上述 POST 都走 control mutation idempotency gate，必須提供且只提供一個 `Idempotency-Key` header。Study start 的 canary 字串／UTC timestamp 與 candidate start 的 boolean 不是可互換欄位。

前述文件（已在 commit d1b4545 移除，可從 git 歷史復原）最新記錄的 Lyra readback（`f2d4345`, 2026-10-05T01:31:54Z）只描述當次部署：當時 API healthy/active、0 個 artifact 差異、沒有運動或研究 session。這是有時間戳的歷史 readback；本文件不宣稱它是目前運行版本。它沒有證明機械空間、canary、實際命令／回讀頻率或任何運動品質。尚未取得 clearance/canary 與實機 rate qualification、`T_ref` 搜尋結果；因此不能宣稱 Phase 1 硬體研究通過。

## 歷史 duration-study 相容性

`tools/reports/motion_duration_study_report.py` 和 `src/gimbalctl/motion/studies/archive.py` 是舊 archive 的離線 reader/report path，不是新的 Phase 1 runner。歷史 session 沒保存操作者輸入的 `T_ref` 時，報表最多在所需原始欄位仍存在時提供 `derived_scale_equivalent`；該值不能冒充原始 `T_ref`、規劃輸入或實機到位時間。2026-10-03 已清除舊 session 原始目錄，保留的歷史摘要不能由現存 raw trace 重算，也不能作為新流程通過證據。

Legacy `motion-duration-study` 的 runner 已從 source 移除（含 `start`／`cancel`、duration candidate policy 與其硬體 callback）。其 base、`/status` 與 POST 一律回 `410 Gone`，body 為 `{"status":"error","error":"study_retired","replacement":"/api/experiment/phase1-rate-study"}`；GET `/manifest?session_id=…` 與 `/artifact?session_id=…&path=…` 由唯讀的 `MotionDurationStudyArchiveReader`（`src/gimbalctl/motion/studies/duration_archive.py`）繼續服務舊 session，manifest schema 與 artifact allowlist 不變。舊 `motion-speed-ladder` 的 base／status／POST 同樣回 `410 Gone`。

## 分開判定實作、發布與實驗

- **離線程式／文件**：workflow、fake clock/CAN contract、資料 schema、報表和完整性測試需完成後獨立檢查。Combined study workflow 已整合；部署/readback 不代表硬體研究已通過。
- **部署／runtime readback**：只有在明確允許部署並通過正式 legacy-owner adapter/preflight 後，才讀回 release identity、實際程序版本和 API capability。部署收據或 repo source 都不能代替 Lyra 運行版本讀回。
- **實機研究**：依序做 operator 監督的 torque-release canary、更新率資格、`T_ref` 搜尋和重複路徑；保存 Encoder/driver 讀回。未做此步之前，不公布最高穩定更新率或最快可重現 `T_ref`。
