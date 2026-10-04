# Phase 1 姿態目標高速到位研究規程

> **狀態（2026-10-05）：rate-only production operation 已部署；硬體 qualification 與 `T_ref` search 尚未完成。** `Phase1StudyApplication` 已透過現有 monolithic API/CAN owner 接入 `/api/experiment/phase1-rate-study`，並提供 status、cancel、archive manifest 和 artifact routes；支援終態／partial 封存與 recovery。此操作只包含固定 100／200／500 Hz rate qualification workflow，沒有 production `T_ref` candidate-search operation。正式 release 後已做 service/artifact/safety readback，未執行馬達移動；因此沒有任何頻率級通過實機資格測試。歷史段落下方若仍標示 routes/adapter「尚未實作」，以本狀態及 TODO/02 最新紀錄為準。

目前 source 也有靜態 operator 姿態路徑 contract：`POST /api/motion/position/path` 使用 `t_ref_seconds` 和 `update_rate_hz`。它讓操作者提交一次雙軸目標路徑，不會建立或管理研究 session。已部署的 `/api/experiment/phase1-rate-study` 僅負責固定 100／200／500 Hz 的 rate-only session；TODO/06 提出的完整 `/api/experiment/phase1-motion-study` 搜尋流程、manifest/artifact contract 及 CLI 仍未實作，亦未接到 rate-only application 的 `T_ref` candidate search。

Repository 仍保留舊的 `/api/experiment/motion-duration-study` source-level workflow，使用 duration-oriented 欄位和政策。它不是新的 `T_ref` Phase 1 workflow。舊 archive reader 僅作歷史資料相容用途；細節見「歷史 duration-study 相容性」。

本文件不授權或執行部署、CAN／馬達操作或實機實驗。任何現行 no-deploy 約束生效期間，只能完成離線設計、實作和測試，不能把 release 或 runtime／硬體證據寫成已完成。

## 研究問題與時間語義

給定固定起點和可重現路徑，先找出可靠的位置命令更新率；再固定通過的更新率，縮小路徑尺度 `T_ref`，找出目前組合下可重現地到位並停穩的最快設定。刷新率和 `T_ref` 分階段變動，不同時調整。

- `T_ref` 是單位球上走完 `π` 弧度的**參考時間尺度**，是路徑速度尺度輸入，不是每次動作的 duration 欄位。
- 對長度 `L` 弧度的固定路徑，planner duration 為 `T_path = T_ref × L / π`；相應速度尺度為 `π / T_ref` rad/s。
- `T_path` 只描述規劃曲線。它不等於最後一筆移動命令時間、Encoder 首次到達目標時間、Encoder 確認停穩時間，或驅動器解除保持時間。這些事件必須分別記錄。
- 沿用現有 jerk-limited planner。velocity／acceleration／jerk 設定用於基準曲線和診斷；本研究不以加速度平均化或某個峰值角速度作為通過目標。
- F5 速度欄位 ceiling 固定為目前程式可表示的 960°/s，研究 `command_scale` 固定為 `1.0`；兩者都是命令設定，不是馬達可安全或實際速度的量測或聲明。超出 AxisLimits 的規劃峰值只作診斷，不單獨作為 `T_ref` 候選的失敗門檻。

## 固定路徑與安全前置

1. 每次 session 使用操作者明確提供的 1–12 個雙軸 waypoint，並以本次新鮮 Encoder reference 表示相對座標。每組依序走 `reference → waypoints → reverse waypoints → reference`。不執行歸位或清零，不使用隨機路徑。
2. 每組 Pan waypoint 必須在該組 reference 的 ±60° 內。Tilt 不另加任意角度窗，但目標 Encoder count 必須能以 F5 signed-24-bit 絕對座標表示。這些是 frozen research bounds，不代表已量得完整機械安全行程；操作者仍須在移動前確認周圍、線材及相機有足夠空間。
3. 研究開始前先確認唯一 CAN owner、健康狀態、軸參考及新鮮 Encoder 回讀。研究工具必須由支援的 legacy monolith/CAN owner 執行；不得另開 CAN client 或讓 split core 接手。
4. 自動研究前要由操作者監督 torque-release canary：在安全位置解除保持後，親自確認沒有下墜、可見移動或線材受力。未完成或結果不確定時，不開始研究。已部署的 rate-only API 要求操作者提供精確字串 `TORQUE_RELEASE_CANARY_OK` 和 UTC timestamp，再於 session manifest 保存此聲明；尚無 CLI。這項確認是人工作業聲明，不得寫成感測器量測結果。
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

本研究規劃的 completed outcome 包括 `fastest_reproducible_t_ref`、`fastest_within_tested_floor`、`candidate_limit_reached`、`no_qualified_update_rate`、`insufficient_feedback` 和 `insufficient_command_samples`。`invalid_data` 是 failed reason；取消、安全停止失敗等使用各自終態。此處只說明前三種 `T_ref` 搜尋 outcome 如何依證據判定。

搜尋終態與證據封存狀態分開判定：即使搜尋符合 `candidate_limit_reached`，只有 Encoder capture 正常啟動並關閉、運動清理已確認、archive 計數和 SHA-256 驗證全部通過，session archive 才能標為 `complete`。缺少 capture、資料遺失或完整性檢查失敗時，仍須封存為 `partial`。

1. **`fastest_reproducible_t_ref`**：觀察到真實運動品質失敗，形成最近通過值與失敗值的 bracket；先完成規定次數／精度內的 refinement，再對選出的最快通過值追加三次確認，全部通過才成立。任何真實運動失敗 bracket 都必須走這條 refinement 路徑，即使下降候選數已達上限。三次確認中若任何一次失敗，session 以 `failed` 終止並記錄 reproducibility failure；較早通過的值仍留作證據，但不能用下列成功搜尋 outcome 取代失敗結果。
2. **`fastest_within_tested_floor`**：沒有更短的真實運動失敗 bracket，且精確 `T_ref_sample_floor` 候選已實際執行並通過時序及運動驗收。只算到下限、跳過下限、或在較長候選遇到 `insufficient_command_samples` 都不能使用此結果。
3. **`candidate_limit_reached`**：十個候選名額（第一個是已通過的 `T_ref_start`，後續最多九個較短候選）都已用完，解析下限仍未實測，而且沒有真實運動失敗 bracket。它是有界研究的正常完成原因之一，不能表述成找到最快物理速度或已通過解析下限。

取消、failed/manual-recovery 狀況、feedback 或 command evidence 不足，以及 reproducibility confirmation 失敗，都是終端結果，優先於以上三種成功搜尋 outcome；不得重新標成 `fastest_reproducible_t_ref`、`fastest_within_tested_floor` 或 `candidate_limit_reached`。時序故障、feedback 不足、資料無效、安全停止失敗和取消不能被視為真實運動失敗上界。`insufficient_command_samples` 保持自己的結果分類；它既不建立運動失敗 bracket，也不等於解析下限已測並通過。

`T_ref` 的比較不以「規劃峰值剛好等於某數字」為目標。需同時報 planner time／peak、實際 TX、Encoder 運動覆蓋、tracking、首次到達、停穩和解除保持結果；缺少足夠回讀時只能報證據不足。

## 時間戳、原始資料與摘要

未來新 session 格式應保存 `T_ref` 使用者輸入、路徑長度 `L`、推導 `T_path`、路徑與 reference、planner／runtime identity、軸設定、每軸 F5 實際 write 起訖時間和 status、Encoder raw count／來源／sequence／receive monotonic timestamp、`0x32` speed readback、fault、tracking 與 endpoint/disable verdict，以及 `operator_torque_release_canary_acknowledged_at_utc`。UTC 時間由 session monotonic anchor 對應；摘要須可由 append-only raw traces 重算並有 SHA-256。失敗、取消及 partial session 也要有 manifest。

運動 tick 不可同步等待檔案 I/O。取消或 sample queue／磁碟／sequence 完整性失敗時走單一受控 stop；不能記錄 incomplete data 卻繼續下一組。規劃曲線、CAN write、Encoder 首次到達、settle 和 torque release 是不同的事件時間線。

## 已部署的 rate-only 介面與尚缺的完整研究介面

目前部署的 rate-only 入口是 monolithic owner 上的 `POST /api/experiment/phase1-rate-study`，status 由該路徑的 GET 取得；POST action 支援 `start`、`cancel`、`recover_cleanup`，另有 `/api/experiment/phase1-rate-study/archive?session_id=...` 和 `/api/experiment/phase1-rate-study/archive/artifact?session_id=...&name=...`。啟動 payload 要有操作者確認字串和 UTC timestamp，session archive 保留該聲明。部署和 endpoint 存在不等於已做實機 qualification。

TODO/06 定義的完整研究入口仍規劃為 `/api/experiment/phase1-motion-study` routes 和只透過 HTTP 操作的 `tools/gimbal_phase1_study.py` CLI。這些完整 workflow routes/CLI 尚未實作；rate-only application、離線 runner、capture/archive composition 有 source 與 fake-port 測試，但沒有 production `T_ref` candidate-search adapter。計畫中的 CLI 必須先要求操作者輸入精確字串 `TORQUE_RELEASE_CANARY_OK`，再把 `torque_release_canary_acknowledged: true` 傳給 start API，並在 manifest 保存 `operator_torque_release_canary_acknowledged_at_utc`。新流程不加研究面板 UI。

舊的 `motion-duration-study` route/runtime 使用 `duration_start_seconds` 等舊 duration-policy 欄位；在新流程實作、替代有效且 consumer 遷移前，不因文件更新而刪除它。也不可把它當作新的 `T_ref` session API 呼叫。

## 歷史 duration-study 相容性

`tools/motion_duration_study_report.py` 和 `motion_study_archive.py` 是舊 archive 的離線 reader，不是新的 Phase 1 runner。歷史 session 沒保存操作者輸入的 `T_ref` 時，報表最多在所需原始欄位仍存在時提供 `derived_scale_equivalent`；該值不能冒充原始 `T_ref`、規劃輸入或實機到位時間。2026-10-03 已清除舊 session 原始目錄，保留的歷史摘要不能由現存 raw trace 重算，也不能作為新流程通過證據。

## 分開判定實作、發布與實驗

- **離線程式／文件**：新 workflow、fake clock/CAN contract、資料 schema、報表和完整性測試需完成後獨立檢查。現有 `T_ref` operator path source contract 不代表新研究流程已落實。
- **部署／runtime readback**：只有在明確允許部署並通過正式 legacy-owner adapter/preflight 後，才讀回 release identity、實際程序版本和 API capability。部署收據或 repo source 都不能代替 Lyra 運行版本讀回。
- **實機研究**：依序做 operator 監督的 torque-release canary、更新率資格、`T_ref` 搜尋和重複路徑；保存 Encoder/driver 讀回。未做此步之前，不公布最高穩定更新率或最快可重現 `T_ref`。
