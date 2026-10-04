# `T_ref` 姿態路徑規劃與 Phase 1 研究

程式檔案拆分和品質門檻遵守 [05 — 軟體架構與檔案責任](05-software-architecture-and-file-scope.md)。

## 目的

讓使用者用一個可跨路徑長度比較的速度尺度調整雙軸姿態移動；`T_ref` 是路徑尺度輸入，不是單次動作時間欄位。Phase 1 固定可重現路徑，先資格測試位置命令更新率，再固定通過的更新率搜尋更小的 `T_ref`，分別判斷實際到位、停穩和可重現性。

## 初步檔案範圍

- 純幾何／時間尺度：新增獨立小型 module，負責單位球路徑長度與 `T_ref` 換算；`src/gimbalctl/motion.py` 保持純數學和可重用 planner，不加 HTTP、CAN 或 archive。
- 運動執行：目前 `src/gimbalctl/motion_runtime.py` 混合 profile、位置狀態、tick、feedback、correction 和 trace。先以 contract tests 保護現有行為，再依責任抽成 profile、position state machine、feedback/settle observer、setpoint scheduler、metrics/snapshot；原入口可暫留薄 facade，逐步遷移 callers。
- 研究 workflow：目前 `src/gimbalctl/motion_duration_study_runtime.py` 一個類別包攬 session lifecycle、group 執行、準備／釋放、等待到位、取 trace 和封存。拆成 typed session config/state、study coordinator、group executor、capture、acceptance、archive/report collaborators。
- 舊速度 cap 階梯：`motion_speed_ladder_runtime.py` 停止新增功能；後端 route/facade、舊測試和 legacy artifact 相容性在確認資料清理與新 API 後分階段移除，不將原功能搬成另一個巨大 runtime。
- API、面板及研究報表只依賴公開的 use-case/schema；不將 path geometry 或統計演算法複製到 `tools/gimbal_control_api.py`、面板 JS 或研究 orchestrator。

## 歷史整合快照（2026-10-04 main replay；其後有更新）

**整合快照（2026-10-04；replayed main `a571c77d24d08b9a559b23b519cb7103daec9a6c`）**：雙軸 `PositionController`／coordinated-path lifecycle、camera host adapter、append-only Phase 1 archive writer 及 overflow 後固定 partial 語意均已整合。獨立 Phase 1 workflow branch 已有型別化 rate qualification、`T_ref` 搜尋及薄 coordinator；另有離線 `Phase1StudyApplication` session lifecycle，組合 coordinator 與 Encoder capture/archive，提供非同步 start/status/cancel、終態與 partial 封存、finalization retry，並以 fake ports 測試。session port contract 已拆成短暫 `start_*` admission 回傳 typed cancellable handle，worker 在 gate 外 `wait()`；commit `fe913ff` 加入 admission/cancel 共用 gate、active handle 單次中斷及 concurrent cancel single-flight。只有 production adapter 遵守此契約，才能保證 stop/start 排序。目前沒有 production adapter，因此不能聲稱硬體取消安全已驗證。lifecycle commits `6ab766a`、`19c81ac`、`fe913ff` 在 worktree `codex/phase1-session-application`，尚未整合至 main。此切片不含 HTTP/API、CLI、production hardware/CAN adapter 或 Lyra runtime composition；不可據此宣稱實機研究可執行。

- **Phase 1 固定路徑契約（程式碼完成，source-only）**：`Phase1StudyPath` 現在要求 1–12 個不可變 Pan/Tilt waypoint 與具 UTC 時戳的精確 `TORQUE_RELEASE_CANARY_OK` acknowledgement；Pan 相對 reference 限於 ±60°。所有 rate/candidate request 都攜帶同一個 session path，並可明確展開為 reference → 正向 waypoints → 沿途反向 waypoints → reference；折返點不重複，避免產生 planner 不接受的零長度 segment。`segment_fractions` 數量必須等於展開後的路徑 segment 數。完成的 trial/candidate 必須回傳實際擷取的 signed-48-bit 0x31 reference counts 及 UTC/monotonic 時戳；Tilt 不套人為角度窗，而是相對該讀回值檢查 F5 signed-24-bit coordinate representability。Session-start archive event 保存原 waypoint、展開路徑與 canary acknowledgement timestamp；trial assessment 保留其實際 0x31 reference。此為離線契約與驗證，不含生產 adapter/API 組合、CAN 動作、Lyra 部署或實機研究；Phase 1 runtime workflow 仍未可執行。

所選更新率的三次 `T_ref_start` 通過證據，只有在最佳仍為 baseline 且全程未形成真實 motion-quality failure bracket 時，才重用為可追溯的重現性證據；若曾形成 bracket，即使 baseline 仍是最佳尺度也會另做三次確認；`rate_levels` 保留完整逐軸 timing assessment，且不再為相同基準額外發出三次候選動作。每筆重用證據都攜帶型別化 `BaselineRateTrialReference`，內含實際更新率、`T_ref_start` 和原始完整 `RateTrialAssessment`，因此僅讀取 `TRefSearchRun` 也可取得軸別時序與 evidence；`CandidateAttempt` 會拒絕與來源 assessment 不一致的 evidence、verdict 或 reason。`e45c69b`／`d6c9732` 已將唯一 monolithic CAN owner 收到的 sequenced raw 0x35 Encoder telemetry 寫入 motion trace，保留接收時間、觀察時間與 sample age；這仍是 telemetry，不提供位置／settle feedback，0x31 仍負責到位與停穩判定。`28f5b92` 移除六個 path-state 欄位的 runtime 動態代理，`655a577` 將兩個 runtime 測試改用公開回應／snapshot／setpoint metadata；`0b1668f`、`6ed446e`、`b771636` 加入 planner-sourced F5 attempt evidence 與 receipt-backed CAN cadence。沒有部署、Lyra runtime 讀回或實機研究結果。

- **Gate 1 純規劃器拆分已完成（僅程式碼）**：commit `fecd41ff93a13f00f19608948116ce7d502defdf` 將原 `motion.py` 拆為 `motion_types.py`、`motion_profiles.py`、`axis_planner.py`、`coordinated_planner.py`。`motion.py` 保留舊 import path 的相容 re-export；`pointing_geometry.py` 已直接依賴協調規劃器。拆分未改規劃演算法，原 11 個 domain／planner 定義的 AST 比對一致；新 domain modules 最大 384 行，且沒有 API、硬體、檔案或儲存依賴。
- **Gate 2 第一個窄切片：位置送出 trace store 拆分（僅程式碼）**：將 F5 位置寫入時間、CAN 寫入耗時、trace ring/cursor/drop 計數，以及更新間隔與分布指標抽至 `motion_trace.py`。`PlannedMotionRuntime` 仍持有鎖並提供時間，CAN 發送和控制狀態也仍留在 runtime facade；speed-readback 與 encoder-feedback trace 尚未拆分。舊 snapshot 欄位順序、位置 trace 欄位順序、ring 容量與序號語義由 contract/unit tests 固定，並把新模組加入 API identity 與 monolithic release/deployer 精確檔案閉包。這只是 Gate 2 的第一個責任切片，不代表整個 runtime 拆分完成。
- **Gate 2 第二個窄切片：速度與 encoder trace storage 拆分（僅程式碼）**：把 `0x32` 速度回讀和 `0x31` encoder 回讀的 ring、序號、丟棄計數、cursor snapshot 與 reset 放入 `motion_trace.py` 的專用 storage collaborators。時間戳、runtime lock、回讀值解讀、settle 判斷、速度推導及 endpoint correction 仍由 `PlannedMotionRuntime` 負責。保留 update-feedback 使用最後一列（即使是錯誤列）、motion encoder 速度使用最近有效成功列，以及 correction 註記原回讀列的行為；`deactivate_all` 仍只清速度列與峰值、不重設速度序號／丟棄計數，也不清 encoder trace。新增測試鎖住 8192 容量、序號／丟棄、snapshot key 順序與這些生命週期語義。此切片不改 public runtime methods、CAN/API 流程或實機行為，也不代表完整 runtime 拆分。
- **Gate 2 第二切片驗證**：位置、速度、encoder trace 的 focused runtime/store tests、release identity 與 monolithic artifact/hash closure 指定測試共 56 passed；修改範圍 Ruff 與 `git diff --check` 通過。未跑全 repo 測試，未發布、未操作實機；此切片沿用第一切片已完成的 control-runtime artifact closure。
- **Gate 2 第三個窄切片：位置座標數學拆分（僅程式碼）**：將 platform-degree／encoder-count 換算、保留 Python `round()` ties-to-even 行為、signed-24-bit F5 可表示性與對稱推導範圍抽到純 `position_coordinates.py`。`MotionAxisProfile` 只提供 encoder resolution 和軸齒輪比作 adapter；runtime 保留機械軟限位決策、waypoint/latest-wins admission、逐 tick fault、generation 與原錯誤字串。F5 command representability 與機械安全範圍分開描述；encoder signed-48-bit reference 保持完整、不截斷。API identity、local/embedded control-runtime artifact closure 和 hash pin 已同步納入新模組。
- **Gate 2 第三切片驗證**：位置轉換、motion runtime contract、trace、release identity 與 monolithic artifact/hash closure 的 focused tests 共 67 passed；修改範圍 Ruff 與 `git diff --check` 通過。未跑全 repo 測試，未發布、未操作實機。
- **Gate 2 第四個窄切片：軸 profile 與 F5 速度欄位拆分（程式碼完成）**：將不可變的 Pan/Tilt profile、明確輸入 environment mapping 的 profile builder，以及 subdivision 與 F5 整數速度欄位換算抽至 `motion_axis_profiles.py`。`motion_runtime.py` 保留 import-time `os.environ` 預設及相容匯出 wrapper；軸運動狀態、規劃、feedback、settling 與動態限制重設仍由 runtime 管理。保持 Pan/Tilt 的 0.97 panel scale、實驗 1.0 scale、速度上限 960°/s、1–256 subdivision（預設 16）、有限 `(0,1]` speed scale、`floor(value + 1e-9)` 與低於一個 F5 單位即拒絕；不新增 acceleration/jerk 上限。新模組同步加入 API identity、local/embedded release artifact closure、閉包測試及發布文件。`tests/test_motion_axis_profiles.py` 與 `tests/test_motion_runtime.py` 共 73 項通過；速度階梯、release identity 與非 camera release focused set 共 200 項通過；修改檔 Ruff 與 `git diff --check` 通過。包含 camera tests 的 broader focused run 為 201 passed、4 failed；4 項是基底既有 camera-stream engine hash pin 不符（檔案雜湊 `697a9356…`、核准值 `fc82af9b…`），本切片未改 camera release 路徑。此切片未部署或做實機驗證；根 checkout 的 runtime-status artifact 清單由整合階段另行更新。
- **Gate 2 第五個窄切片：position feedback 純計算拆分（程式碼完成）**：新 `position_feedback.py` 用 frozen inputs/results 純計算 Encoder 相對位置與目標誤差、F6 RPM→平台角速度、stationary/tracking sample counters，以及 motion Encoder 最近有效回讀列的速度與間隔；`dt <= 1e-6` 時速度維持 unavailable。runtime 保留輸入驗證、上一 trace row／最近有效 row 的選擇、lock、trace append/error 與原列修正、endpoint correction replan/generation，以及雙軸共同 settle 狀態。新增 characterization 鎖住 read-error 列緊接在有效位置列後時，settle stationary counter 仍歸零；既有 motion Encoder trace test 鎖住速度計算略過穿插的 read-error row、使用最近成功列。相關 position feedback、runtime、speed-ladder、release identity 與非 camera release tests 共 193 passed、5 deselected（以 `-k 'not camera'` 排除）；control-runtime artifact closure/hash 三項定向測試通過；修改 Python 檔 Ruff、`git diff --check` 通過。control-runtime deployer engine 雜湊已按最終 bytes 更新為 `8bf8b143…`。未部署、未操作實機；root checkout 的 runtime-status artifact 清單由整合階段另行更新。
- **Gate 2 第六個窄切片：typed motion snapshot 契約（僅程式碼）**：commit `71228b2` 將既有 status/statistics mapping 定義成內部 versioned `TypedDict`；版本只描述 Python 內部契約，既有 JSON 欄位和值不變。目標測試與獨立 review 通過；未部署或做實機驗證。這不代表 Gate 2 完成。
- **Gate 2 第七個窄切片：位置命令 metrics 拆分（僅程式碼）**：commit `37c963c` 將 per-axis F5 command counters、reset、events 和衍生 metrics 移至 `PositionCommandMetrics`，並由 `PlannedMotionRuntime` 委託。runtime 仍負責鎖、axis gates、時間戳、generation、trace 寫入和命令生命週期；不是整個 runtime 重構完成。切片測試與獨立 review 通過，未部署或操作實機。
- **Gate 2 第八個窄切片：每軸位置狀態拆分（僅程式碼）**：commit `af056d0` 新增 `axis_position_state.py`，承接單軸 reference、target、planner advance、settling/correction、stop/release/fault/deactivate/generation 狀態；API validation、runtime lock、雙軸路徑協調與共同 settle barrier 仍在 `PlannedMotionRuntime`。模組為 481 行；當時規劃表的行數估計僅供切片規劃，不是驗收線。保留狀態機內聚，並把下一個切片聚焦於雙軸協調責任。新增測試及 release identity/artifact closure 測試通過；獨立行為與架構 review 無 P1/P2。未部署或操作實機。
- **Gate 2 第九個窄切片：雙軸位置生命週期與協調規劃（僅程式碼）**：commit `4a44421` 新增 `position_controller.py`，把雙軸路徑啟動、生命週期和共同 settle barrier 責任從 `PlannedMotionRuntime` 移出；`coordinated_path_planning.py` 承接路徑 admission／規劃邊界。runtime 因此減少 546 行，仍保留 runtime facade、CAN/API owner 和讀回責任。**這段 transitional 狀態只描述 `4a44421` 當時**：後續提交已移除 runtime forwarding 並遷移兩個測試；Gate 2 仍有 caller／窄 Protocol 與 tick/readback contract 工作。模組大小（475 行、182 行）是觀察資訊；拆分驗收看單一變更理由、狀態所有權和跨層依賴，不以行數當目標。PositionController focused tests 189 passed，release-closure focused tests 14 passed；此切片未部署、未讀回 Lyra、未操作實機。
- **Gate 2 後續：path-state ownership 與測試邊界（僅程式碼）**：commit `28f5b92` 移除 `PlannedMotionRuntime.__getattr__`／`__setattr__` 對六個 `PositionController` path-state 欄位的動態代理；production caller 不再跨模組直接讀這些私有欄位。commit `655a577` 將 `test_motion_runtime.py` 兩個私有狀態檢查改用公開 `set_waypoints` 回應、`snapshot()`、`step()` 與 `PositionSetpoint` path metadata；對稱等長路徑以公開 duration 的一半驗證 waypoint 邊界，retarget progress 由公開 path duration 計算，未新增 production getter/API。獨立 review 通過。這收斂了 path-state ownership 與測試耦合，不代表 caller/RPC/route Protocol 或整個 Gate 2 已完成。
- **Gate 2 後續：F5 command evidence 與 CAN cadence（僅程式碼）**：commits `0b1668f`、`6ed446e`、`b771636` 將每次已開始的 F5 寫入 attempt（成功／錯誤、開始／完成、setpoint、axis/generation 與 planner 提供的 path ID／正規化進度／segment index）寫入 bounded trace；generation stale skip 不算 attempt。attempt envelope 與 CAN TX receipt 的實際 wire 時間分欄，沒有 receipt 時不假裝知道 wire duration。CAN 更新率／間隔僅由 receipt 的 `write_completed_monotonic_seconds` 計算，排除 hold、無 receipt 與失敗列；moving receipt 不足兩筆或時間非單調時明確標為 unavailable，不輸出無效 interval。相關 trace/runtime/API contract tests 覆蓋 success、failure、stale skip、path boundary/retarget 和相容欄位。這仍是記憶體內 evidence producer，尚未接 Phase 1 reducer/session/archive/API，也不提供 0x31 read-cycle freshness 證據。
- **Gate 3 第一個 host-side 切片：camera host adapter（僅程式碼）**：commit `8760d81` 把相機 service 狀態快取／電源 adapter 抽至 `tools/gimbal_camera_host.py`，不碰 CAN owner；後續 commit `1406292` 修正錯誤型別相容性：legacy facade 將例外類別名稱放在 HTTP `error` 欄位，故 camera service／readiness failure 保持回報 `GpioError`，測試鎖住 400 response payload 和啟動失敗後停止 service 的行為。camera/facade/release-closure focused validation 35 passed，變更已納入 runtime artifact inventory。camera status/power 以外的 `ApiState`、motor/position service 與 HTTP handler 尚未拆分；此切片不代表 Gate 3 完成。
- **Phase 1 archive collaborator（離線組合已存在）**：commit `cb33371` 新增 `phase1_study_archive.py`，負責 append-only event/sample JSONL、有界非同步 writer、UTC/monotonic 時間錨、sequence、manifest 與 SHA-256；commit `4bcee67` 修正 overflow 語意，使任何 queue overflow 都固定令 archive 最終為 `partial`，即使後續 safety-stop event 可成功入列亦然。離線 `Phase1StudyApplication` 已在獨立 worktree branch 組合此 writer、Encoder capture 與 coordinator，並測試 capture health、partial evidence 和 seal；尚未接 production adapter/API/CLI，也不操作馬達或代表實機 workflow 完成。
- **Encoder archive 離線工具（非 live receive path）**：commit `03754da` 新增唯讀 `gimbal_encoder_log_report.py`，只分析 gimbal_sweep 的原始 `encoder.jsonl`／0x35 observation schema；它不讀取運行中 CAN、不接手 CAN owner，也不等同 motion trace 的 0x31 feedback。8 個工具測試、Ruff 和 diff check 通過。有效接收率只在序列與 receive timestamps 完整時輸出，缺資料時不把 archive observation rate 說成實際 CAN RX rate。此工具不完成 TODO/01 的 polling/auto-return 接線或實機量測。
- **Phase 1 純 policy helpers（離線程式碼）**：`phase1_study_search_policy.py` 負責 `T_ref` 起始尺度、候選縮短／二分和成功寫入取樣下限；`phase1_study_rate_qualification.py` 負責固定更新率門檻；`phase1_study_motion_acceptance.py` 負責追蹤、端點與停穩 evidence。每個更新率級別需三次 round trip **逐次全部通過**才算 qualified，不用平均值掩蓋失敗；任一次缺少或不合格的 Encoder 證據即為終止性 `insufficient_feedback`。二分只接受完整證據下的 tracking／endpoint／settle 運動品質失敗；F5 操作故障、更新時序、資料／回讀不足及 sample-resolution 結果不能形成 bracket。`MotionFinding` 以明確 `MotionAxis.PAN/TILT` 標記軸別，runtime settle 與 F5 finding 為全域；軸身份不依賴 evidence tuple 順序。對應 51 個 focused tests、Ruff 與 diff check 通過。這些純規則函式已由下一段列出的獨立 workflow 分支呼叫，但該 consumer 尚未 main-integrated、runtime-composed 或連到 API/CAN/archive，也不能視為可執行研究工具或 rate／`T_ref` 實測結果。
- **Phase 1 coordinator/workflow 與離線 session lifecycle（尚未 main-integrated/runtime-composed）**：coordinator workflow 初始實作 commit `b352361b91a711274fb0f863f784083cf0f55170` 新增，後續 `eebb68d` 加強 baseline evidence provenance；`phase1_study_coordinator_contracts.py`、`phase1_study_rate_workflow.py`、`phase1_study_tref_search.py` 與薄 top-level coordinator 負責既定 rate qualification 與 `T_ref` search。離線 application session commits `6452cd4`、`6ab766a`、`19c81ac`、`fe913ff` 已將它與 capture/archive 組合，涵蓋 start/status/cancel、終態和 partial finalization，並以 fake ports 測試。Port 契約用短暫 start admission 回傳含 `cancel()`／`wait()` 的 typed handle，dispatch gate 保護 start-vs-cancel 排序，active handle 單次中斷，重疊 cancel 共用完成結果，blocking wait 在 gate 外；尚無 production adapter 實作或硬體取消證據。固定 100/200/500 Hz qualification、baseline evidence reuse、motion-failure refinement 及 candidate 規則詳見前段。這些 source 尚在獨立 worktree，不是可部署程式；沒有 HTTP/API、CLI、production hardware/CAN adapter 或實機研究。後續仍需 main integration、adapter/API/CLI 組合、部署及獨立 runtime readback，才可形成可執行研究工具。
- **歷史整合工作目錄驗證（截至 `4bcee67`）**：當時全 repo `uv run pytest -q` 為 1027 passed、4 個 socket `ResourceWarning`；Ruff 與 `git diff --check` 通過。全套測試包含保留的 staged release-v2 變更，不應描述為某一單獨 commit 的測試。核准 control-runtime deployer engine SHA-256 為 `0cb1e0437e31aa2bbc0a4ac7ddf9fc60b641a9f15aedbaab69cb7f4976c89687`，這只證明 source/release artifact closure 一致，不是發布收據、Lyra 運行版本或實機結果。
- `src/gimbalctl/pointing_geometry.py` 已提供並測試保留 Pan/Tilt winding 的座標路徑長度，以及 `T_ref × L / π` 換算。
- operator 路徑 API 已採用 `t_ref_seconds` 和 `update_rate_hz`；起點取自兩軸已擷取參考後的 settled software pose，兩軸以一次耦合規劃請求送出。
- API status 只在上述 request contract 可用時宣告 `capabilities.t_ref_path_scaling: true`。回應會列出路徑長度、推導的 requested duration、planner configured-limit minimum，以及 requested duration 是否低於該 minimum；這些數值描述規劃輸入與計算，不代表安全時間或實機已達成時間。
- operator request 不接受 `requested_duration_seconds`；既有研究內部的 duration 欄位仍由研究 owner 限制。相同起終點不建立零時長 planner；單位球長度為零但馬達座標改變時明確回報 scale 不受支援，不改用其他尺度。
- **最新相關離線驗證（2026-10-04）**：在目前整合 HEAD 上執行 `uv run pytest -q tests/test_motion_trace.py tests/test_motion_runtime.py tests/test_motion_api.py`，141 passed，另有 4 個 socket `ResourceWarning`；這是 F5 evidence、path-state 測試與 API contract 的 focused set，沒有跑全 repo suite。coordinator worktree 另執行 rate/workflow、search、coordinator 和 policy/archive focused set，134 passed；Ruff lint、Ruff format check 與 `git diff --check` 通過。沒有跑全 repo suite、部署或操作硬體。
- **仍待完成**：獨立 worktree 中已有 coordinator + capture/archive 離線 session lifecycle，但尚未整合至 main；Phase 1 API/CLI、runtime composition、CAN owner/hardware adapter、0x31 read-cycle freshness 與 F5 rows 尚未接入。fake-port 離線測試不等於 rate qualification 或 `T_ref` search 的 Lyra 實測。完整 archive 仍要求 capture 完整關閉及 writer、manifest、hash、integrity 驗證成功。Gate 2 caller/RPC/route 的窄 Protocol、明確 tick/readback contract 與 reducer 接線仍待完成；Gate 3 `ApiState`、motor/position services 和 HTTP route/facade 拆分仍待完成。舊 `/api/experiment/motion-duration-study` 與 `/api/experiment/motion-speed-ladder` routes/runners 仍在 source，尚未退役；相關舊 report/fetch consumer 也尚未完成遷移判定。TODO/01 已接上的軟體 polling／auto-return receive path 仍需 Lyra 實測回傳率、freshness、漏讀與 TX 影響；TODO/03 的部署與運行版本讀回未做。TODO/04 明確排在 Phase 1 之後。現有 `POST /api/motion/position/path` 是靜態 operator 姿態路徑 contract，不是研究 session API。Repository source/offline tests/release closure 證明不代表部署、live endpoint 可用或實機已驗證；TODO/02 仍未完成。

### 歷史封存與離線重算

- `tools/gimbal_encoder_log_report.py` 是另一個唯讀 archive reader，針對 gimbal_sweep 的 raw 0x35 `encoder.jsonl` schema；它不會補回已刪除的舊 sessions，也不量測目前 CAN receive path。rate、sample age 和 gap 的可用性依 archive timestamps/sequence completeness 判斷；資料不足即標 unavailable，不能推論為馬達端真實封包頻率。

- `tools/motion_duration_study_report.py` 是舊 duration-study archive 的唯讀相容報表入口，不是新的 Phase 1 workflow；對有 manifest 的歷史資料會驗證所列檔案，再從 `groups.jsonl`、逐 move 的 position/encoder JSONL 重算可證明欄位。缺 manifest 時完整性會標為不可得。範例：`uv run python tools/motion_duration_study_report.py <session-dir> --format json`。
- 報告分開標示規劃時間、F5 命令 trace 跨度／間隔分布與 CAN 寫入耗時、Encoder settle snapshot 時間、raw Encoder 終點誤差與跟隨誤差。缺少必要 trace、起點或時間戳時會輸出 `unavailable`；manifest 不符時拒絕分析。
- 舊 duration-study session 若沒有記錄操作者輸入的 `T_ref`，工具只會在 path 長度與 planner duration 都可重算時提供 `derived_scale_equivalent`；它不是原始 `T_ref` 輸入，也不是馬達實際到位時間。舊 runner/API 與 archive 欄位只按歷史相容性處理，不能當作新研究流程。
- 2026-10-03 的研究資料重置已刪除 39 個舊 session 原始目錄。保留的歷史進度摘要仍列有那些 session ID 和彙總數值，但 raw archive 已不在；這些舊彙總不能由現存 trace 重算，不能當成此 reader 的驗證 fixture 或本次重新核實的實驗結果。清理範圍以 [完成紀錄](DONE/01-research-data-reset.md) 為準。

## `T_ref` 定義

- 姿態目標為 Pan/Tilt 共同形成的相機指向；路徑幾何先投影到單位球上的視線路徑，長度為 `L` 弧度。
- `T_ref` 定義為沿相同規劃曲線和起終點停穩規則，走完單位球上的 `π` 弧度所需的參考時間。
- 固定路徑形狀與時間參數化時，距離 `L` 的規劃時間為：`T_path = T_ref × L / π`。相應速度尺度為 `π / T_ref` rad/s。
- 若 Tilt 為視線仰角，球面微分距離為 `ds² = dTilt² + cos²(Tilt) × dPan²`。實作需先固定角度座標、軸旋轉順序及正負方向；若路徑在完整相機姿態上定義，需評估 SO(3) 姿態距離，不能把球面視線距離誤稱為完整相機姿態距離。
- 路徑長度不能單獨決定峰值速度；相同 `L` 但 waypoint 形狀不同會有不同曲率／軸分配。規劃曲線的起終點條件、waypoint 連續性和速度尺度需固定後再比較。
- 面板只暴露 `T_ref`，不再提供每次運動的直接 duration 欄位。API 可記錄由 `T_ref`、路徑長度及曲線算出的實際規劃時間，供復盤使用。

## 規劃器工作包

- **Gate 1 — 純規劃器 domain 拆分：完成**。成果、相容匯出與驗證範圍記於「目前程式進度」；本 Gate 不包含 runtime 重構、session workflow、發布或實機研究。
1. **幾何與 API 垂直切片已完成程式實作**：幾何單元測試涵蓋同 Tilt 純 Pan、純 Tilt、斜向路徑、零距離、跨 Pan wrap 和 Tilt 多圈；operator API 以 captured-reference unwrapped Pan/Tilt 座標計算 `L`，並測試 `T_ref`、更新率、zero cases 和 planner minimum diagnostics。尚須完成下列 planner/runtime、發布及實機工作。
2. 將姿態目標、路徑長度、`T_ref` 映射到現有 jerk-limited 參考曲線；沿用成熟路徑核心，不另造最小加速度標準差演算法。
3. 起點與終點停穩；多 waypoint 中間點連續經過，不預設逐點煞停。對各軸反向、Pan wrap 和 Tilt 多圈定義清楚的路徑選擇規則。
4. 將雙軸 setpoint 按同一時間尺度協調，保持視線路徑幾何；分別記錄各軸的參考角度、規劃速度、F5 目標座標與 Encoder 實際位置。
5. 允許只更新靜態目標時由規劃器平滑轉向新目標；新目標取代舊目標採 latest-wins，不排隊執行過時目標。
6. 研究範圍依凍結的研究契約：Pan 每組相對新擷取的 reference 限於 ±60°；Tilt 不另加任意角度窗，目標 encoder count 必須落在 F5 signed-24-bit 可表示範圍；F5 速度欄位 ceiling 固定為現有程式可表示的 960°/s，研究 `command_scale` 固定為 `1.0`。這些都是命令設定，不是馬達可安全或實際達成速度的證明。Velocity/acceleration/jerk limits 作基準曲線及診斷，不作 `T_ref` candidate 硬門檻；不得把舊 cap 階梯或加速度平均化當成目標。真實機構空間仍須由操作者確認，必要停止和通訊限制保留。

## Phase 1 研究規程

### 固定條件

- 固定軸校正、起點、路徑 waypoint、規劃曲線版本、伺服設定和 CAN owner。
- 每次 session 在兩軸擷取當下 Encoder 參考，不執行歸位或重設馬達零點。
- 每次 session 使用同一組明確提供的 1–12 個 Pan/Tilt waypoint，並做 reference → waypoints → reverse waypoints → reference；操作者先確認機構路徑安全。研究前須由操作者監督 torque-release canary，確認解除保持後沒有下墜、可見移動或線材受力。未來 CLI/API 尚未實作：CLI start 前必須要求操作者輸入精確字串 `TORQUE_RELEASE_CANARY_OK`，再將 acknowledgement boolean 傳給計畫中的 API，並在 manifest 保存 `operator_torque_release_canary_acknowledged_at_utc`；這是操作者聲明，不是感測器驗證。canary 未完成或結果不確定時不得開始自動研究。
- 更新率資格階段固定 100、200、500 Hz，每級最多三次相同 round trip；先選時序及運動證據均合格的最高更新率，再固定它進入 `T_ref` 搜尋。Encoder 回讀不足是資料品質失敗，不能用來放行下一級。
- 以該固定路徑的 limits-based planner minimum duration `T_min` 和球面路徑長度 `L` 設定保守起始尺度：`T_ref_start = 2 × π × T_min / L`。所選 rate 資格階段的三次 `T_ref_start` round trip 同時計入首個候選，不重跑相同基準。
- 檢查之前核准的一次性 session 清理範圍與清理紀錄；新 session 一律唯一 ID、禁止覆寫。

### 研究步驟

1. **更新率資格**：固定路徑與依 `T_ref_start = 2 × π × T_min / L` 算出的保守尺度，依序測 100／200／500 Hz，每級三次相同 round trip。各軸 moving F5 成功平均頻率需 ≥目標的 90%、write interval p95 ≤1.5 個 target period、late interval ≤1%；三項均為時序合格條件。
2. **Encoder 證據資格**：每個更新率候選，每軸有效 Encoder rate 需 ≥目標 rate 的 80%、sample age p95 ≤2 個 target period，且不可有超過 3 個 target period 的連續缺口。未達成即標 `insufficient_feedback`、保存已完成資料並終止 session；不能繼續升頻或開始 `T_ref` 搜尋。設定值不等於實際命令率或回讀率。
3. **固定更新率後搜尋 `T_ref`**：所選 rate 資格階段的 `T_ref_start` round trip 作為首個候選；之後每候選乘 0.8，總候選最多 10 個。遇到實際運動不合格，可在最近通過與該失敗值間最多二分 4 次，或到差距 ≤最近通過值的 10%。若低於每個 planner segment 至少 5 筆成功 F5 updates 的解析下限，就不送命令；這是 `blocked_by_sample_resolution`，不是馬達運動失敗。不得把 planner 的 limits-based minimum 當成物理到位時間。
4. **保留凍結的動態及端點門檻**：運動組需無 F5 write error、runtime 為 `settled`，最後 3 筆不同 CAN read cycle 的新鮮 Encoder 誤差各 ≤0.35°、driver speed 絕對值各 ≤0.25°/s、sample age ≤0.5 s，且樣本橫跨至少 0.2 s。運動中的每軸最大 tracking error ≤`max(0.35°, 0.10 × 該軸本 session 最大目標偏移)`；零位移軸不套用此條。若回讀不足，不能判 pass。AxisLimits 超出本身不作候選失敗條件；實際跟隨、端點及安全結果才判定運動品質。
5. **最快候選重現與 outcome 優先序**：若取消、執行失敗、feedback／evidence／sample 不足或三次重現未全通過，先回報對應 terminal outcome，不映射成搜尋成功結果。其餘情況下，真實 motion-quality failure 形成 bracket 後，先做最多四次有界 refinement；bracket 關閉或 refinement 額度用完時，候選最快值再重現三次，三次均通過才報 `fastest_reproducible_t_ref`。只有實際測試並通過 sample floor 才報 `fastest_within_tested_floor`。10 個 geometric descending candidate slots **包含已測的 `T_ref_start` baseline**，所以最多再送 9 個較小尺度；若這十格先於 floor 測試耗盡，且沒有真實 motion-failure bracket，報 `candidate_limit_reached`，附上通過重現的 best candidate，但不得聲稱 floor 已測或已找到最快值。真實 motion failure 會進入 bounded refinement，不以候選額度耗盡取代 bracket 結果。以上都不宣稱物理極限。
6. **到位後釋放**：每組先確認 fresh Encoder settle；再由同一 CAN owner 釋放位置 reference、停用兩軸 driver，並讀回 `enabled=false`。`motor_is_still_moving` 依凍結契約每 50 ms 重試、最多 5 秒；若停止或 disable 未確認，保留 enable 並終止，不進下一組。下一組由同一 owner 重新 enable、讀回並重擷取 reference。

## 資料與判讀

- 原始資料至少有：程式版本／設定雜湊、軸校正、起終點與 waypoint、`L`、`T_ref`、推導規劃時間、命令設定／實際間隔、CAN 寫入時間、Encoder raw counts／接收時間、`0x32` 回讀、fault／missed deadline、端點誤差、端點首次到達時間、停穩時間與組間解除保持結果。
- 原始 trace 不可覆寫；摘要及圖表由 trace 重算，存檔列 SHA-256。失敗及取消的局部 session 也保留。
- 「planner 推導的 `T_path`」、「最後一筆 moving F5 write」、「Encoder 首次進入 endpoint deadband」、「Encoder 確認 settled」、「driver disable 確認」分開記錄。`T_path = T_ref × L / π` 是規劃時間，不是實際到位、停穩或解除保持所需時間；等待回授的時間不得併稱機械移動時間。
- Phase 1 只研究高速、平順到位及重現性；本輪不分析噪音、IMU 或震動。Camera 僅供面板即時查看，不錄影。
- 每個歷史結論標註證據等級：規劃輸出、實際 TX、驅動器回讀、Encoder 差分、端點停穩；缺少運動中 Encoder 資料就不能宣稱量得真正峰值。

## 完成條件

- `T_ref` 的幾何與時間換算經單元測試，面板／API／報告採一致單位與語義。
- 更新率與速度尺度分開可控、分開測量；結果能從原始資料重現。
- 公布目前最高穩定更新率、最快可重現的 `T_ref`、對應路徑範圍和實際停穩時間；不外推到未測軸／路徑。
- 新版實驗工具與 Phase 1 session API 目前仍是計畫；實作後才由現有受支援的 legacy monolith／唯一 CAN owner 執行。停止、取消、資料封存與組間解除保持均需可驗證讀回；source code 或 API contract 不代表已部署或實機完成。
- 研究 runner 已是薄協調層；規劃、硬體動作、回授分析和 persistence 可由 fake clock/CAN/archive 分別測試，無新增 god file 或跨層 import。

## Current acceptance snapshot (2026-10-04)

This is a current-state addendum; the preceding commit-by-commit notes are retained as historical records and must not be read as the latest deployment or implementation status.

- **Operator path:** The static `T_ref` position-path endpoint is present in the supported legacy monolith and has been deployed. This is the interactive static-pose path, not a Phase 1 research-session endpoint.
- **Offline research components:** Current main contains source/test slices for the Phase 1 path contract, rate qualification policy, `T_ref` search, coordinator, application/session lifecycle, and evidence/archive primitives. They remain offline components: there is no production hardware adapter/composition caller, no Phase 1 session HTTP endpoint or CLI, and no connected end-to-end workflow that runs rate qualification, searches `T_ref`, or archives a complete motion study. No Phase 1 research result has therefore been produced by this workflow.
- **Observed dynamic-limit mismatch (live observation, 2026-10-04 06:36 UTC):** the default planned maximum velocity was 15°/s; F5 command limits read Pan 14 RPM / 14°/s and Tilt 9 RPM / 13.5°/s. No Phase 1 configuration raises these command limits. This is a gating technical mismatch: the frozen research objective describes a 960°/s F5 ceiling and a scale search intended to test faster motion, while the currently observed default configuration remains around 14°/s. Until the implementation's effective command scaling/limits and the intended experiment contract are reconciled and freshly read back, the current configuration cannot substantiate that faster `T_ref` candidates reach their intended speed range. This finding records evidence; it does not choose a new user policy or authorize changing limits.
- **Evidence boundary:** the numeric hardware/configuration observation above was read live at the stated UTC time; it may become stale after configuration or runtime changes. Re-read before a motion experiment. Source implementation, deployment of the static endpoint, and live effective limits are separate evidence.

The plan remains incomplete. Required work includes a production adapter and safe composition through the existing sole CAN owner, a session endpoint/CLI, connected rate qualification and `T_ref` search, append-only motion study evidence/reporting, and measured reproducible results. Preserve the frozen acceptance contract until the command-limit mismatch is resolved through an explicit evidence-backed plan update.
