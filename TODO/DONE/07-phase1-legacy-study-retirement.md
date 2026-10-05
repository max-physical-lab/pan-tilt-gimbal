# P1-SW — 舊研究動作流程退役與唯讀資料保留

> **唯一軟體任務：**本計畫只收斂 Phase 1 過時的研究執行程式與文件。Phase 0 不需要新增控制程式；Phase 0 硬體基線由 [P0-HW](../00-phase0-motor-baseline.md) 驗收，Phase 1 動態行為由 [P1-HW](../02-tref-motion-planning-and-phase1.md) 驗收。TODO/06 的一般 runtime/API 模組化不是此任務範圍。

## 目標與範圍

退役 Phase 1 已被取代的舊硬體研究流程，讓現行研究只保留一套正式 workflow，並讓既有資料在舊動作程式退役後仍可讀取。

本計畫處理程式、測試、文件、發布清單及受支援 runtime 的安全發布讀回。**不包含 Phase 0／Phase 1 的實機動作驗收**；程式收斂完成不表示硬體測試通過。

- **Phase 0：不新增馬達控制程式。**現有 F6 速度命令與狀態讀回已足以進行基礎驗收。Phase 0 尚缺的是實機證據；除非實際驗收證明現有介面無法記錄必要資料，否則不建新服務、控制路徑或資料格式。
- **Phase 1：保留新研究流程，退役已被取代的舊研究動作入口。**保留 `phase1-rate-study` 的 rate-only 與 rate→`T_ref` 流程，也保留供單次候選測試使用的 `phase1-candidate`。
- 保留舊 session 的唯讀清單、資料下載和離線報告能力；舊資料不可移動、改寫或重新生成。
- 不納入 Phase 2／3 即時串流、相機、手機、搖桿，不全面拆解 `gimbal_control_api.py` 或 `motion_runtime.py`，不切換 CAN owner。

## 現況判斷

- Phase 0 是現有程式的實機基線驗收，沒有待新增的控制功能。歷史測試只部分覆蓋 Pan 的 F6 與兩軸的 F5，仍須依 [Phase 0 基線](../00-phase0-motor-baseline.md) 對照後補實機缺項。
- Phase 1 新流程已接入受支援的 monolithic CAN owner，涵蓋更新率資格、通過後的有界 `T_ref` 搜尋、取消、收尾和封存；尚無正式實機搜尋結果。
- **（已完成，2026-10-05）** 舊 `motion-speed-ladder` 與 `motion-duration-study` 硬體 runner 已從 main 與 Lyra 運行版移除；兩者 base／status／POST 回 `410 study_retired`，舊文件已校正為「已退役」。
- **（已完成）** `codex/retire-speed-ladder` 的三個提交已逐項 review 後 cherry-pick 進 main（僅 `gimbal_release_status.py` 的 helper 內容釘選有衝突，依合併後檔案重算）。F5 scale helper 因 duration-study 退役而一併移除，分支已刪除。

## 實作順序

### 1. 固定正式入口並盤點呼叫者

- `phase1-rate-study` 是 rate qualification 與 rate 通過後 `T_ref` 搜尋的正式研究入口。
- `phase1-candidate` 保留為單次候選操作；它不是整套 rate qualification workflow 的替代品。
- 全 repo 盤點舊 runner 的 API、狀態、取消、archive 路由、CLI、release artifact、測試及操作文件。確認沒有面板或部署入口依賴舊 runner 後才移除。

### 2. 退役 speed-ladder 動作程式

- review `codex/retire-speed-ladder` 的 runner 刪除、API 變更、安全回歸測試、capture handshake 和 release manifest 更新；只整合 review 後仍適用的部分。
- 移除 speed-ladder 的啟動／取消能力、runner construction、硬體 callback、執行測試與未使用的速度計算程式。舊 base/status 與 start/cancel 路由回 `410 Gone`，說明 cap-ladder 流程已退役及 Phase 1 正式入口；manifest/artifact GET 保留唯讀服務。
- 保留 `MotionSpeedLadderArchiveReader`、既有唯讀 archive GET 路由及 `gimbal_motion_speed_ladder_fetch.py`，確保舊 session 仍可列出、下載和驗證。
- 驗證 IMU/capture handshake 的修改只移除 speed-ladder 專屬依賴，沒有改變其他觀測或安全停止行為。

### 3. 退役舊 duration-study 動作程式

- 移除舊 duration policy 的 start/cancel 動作、硬體 callback 與 `MotionDurationStudyRuntime` 的 runner construction；Phase 1 新 workflow 和 `phase1-candidate` 不受影響。
- 將舊 session 的 manifest/artifact 查讀從 runner 拆成唯讀 archive reader。保留原 `motion-duration-study` manifest schema、路徑 allowlist 和 HTTP GET archive 契約；保留 `tools/motion_duration_study_report.py` 與其離線報告格式。
- 舊 speed-ladder 與 duration-study 的 base/status/start/cancel 路由統一回 `410 Gone`，格式為 `{"status":"error","error":"study_retired","replacement":"/api/experiment/phase1-rate-study"}`。訊息說明舊流程已退役；replacement 指向新研究入口，但不宣稱新入口與舊 cap/duration 語意相同。manifest/artifact GET 繼續唯讀服務。
- `motion-duration-study` 文件改標為歷史相容資料，不再作為 Phase 1 操作步驟。更新 `docs/gimbal-motion-control-design.md`、`docs/gimbal-panel.md`、`docs/gimbal-motion-phase1-study.md` 和 Phase 1 TODO；保留舊 schema 解讀資訊。

### 4. 完成整合與發布

- 更新 API contract tests、archive reader/report tests、舊端點退役測試、source-boundary tests，以及 control-runtime release/runtime-status artifact 清單。確認 release bundle 不再含已刪除 runner，且含所有存活的 archive reader。
- 保留 Phase 1 新 workflow 的成功、取消、timeout、owner-loss、部分失敗封存與 archive download 測試；新增回歸確認舊 POST 無法啟動任何馬達動作、既有資料仍能讀取。
- 通過 focused tests、完整 `uv run pytest -q`、`uv run ruff check .`、`git diff --check` 及正式 release adapter dry-run 後，才發布實際受影響的 allowlisted 元件。現有待審分支觸及 control-runtime 與 IMU-observer；先由最終 diff 確認元件清單，再各自走正式 adapter 和 runtime/status readback，不發布無關元件。
- 發布前確認沒有舊或新研究 session 正在執行，並依正式 control-runtime preflight 處理服務重啟與恢復。發布後讀回實際 source、process、artifact、health 和 API 狀態；記錄 CAN／馬達命令與 GPIO17 是否維持不變。不得為完成程式整理而執行馬達動作。

## 完成條件與明確邊界

- main 的 Phase 1 新研究入口可用；舊 speed-ladder、舊 duration-study 都不能再啟動硬體流程。
- 舊 speed-ladder 與 duration-study 原始資料仍可透過唯讀 reader／報告流程讀取，manifest schema 和檔案雜湊語義不變。
- 舊文件不再把 duration-study 稱為現行 Phase 1 入口；測試與 release 清單沒有遺漏或幽靈引用。
- 所有受影響 allowlisted 元件都已通過各自的發布和運行讀回；不把 source/test 通過、閒置狀態讀回或 `phase1-candidate` 單次 canary 說成 Phase 0／Phase 1 硬體驗收完成。
- P0-HW 的兩軸基本基線，以及 P1-HW 的更新率資格、`T_ref` 搜尋與重現性，仍須各自依計畫取得實機證據。

## 執行時的保護規則

目前工作樹有其他未提交修改。實作時先重新檢查 Git 狀態，使用隔離於這些修改的 main worktree，保留原有檔案與忽略資料；不 reset、clean 或覆蓋使用者修改。此文件是程式工作計畫，不是硬體操作授權或完成紀錄。

## 完成紀錄（2026-10-05）

四個步驟皆已完成並發布；細節與 commit 清單見 [TODO/06 的「Legacy runner 退役完成紀錄」](../06-five-module-refactor-deep-dive.md)。

- **步驟 1–3：** 入口與 consumer 盤點、speed-ladder 與 duration-study 退役、唯讀 reader／報表保留、文件校正（main `51f7114`）。
- **步驟 4：** 完整 `uv run pytest -q`（1,789 項）、`uv run ruff check .`、`git diff --check` 與 release plan／preflight 通過後，依元件發布。實際受影響的是 `gimbal-control-runtime`（source `79746c9`，preflight 23/23、apply 成功、獨立 verify passed）與 `imu-observer`（preflight 17/17、apply 成功）；面板與風扇與本任務無關，未發布。發布期間馬達電源為 off、GPIO17 維持 low，沒有任何 CAN／馬達命令。
- **與計畫的偏離：** 為了發布被刪除的 runner 檔案，release 工具新增「退役路徑」分類，引擎在 apply 時刪除它們，plan 只放行這兩個檔案的刪除（`bc32d25`、`79746c9`）。
- **已知限制：** observer 發布後單獨 verify 因累積的取樣間隔計數（`sensor_gap_estimates_are_zero`）為 False，非身分／hash 問題；運動中 encoder trace 分支變成死碼，待另開任務。
- **仍須實機證據（本任務不宣稱通過）：** P0-HW 的兩軸基本基線，以及 P1-HW 的更新率資格、`T_ref` 搜尋與重現性。
