# 操作面板布局與控制模式

本計畫只處理日常操作面板。實驗由獨立 API／CLI／研究流程執行，**面板不提供研究分頁、研究啟停按鈕或研究 session 操作**。程式責任與拆檔原則遵守 [05 — 軟體架構與檔案責任](../05-software-architecture-and-file-scope.md)。

## 目標

- 把原本集中在一個長捲動視窗的內容改為精簡分頁。
- 日常操作與即時影像同頁呈現，操作時可持續看到相機畫面。
- 速度模式仍由 Pan、Tilt 分軸控制；目標姿態模式是雙軸耦合控制。
- 清楚區分馬達電源通電／斷電與驅動器保持／放鬆。
- 狀態摘要持續可見；詳細觀測資料獨立放在診斷頁。
- 前端不重寫球面幾何、不直接執行運動規劃，也不建立第二個 CAN 控制者。

## 頁面與操作

### 固定狀態列

- 顯示馬達電源、兩軸連線／使能狀態、目前模式及 Encoder 資料新鮮度。
- 電源控制與保持／放鬆分開呈現；保持力矩不是電源狀態。
- 狀態超過 2.5 秒或不可用時，鎖住保持／放鬆、速度／位置命令、歸零及重新供電。分軸停止和需二次確認的手動斷電保留作為安全失電操作；斷電 API 自己會先送停止與放鬆命令。
- stale、離線或不安全狀態不得以舊值冒充目前狀態，姿態控制狀態／故障訊息即使切回速度模式仍持續可見。

### 分頁一：操作與影像

- Camera 即時畫面與操作區同頁並列，窄螢幕時改為適合觸控的上下排列。
- 全頁只有一個動作模式選擇器。
- **角速度模式**：Pan 和 Tilt 各自調整並按住控制；放開、失焦或離開頁面時沿用既有停止語義。
- **目標姿態模式**：一次輸入 Pan、Tilt 相對角度、共同 `T_ref` 和位置更新率；不拆成每軸速度或時間。
- 擷取 Encoder 位置後，目標角度表示相對軟體參考點的軸座標，不能標示或暗示為絕對方位角／仰角或實際視線角距。`T_ref` 是依參考點座標計算的名義單位球路徑時間尺度，不是實測運動時間或可達性保證。
- 姿態控制使用 `POST /api/motion/position/path`；前端只傳目標路徑、`t_ref_seconds` 與 `update_rate_hz`，不在瀏覽器重算幾何或宣稱實際馬達跟上。控制服務支援此 request contract 後，回報換算時間、planner minimum 與動態峰值作診斷；不因 planner nominal minimum 改寫或拒絕 T_ref 導出的請求時間。既有角度軟限位、座標表示範圍與唯一控制 owner 等硬邊界仍適用。
- 影像只作即時預覽，不提供錄影或錄音分析。

### 分頁二：診斷

- 顯示 CAN/RX/TX、Encoder 資料 age／缺口、位置更新時序、服務與感測器狀態及原始 trace。
- 技術細節可收合；診斷頁不控制研究 session。

## 模式切換與安全狀態

1. 頁面載入先讀取新鮮狀態；未確認電源、CAN、位置參考與後端能力前，不得開始耦合位置運動。
2. 同一時間只允許一種運動模式擁有控制意圖。進入位置模式先停止速度意圖，再擷取兩軸參考點；回到速度模式前須停止路徑並確認 Encoder 穩定，接著解除位置參考。
3. 姿態路徑在 Pi 的控制服務中規劃與執行；瀏覽器只提交目標與參數，不作控制時鐘。Capability 僅表示支援這種 API 請求，不代表已由實機證實可達或通過跟隨驗證。
4. 取消、掉線、服務不支援、讀回過期或參考狀態不完整時，鎖住新的運動命令並呈現原因。
5. 通電／斷電、保持／放鬆、CAN enable／disable 和位置參考擷取是不同操作，各自顯示命令結果與最新讀回。
6. 姿態移動只在兩軸位置控制狀態皆為 `ready`／`settled`、路徑非故障且狀態新鮮時可用。故障時先到診斷頁確認；若 API 仍回報軸故障，面板不提供繞過或假裝清除的按鈕。等控制器/API 允許軸回復並回報安全狀態後，才可解除位置參考、重新擷取並開始新路徑。故障狀態文案保持可見，不隨姿態表單收合。

## 程式責任與檔案範圍

- `web/gimbal_panel.html`：頁面結構、樣式、既有總覽 telemetry；避免加入新的大型 inline 控制邏輯。
- `web/gimbal_pose_controls.mjs`：耦合姿態控制 UI、request builder 與 capability/interlock 檢查。幾何和 motion planning 不屬於此模組。
- `web/gimbal_control_interlocks.mjs`：共用狀態新鮮度、保持／放鬆與供電按鈕可用性政策；手動斷電 stale fail-safe 例外在此明確定義與測試。
- `tools/gimbal_panel.py`：只服務面板靜態模組資產與既有 API proxy。
- `tools/gimbal_tailnet_panel_deploy.py`、`tools/gimbal_release.py`：面板資產 allowlist、runtime identity 與發佈清單需涵蓋新增模組。
- `tests/test_panel_information_architecture.py`、`tests/test_panel_pose_controls.py` 及面板 asset/release tests：驗證分頁邊界、請求契約、能力未宣告時停用及資產供應。
- 不修改 CAN owner、Encoder／auto-return、motion planner/runtime 或研究執行架構。

## 驗收與狀態

- [x] 操作與影像同頁；診斷獨立分頁；沒有研究 UI。
- [x] 保留速度模式分軸控制，加入全機耦合姿態表單與軟體參考座標標示。
- [x] 將姿態面板控制邏輯拆到 ES module；靜態服務與 release allowlist 登記該資產。
- [x] 前端只有在後端明確宣告 `t_ref_path_scaling: true` 時才允許送出位置路徑；request payload 有獨立測試。
- [x] 後端 API owner 已落實 `GET /api/motion/position/path/status` capability 與 `POST /api/motion/position/path` T_ref 請求契約；以 captured-reference unwrapped Pan/Tilt 軟體座標計算名義路徑尺度，回報 requested duration、planner minimum、是否低於 minimum 及必要的位置更新數門檻。該時間是請求尺度，不會被 clamp 成 planner minimum，也不代表實機已達成或安全可達。實作與契約測試見 `src/gimbalctl/operator_motion_path.py`、`tests/test_motion_api.py`。
- [x] 依正式發布流程部署面板及後端控制 API，並讀回實際 runtime；收據與當時檢查結果見下方「完成證據」。

## 完成證據與範圍

截至 2026-10-04，本計畫所定義的面板與 API 部署驗收已完成：

- 面板 release 收據 `/tmp/pan-tilt-gimbal-panel-receipt.json`：成功，release ID `f277f39e39cfebbd8cf7f053f002928acb5031299ad591464dd45e1ab14ee077`，面板來源 commit `b1cfbd0ffaa64612eeed31f7091392d99ea6f740`。只重啟 `pan-tilt-gimbal-panel.service`；沒有 CAN／馬達命令，GPIO 狀態不變。
- 2026-10-04 02:38 UTC 的正式 runtime status：面板健康、運行來源 commit 為 `b1cfbd0`、`artifact_diff=0`。瀏覽器 live DOM 確認操作與影像分頁、診斷分頁均存在；刷新後兩軸顯示 online，並可讀到驅動器保持狀態。
- 控制 runtime release 收據：成功，release ID `50daa75f4da7db167f5280617b67bf42528034142b3d1df4f967c71e126f2112`，來源 commit `109a2b955ead87a0c1fbc86cfc4c43f37b72c163`。只發布 `pan-tilt-gimbal-api.service`；面板服務恢復為 active。沒有 CAN／馬達命令；官方 control runtime verify 全部檢查通過。
- 控制 API 直接讀取及經面板 proxy 讀取 `GET /api/motion/position/path/status` 均回報 `t_ref_path_scaling: true`、`latest_pose_retarget: true`、`active_retarget: false`、預設更新率 100 Hz，與本計畫姿態 UI 所需能力相符。
- 在 commit `109a2b955ead87a0c1fbc86cfc4c43f37b72c163` 上完整測試為 `1230 passed`；Ruff 與 `git diff --check` 通過。測試驗證程式契約，不替代硬體動作測量。

完成界線：這證明操作面板、能力協商、請求契約及部署後 runtime 已連通並可讀回；本次未執行實際 Pan／Tilt 姿態運動，因此不代表運動時間、平順度、跟隨誤差或可達性已驗證。這些屬於 [02 — `T_ref` 姿態路徑規劃與 Phase 1 研究](../02-tref-motion-planning-and-phase1.md)，仍須獨立完成。部署後的 100 Hz 是目前 API 預設值，不是經比較後選定的最佳刷新率。
