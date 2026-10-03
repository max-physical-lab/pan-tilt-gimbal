# 分頁式操作面板與控制模式

面板檔案責任與跨層品質門檻遵守 [05 — 軟體架構與檔案責任](05-software-architecture-and-file-scope.md)。

## 目的

把目前長捲動頁面整理為清楚的分頁操作介面。操作者能一邊看即時影像一邊控制；一般操作、系統診斷和實驗工具各自有清楚位置，但馬達控制邏輯仍由同一個 Pi 控制核心負責。

## 初步檔案範圍

- `web/gimbal_panel.html` 目前約 2,870 行，包含大段樣式與前端互動；拆為 HTML shell、CSS、typed/API client、操作模式、影像、研究和診斷模組，不再持續向單頁追加功能。
- `tools/gimbal_panel.py` 僅承擔靜態資產服務和路由；`tools/gimbal_tailnet_panel_deploy.py` 必須同步更新 artifact allowlist、hash、預檢和 rollback，支援新增資產路徑。
- 後端 motor API／control core 保持 UI 無關；若姿態目標需新 request schema，新增清楚的 API contract/use-case adapter，數學交給 planner，硬體動作仍交由唯一 CAN owner。
- `tests/test_panel_information_architecture.py`、panel/API contract tests 及 asset serving/release tests 按責任分層；不要把版面重構測試變成另一份大型全域 JS 測試檔。

## 資訊架構

### 全頁固定狀態列

- 馬達電源、兩軸 CAN／控制可用狀態、目前控制模式及最後有效 Encoder 資料年齡。
- 保持／放鬆為與「電源通電／斷電」不同的狀態；通常供電常開。斷電操作放在明確的電源控制區，並提示其影響。
- stale／offline 資料不能以舊值顯示為目前狀態；會移動硬體的控制需依新鮮 readback 和 interlock 狀態啟用。

### 分頁一：操作與影像

- 同一頁並排／上下排列即時 Camera 畫面與操作控制；窄螢幕時影像和主要控制仍能快速切換觀看。
- 顯示目前 Pan/Tilt Encoder 位置、目標角度和資料新鮮度。目標與實際回讀使用不同視覺樣式。
- 模式選擇有兩種，切換要有明確的停止／轉交狀態，不能讓前一種模式的舊命令繼續生效。
- **角速度模式**：Pan、Tilt 獨立控制；每軸有速度方向與大小。沿用目前按住才轉、放開／失焦立即停止的操作語義。
- **姿態目標模式**：全機耦合，一次設定 Pan 目標角、Tilt 目標角、`T_ref` 與位置命令更新率。不可拆成每軸各自的時間或速度參數。
- 姿態模式顯示規劃中／移動中／抵達目標／Encoder 停穩／失聯等狀態，提供平滑停止及明確取消行為。
- 電源與保持控制置於操作頁穩定可見處：通電／斷電、保持／放鬆，顯示各自最新讀回與操作結果。預設採通常通電；停用保持力矩需先確認已停止。
- Camera 僅即時預覽；不加入錄影控制或錄音分析。

### 分頁二：研究

- 啟動／取消 Phase 1 session，顯示當前路徑、`T_ref`、位置更新率階段、軸／組別、進度及最新結果。
- 研究頁只負責顯示及呼叫研究 API，不複製規劃器、CAN 排程或資料封存邏輯。
- 顯示資料完整性、有效 Encoder 資料率和取消／錯誤原因；不把設定值標成實測值。

### 分頁三：診斷

- CAN/RX/TX 頻率與資料 age、Encoder 缺口／錯誤、位置寫入 deadline、服務狀態、感測器／Pi 健康摘要及必要原始事件。
- 原始 trace 和技術細節預設收合；主要操作頁維持簡單。

## 控制流程與狀態

1. 頁面載入先取新鮮狀態；未確認電源／CAN／Encoder 參考時，禁止開始運動。
2. 同一時間只允許一個運動模式擁有控制意圖。模式切換時先要求目前模式受控停止，清除舊意圖及 lease，再允許新模式接手。
3. 角速度模式沿用既有分軸 F6 速度 lease／watchdog；瀏覽器停止事件遺失時由 Pi watchdog 停止。
4. 姿態模式傳送一個耦合目標，Pi 本地規劃與 CAN 排程執行；網頁刷新或抖動不作控制時鐘。
5. 目標變更採 latest-wins 並由規劃器平滑接續；取消或 Stop 進入明確停止狀態，待 Encoder 確認後回到 idle。
6. 供電控制、CAN enable/disable、holding/release、位置參考擷取是獨立操作；每一項的命令受理、控制器回覆和實際效果分開顯示。

## 版面與互動準則

- 主要操作及影像不需要在長頁中來回捲動尋找；每一分頁只放一個主要工作。
- 常用操作大按鈕、危險操作明確分組；保持／放鬆不與斷電混成同一個切換鈕。
- 顯示 `T_ref` 單位和路徑長度換算結果；不讓一般使用者輸入內部 jerk、CAN opcode 或每次 move duration。
- 同一個狀態只用一個明確文案；目標、實測、未知／過期視覺上可分辨。
- 影像連線中斷不影響安全停止；但需符合研究開始前對操作視野的要求。
- 桌面、平板、手機版面都能操作；鍵盤 focus、觸控放開和頁面失焦停止要有測試。

## 實作與驗收

- 先建立 UI 狀態圖和 API 契約，再切頁面元件／CSS/JS；不得把功能繼續累積到單一 HTML god file 的巨型 inline script。
- 前端模組不共用可變的 window-global 控制狀態；透過單一 API client 和小型狀態 store/event contract 溝通，模式切換只由一處仲裁。
- 研究頁只呼叫後端既有 session API；操作頁只送控制 intent；診斷只讀觀測資料。資料模型共用，副作用邊界清楚。
- 測試：模式切換時序、雙軸姿態請求、速度模式每軸獨立、Stale 資料禁用運動、停止／失焦、掉線、保持解除、電源錯誤，以及窄版面可用性。
- 以純本機預覽確認版面後，使用正式 tailnet-panel allowlisted release 發布；讀回活躍 release identity 和頁面版本。面板發佈不重啟 CAN owner。
