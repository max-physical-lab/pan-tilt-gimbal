# Phase 2 位置串流與 Phase 3 輸入來源

依賴方向、模組責任與 review gate 遵守 [05 — 軟體架構與檔案責任](05-software-architecture-and-file-scope.md)。

## 位置

本計畫排在 Phase 1 完成之後。Phase 1 由 Pi 規劃姿態路徑；Phase 2 刻意繞過該路徑規劃器，直接提供濾波後的連續位置 setpoint 給內部 F5／馬達位置控制路徑。Phase 3 才替同一個串流介面增加物件追蹤及手機／搖桿等目標供應來源。

不可把 Phase 2 的 direct streaming 和 Phase 1 的靜態姿態目標混成一種控制模式；面板要能清楚顯示目前的控制來源及接手權。

### 目前程式與發布邊界（2026-10-03 稽核）

- Phase 2 的雙軸絕對位置串流尚未實作。`src/gimbalctl/motion.py` 的 `MotionIntent`／`IntentMailbox` 是單軸運動意圖模型，不能視為本計畫的 `PositionStreamIntent`，也沒有接成目前 F5 API 的 position-stream 入口。
- 現有面板姿態路徑和 `retarget_latest` 仍經位置規劃器產生路徑；它們是 Phase 1 姿態控制，不是繞過規劃器的 F5 position stream。
- `T_ref` path 在 legacy monolith 與 split core/facade/RPC 中都有 source-level contract。依目前 release policy，可發布的 control-runtime target 仍是持有唯一 CAN owner 的 legacy monolith；split API/Core 雖有相關原始碼，split deployment 尚不受支援。這份 source/release-policy 盤點不代表 Lyra 當下運行哪個版本。

## 初步檔案範圍

- 新增 source-neutral 的 typed intent/mailbox/filter/coordinator 元件；`src/gimbalctl/motion.py` 保持純規劃數學，`motion_runtime.py` 不直接吸收 camera/mobile/joystick adapter。
- 先由目前受支援發布的 legacy monolith 組裝 stream use case，並透過該唯一 CAN owner 提供窄的 application service；HTTP route 只驗證 schema 並呼叫 use case。不得因 `tools/gimbal_control_core.py`、facade 或 RPC 已有 source contract，就把 split 架構當成可發布或 Lyra 正在使用的 owner。改用 split owner 前，須先完成獨立的 race-free handoff、release、rollback 與運行驗證。
- 新增視覺、手機和搖桿 adapter 時，各 adapter 有獨立輸入解析及狀態，不含 encoder、CAN、軟限位或停止算法。
- 面板端沿用 03 計畫拆分後的 API client/mode coordinator；phase 3 新來源只接共同 intent，不再把更多來源邏輯塞進 `web/gimbal_panel.html`。
- 每類 adapter 有各自的 parser/contract tests、TTL/handoff tests、filter replay fixtures；由共享 coordinator integration tests 驗證模式仲裁及 fault path。

## Phase 2 — 直接位置串流

1. 定義來源中立的 `PositionStreamIntent`：單調時間戳、遞增序號、Pan/Tilt 目標、有效期限、來源 ID 和品質狀態。
2. 建立有界、latest-wins 的雙軸 mailbox；佇列積壓時丟棄舊 setpoint，不依序追趕過期目標。
3. 濾波器明確記錄截止頻率／時間常數與延遲；保存原始輸入與濾波輸出。失聯、NaN、跳變或 timeout 有明確限幅／拒絕／停止政策。
4. Stream adapter 繞過 Phase 1 路徑規劃器，將最新濾波角度直接轉成 F5 絕對座標；仍由唯一 CAN owner 管理 TX、RX、零點、軟體可表示範圍和失效停止。
5. 獨立調整輸入取樣頻率、濾波頻寬、位置發送頻率、Encoder 回傳頻率；任何一個都不冒充另一個。
6. 先離線 replay，再做靜止／極低速／短距離實機 canary，逐步升頻；之後探索 100／200／500／更高 Hz。評估更新率、實際命令年齡、Encoder 跟隨、錯過 deadline、bus/RX backlog、掉樣與位置誤差。
7. 需測試急停、TTL 過期、模式切換、輸入斷線、資料格式錯誤、來源搶占和控制 owner process 重啟前後的狀態。來源失效不能使馬達持續執行最後一個高速目標。

## Phase 3 — 輸入供應來源

### 物件追蹤

- 視覺追蹤模組輸出物件中心／角度目標、confidence、影像 capture timestamp 和目標 ID；不直接發 CAN。
- 完成相機內參、安裝角、像素到 Pan/Tilt 視線角度轉換和延遲量測。
- confidence 下降、目標遮擋、錯誤 ID 或 frame 太舊時，套用明確保持／減速停止／重新捕捉狀態，不能將舊框持續當新目標。
- 以記錄過的影像序列或合成角度 trace 離線回放 Phase 2 adapter，再進行低速實機測試。

### 手機／搖桿操作

- 使用相同目標來源介面；帶序號、時間戳、heartbeat 和 TTL。
- 手機／搖桿只負責送意圖，不直接控制 CAN，也不依賴網頁刷新率當馬達 tick。
- 斷線、低電量／低更新頻率、控制權移交、觸控取消及瀏覽器背景化要能讓資料過期並安全停止。
- 來源互斥要明確，例如本機面板手動、搖桿與視覺追蹤之間一次一個 writer；換來源先受控停止／handoff，清理舊序列。

## 共用完成條件

- 每種來源都通過同一筆 `PositionStreamIntent` API／mailbox，不新增平行 CAN 控制者或平行運動安全流程。
- 原始來源與濾波輸入、實際 F5 輸出、Encoder 回傳能以 monotonic timestamp 對齊。
- 最終 500 Hz+ 需由實收命令及 Encoder 資料證明，不以 UI slider 或設定欄位宣稱達成。
- Phase 2/3 資料持久化只保留研究／故障分析必要的 session；相機即時預覽不啟用錄影。

## Revision note

2026-10-03：釐清單軸 `MotionIntent` 與雙軸 position stream 的差異，並固定目前的發布邊界：新 stream 先接入受支援的 legacy CAN owner；split source contract 不代表 split 可部署或已在實機運行。
