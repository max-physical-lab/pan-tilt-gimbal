# Phase 2 位置串流與 Phase 3 輸入來源

## 狀態摘要與階段依賴（source audit 2026-10-05）

本計畫最後一次詳細記錄的 Lyra readback 是 source `f2d4345`；TODO/06 後來另記錄較晚的 control-runtime `e8521ca`／panel `3fb1fb9` 閒置 readback。兩者都不是本次的 live check，也沒有做 Phase 1 運動驗收。Phase 1 production study 已有 rate-only 與 rate-qualified `T_ref` search stage，但實機 qualification 尚未完成。Phase 2 的 intent/mailbox/filter/coordinator 與 F5 mapping 離線基礎已存在；production use case、唯一 CAN owner-bound F5 sink、expiry/safety/handoff 行為及端到端驗收仍未完成。獨立的離線 contract/domain 工作可先進行；production sink 接線及串流實機測試仍以 Phase 1 硬體 qualification 通過為前置。Phase 3 vision/mobile/joystick adapters 依賴驗收完成的 Phase 2 stream contract 與 sink，尚未開始。

2026-10-05 離線 source milestone：新增 `position_stream_f5_mapping.py`，將 fresh ACTIVE filtered decision 與明確的雙軸 reference/profile snapshots 映射為 F5 座標。此純 collaborator 在雙軸都通過 reference identity/epoch、已配置 soft limits、目標限制與 F5 可表示性後才回傳結果；拒絕時不裁切、不回傳部分軸，並原樣保留 degraded quality metadata。Release classifier 將它歸為 unsupported `experiment-evidence`，且不屬於 runtime closure。此 milestone 沒有 production consumer、唯一 CAN owner sink、安全/handoff/expiry integration、實機測試或 Phase 3 adapter；Phase 2 production gate 仍未完成。

本文較早的 `c26fd35`、`d252fbb` 段落是當時 readback 的歷史快照；其中 Phase 1 study「尚無 production composition」等舊判斷已由後續部署取代。它們仍可作為各自時間點的證據，不應用來描述目前程式或部署狀態。

依賴方向、模組責任與 review gate 遵守 [05 — 軟體架構與檔案責任](05-software-architecture-and-file-scope.md)。

## 位置

Phase 2 production sink 與實機串流驗收排在 Phase 1 硬體資格驗收之後；不依賴硬體的 domain contract、解析／filter 離線測試和 source-neutral design 可先進行。Phase 1 由 Pi 規劃姿態路徑；Phase 2 刻意繞過該路徑規劃器，直接提供濾波後的連續位置 setpoint 給內部 F5／馬達位置控制路徑。Phase 3 才替同一個串流介面增加物件追蹤及手機／搖桿等目標供應來源，並須等 Phase 2 共用 contract 與 sink 驗收完成。

不可把 Phase 2 的 direct streaming 和 Phase 1 的靜態姿態目標混成一種控制模式；面板要能清楚顯示目前的控制來源及接手權。

### Source 與發布邊界（2026-10-04 source snapshot）

- 已有離線 domain primitives：`PositionStreamIntent`、latest-wins mailbox、input filter 與 `PositionStreamCoordinator`，分別位於 `src/gimbalctl/position_stream_{intent,mailbox,filter,coordinator}.py`，有獨立離線測試。它們只處理意圖、濾波、期限和來源 lease；coordinator 明確回傳決策，不送馬達命令。
- Phase 2 production path 仍未實作：`tools/` 的 API/core/facade 中沒有這些 primitives 的 import 或 consumer，沒有 position-stream HTTP/RPC operation，也沒有把 filtered sample 轉成 F5 絕對座標並交給現有唯一 CAN owner 的 sink。Release 清單收錄 source 檔案只證明 artifact 閉包，不代表有可呼叫路徑或硬體控制已接線。
- Phase 3 的視覺追蹤、手機及搖桿 adapters 均不存在；目前沒有對應來源 parser、timestamp/heartbeat adapter 或輸入裝置到共同 stream contract 的 production integration。
- 現有 `src/gimbalctl/motion.py` 的 `MotionIntent`／`IntentMailbox` 是規劃器使用的單軸運動意圖模型，不能視為本計畫的雙軸 `PositionStreamIntent`。新的 position-stream primitives 也尚未被接成目前 F5 API 的入口。
- 現有面板姿態路徑和 `retarget_latest` 仍經位置規劃器產生路徑；它們是 Phase 1 姿態控制，不是繞過規劃器的 F5 position stream。
- Phase 1 operator `T_ref` path 在 legacy monolith 和 panel client 有 source-level contract；split core/facade/RPC 尚缺該操作。Phase 1 study policy/coordinator/application 有離線 source/test slices，但目前沒有 production API/tool composition caller 將其接成可執行的研究 workflow。依 release policy，可發布的 control-runtime target 仍是持有唯一 CAN owner 的 legacy monolith；split API/Core 的 source 和 release artifact 註冊不等於 split deployment 受支援或 Lyra 正在運行它。
- 本節是 repository source/release-policy 證據，不是 Lyra process/version 或實機串流測試讀回。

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

2026-10-04：更新 source audit。雙軸 stream 的 domain primitives 已存在且可離線測試，但沒有 production consumer、API operation、F5 sink 或 Phase 3 adapters；Phase 1 study application 也尚未接入 production composition。這些計畫仍未完成。

## Historical source status (`e060a4a`, 2026-10-05)

本節更新並取代上方 2026-10-04 source audit 中「Phase 1 study application 尚未接入 production composition」的判斷；舊紀錄保留為當日快照。檢查範圍是 repository source、caller、路由、release contract 和 artifact closure，不是 Lyra 的部署或實機狀態。

- Phase 1 rate qualification 已由受支援的 monolithic API 組裝：`ApiState` 建立 `Phase1StudyService(Phase1StudyApiAdapter(self))`，`/api/experiment/phase1-rate-study` 提供 start/cancel、status、archive 和 artifact 讀取。這條 API 明確以 `StudyStage.RATE_QUALIFICATION_ONLY` 建立 `Phase1StudyApplication`，candidate port 為 `None`。因此它是 rate-only production caller；它不會執行有界 `T_ref` search。
- 另一個 `/api/experiment/phase1-candidate` 仍是獨立的單軸、單目標 canary，可指定 `t_ref_seconds` 與位置更新率。它不是雙軸研究工作流，也不取代 rate qualification 後的 `T_ref` search。現有 rate-only session 已有自己的 trial acceptance、cleanup 和 append-only archive；缺口是把已選更新率下的 bounded `T_ref` candidate search、重複性判定和其證據接入同一個 production session/archive。`phase1_study_tref_search.py` 的 source/test 存在不等於此 production stage 已接通。
- `position_stream_*` 仍是 source/test domain primitives。Production API/core 沒有 import 或 consume 它們；沒有 filtered setpoint 的 F5 sink、共用安全仲裁或 source lease operation。Phase 2 需先實作並測試一個由現有 CAN owner 執行的 production use case/sink，再加入 Phase 3 vision、phone、joystick adapters。artifact 清單收錄仍不算 sink 或 caller。
- T_ref 與 direct stream 是不同 gate：保留既有姿態路徑的規劃與 `T_ref` 合約；先讓 rate-study API 明確選用 combined rate-and-`T_ref` stage、接上 bounded search/candidate port，並驗證 multi-candidate archive/replay。現行 start payload 僅收路徑與 torque-release canary acknowledgement，service 固定設定 rate-only stage。Phase 2 僅在完整 Phase 1 workflow 驗收後開始；Phase 3 adapters 再依共同 position-stream contract 接入。
- 正式 control-runtime release 仍只支援 legacy monolith。Source composition 或 artifact closure 不證明該版本已部署，也不證明 Lyra 有任何特定 runtime、Encoder 品質或硬體行為；此狀態更新不包含 release receipt 或硬體測試。

## Historical source and Lyra readback (`d252fbb`, 2026-10-05)

此節取代上方 `e060a4a` 快照中「Phase 1 study 尚無 production composition」的舊判斷；Phase 2/3 的未完成項目仍有效。control runtime 已由正式 release 部署至 Lyra，release ID 前綴 `3d5dff4b…`。fresh verify/status 回報 API commit `d252fbb`、86/86 artifacts match、health `ok`、GPIO17 `LOW`，且 CAN/motor commands 均為 `false`。這些結果確認當次部署與安全狀態，不表示馬達已移動或更新率已通過實測。

- Phase 1 study service 現支援 optional stage；未帶 stage 的舊 request 仍執行 rate-only。`rate_and_t_ref_search` 會在同一個 reservation、pinned `CanOwnerBinding`、study session 和 append-only archive 中先做 rate qualification，再執行有界 `T_ref` search。candidate port 不另建 CAN owner 或獨立研究 session。此完整 production wiring 已部署，但沒有實機 movement、rate qualification 或 `T_ref` search 結果。
- Phase 2 仍只有離線 intent/mailbox/filter/coordinator primitives：production API/core 尚無 stream use case，也沒有把 filtered setpoint 經唯一 CAN owner 寫入 F5 的 sink。必須先完成並驗證 owner-bound sink、期限／失效停止、共用安全仲裁與輸入對齊，才開始升頻實驗。
- Phase 3 的 vision、手機及搖桿 adapters 仍未實作；它們必須只供應共同的 `PositionStreamIntent`，不能直接控制 CAN。
- Phase 1 optional stage 的部署不會把此計畫標為完成，也不改變 Phase 2/3 須等 Phase 1 硬體 qualification 的順序。split API/core/RPC 仍不是受支援的 deploy target。

2026-10-05：以 main `d252fbb` 與 Lyra fresh verify/status 更新 Phase 1 source、release 及硬體驗收邊界；Phase 2 sink、Phase 3 adapters 和實機 qualification 維持未完成。此為歷史 snapshot，後由 c26fd35 readback 更新。

## Historical source and Lyra readback (`c26fd35`, 2026-10-05)

The supported control runtime is deployed from source/API commit `c26fd35`, release ID `29e78ebd669cc2b70c175935dad2e6ceeabdf61106068e4c4598c966f044db17`. Fresh verify/status reports 87/87 artifacts matching, health `ok`, API active, panel active/restored, GPIO17 `LOW`, experiment idle, and no CAN/motor commands. The exact UTC readback time was not included with the handoff. This is deployment/runtime status, not stream or motion acceptance.

- Phase 1 still has the deployed optional `rate_and_t_ref_search` stage; omitting `stage` keeps the rate-only behavior. No motion, polling/auto-return rate capture, Phase 1 qualification, or `T_ref` result was produced in this latest status update.
- TODO/01's typed auto-return preflight refusal evidence v2 is included in the deployed release. Its failure/capture path was not triggered during this readback. This does not add a Phase 2 consumer or an F5 stream sink.
- Phase 2 still has only offline intent/mailbox/filter/coordinator primitives. There is no production stream use case or filtered-setpoint F5 sink, and Phase 3 vision/mobile/joystick adapters remain unimplemented. This plan remains open and gated on Phase 1 hardware qualification.

2026-10-05: At that time, replaced the d252fbb block with the then-later c26fd35 readback and retained d252fbb as historical evidence. Later Phase 1 workflow wiring and the `f2d4345` Lyra readback superseded that snapshot; TODO/06 records a still later idle readback. All are dated historical evidence, not current status. None evidences a Phase 2 production sink or Phase 3 adapter.
