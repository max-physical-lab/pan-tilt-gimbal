# 五個運動控制大型模組：依賴盤點與重構計畫

> **任務歸屬：**本文件是較廣的架構盤點與 Gate 歷史，不是 Phase 0／1 任務清單。Phase 1 硬體方法只以 [TODO/02](02-tref-motion-planning-and-phase1.md) 為準；舊 speed-ladder／duration-study 動作程式的唯一執行計畫是 [P1-SW](DONE/07-phase1-legacy-study-retirement.md)。本文件 Gate 2、3、5 的一般 runtime/API 模組化可另行排程，不是 Phase 0／1 硬體測試的前置條件。以下標記為歷史的 Gate 內容保留設計理由與證據，不另形成重複 TODO。

## 目的與判斷基準

本計畫針對五個檔案做責任拆分與過時流程收斂：

- `src/gimbalctl/motion.py`
- `src/gimbalctl/motion_runtime.py`
- `src/gimbalctl/motion_speed_ladder_runtime.py`
- `src/gimbalctl/motion_duration_study_runtime.py`
- `tools/gimbal_control_api.py`

目標是讓每個實作模組只有清楚、穩定的主要責任，避免 god file 與跨層耦合。行數只是找出責任混雜的診斷訊號，不是完成門檻：許多單一用途模組落在 200–300 行會更容易理解與修改；行數較多時要檢查是否有不同變更理由可獨立擁有。不得為達數字把一個狀態機原樣搬成數個檔案、用互相回呼掩飾緊耦合，或新增另一個萬用 runtime。

本文件是依目前 repository 原始碼、呼叫者、路由、服務啟動檔、發布清單與測試檔盤點所得。它不證明 Lyra 目前安裝或運行的程式版本；任何實機／部署結論都要由新鮮讀回另行確認。

運動實驗政策以 [`TODO/02-tref-motion-planning-and-phase1.md`](02-tref-motion-planning-and-phase1.md) 為準：固定規劃曲線與路徑，先量位置更新率，再固定更新率逐步縮短 `T_ref`，找最快可重現且到位停穩的尺度。本文件不得重訂速度 cap 階梯，也不得要求送出被 planner/runtime 判定不安全或不可行的候選；此類候選必須在送命令前拒絕，記為未執行／不可行。

## 深度盤點：五檔各自在做什麼

### 1. `motion.py`：相容匯出 shim，planner 已拆至 domain modules

`motion.py` 目前只有 20 行，是純相容匯出層，不含 planner 演算法。型別在 `motion_types.py`；曲線、單軸與雙軸 planner 分別在 `motion_profiles.py`、`axis_planner.py`、`coordinated_planner.py`。Production callers 已遷移；此檔仍保留作為 public/legacy import compatibility shim，而非重構演算法本體。

Gate 1 已完成 production caller 遷移：`motion_runtime.py` 和 `motion_duration_study_runtime.py` 直接匯入各自的 planner owner modules，production code 不再匯入 shim。測試仍從相容匯出匯入的有 `test_motion_api.py`、`test_axis_position_state.py`、`test_coordinated_retarget.py`。`operator_motion_path.py`、`axis_position_state.py`、`coordinated_retarget.py`、`coordinated_path_planning.py` 和 `position_controller.py` 也不使用 shim。`pointing_geometry.py` 依 planner 的正規化曲線取樣計算球面路徑長度。`motion.py` 繼續保留為相容匯出；本 Gate 不要求刪除它。

建議維持目前按責任拆分的 domain modules，逐批將 caller 改為直接匯入正確模組；不要把每個 dataclass 各自拆檔，也不要再把算法合回 shim。

### 2. `motion_runtime.py`：一個狀態管理器兼任控制器、回授與儀表板

主要類別 `PlannedMotionRuntime` 同時承擔：

- 讀取環境設定、軸比例／單位轉換、F5 速度欄位量化、signed 24-bit 座標與軟限位檢查。
- 擷取 0x31 encoder 參考點、管理參考生命週期、接受目標與 waypoint、平滑停止／解除參考。
- 每 tick 推進單軸或雙軸 planner，產生位置 setpoint；提供 hold、代次有效性檢查與 sent 記錄。
- 接收 Encoder／驅動器速度回讀，計算 tracking、settle、endpoint correction，處理回讀失敗。
- 保存 command／speed／encoder traces，統計忙碌 tick、deadline miss、寫入錯誤與 snapshot。

呼叫者包括 API 狀態層、兩個研究 runner、`operator_motion_path.py` 的狹窄 runtime protocol；API 的控制迴圈直接消費 `step()`，再送 F5、讀回資料並回呼 `mark_sent`／`update_feedback`。這表示「回讀／CAN 排程」不能只從 runtime 拆出去就算完成：其現有節奏和回呼次序跨越 runtime 與 API 控制迴圈。

目前已有 `position_coordinates.py`（軸比例、平台角度與 F5 座標轉換、F5 可表示性）、`axis_position_state.py`、`position_controller.py`、`position_feedback.py` 和 `motion_trace.py`。`position_coordinates.py` 只負責協定座標換算與可表示範圍，不代表已量測機械淨空，也不取代 runtime/axis state 的軟限位 admission。尚未抽出的座標／限位子責任可留在現有 runtime，待 caller、測試與 ownership 證明需要獨立模組時再評估；不預設要新增同名檔。`PlannedMotionRuntime` 目前仍負責跨狀態協調與既有 API contract，後續重構以窄 Protocol 漸進收斂。CAN 寫入與讀取排程由唯一 control owner 負責，不放入純 planner。

不能拆散或改義的安全契約：0x31 是參考擷取，不發 home/zero；新目標不得繞過參考與軟限位；F5 signed 24-bit 邊界先檢查；停止、回授逾時、setpoint 代次失效和 endpoint correction 有明確終態；`release_reference` 的可解除條件需保持一致。

### 3. `motion_speed_ladder_runtime.py`：多個研究子系統集中在一個 runner

這不是單一 4,750 行演算法。可辨認出：cap 命令比例與 encoder 量化邊界、輸入驗證、可重用資格／resume 前綴、session 和 artifact API、超長 `_run_session`、preflight/canary 與 interlock、馬達 torque relax/restore、隨機目標與路徑順序、group runner、settle/readback/速度限制、指標與 gate、取消清理、JSONL 和 manifest 封存。

runner 透過大量 callback 注入硬體動作，沒有自行開 CAN，這是值得保留的界線；但 callback 名稱／參數以寬泛 dict 和位置參數串起，API 又負責提供許多具體硬體適配器。它還直接依賴 `motion_runtime.py` 的控制常數，以及 `gimbal_sweep_runtime.py` 的私有封存函式；研究政策、硬體用例、證據讀寫因此跨模組黏合。

此流程屬「速度 cap 階梯」研究政策，和目前 Phase 1 的固定路徑、更新率先驗證、再縮短 `T_ref` 的問題不同。現有 `gimbal_control_api.py` 有 speed-ladder start/status/manifest/artifact 路由、API 測試和 fetch 工具；但目前 split API facade、control RPC allowlist、面板操作路徑並未提供該研究操作入口。故它是 repo 內可呼叫的舊／旁路實作，不可據其存在推論現行面板可操作或 Lyra 已部署。

對「為何接近 4,750 行」的具體拆解：類別不是單一速度迴圈，而是串起啟動／續跑資格、preflight/canary、軟限位和速度 cap 螢幕、隨機目標／路徑、逐組控制與等待、讀回品質閘、指標／判定、取消／安全收尾、檔案封存。`_run_session` 約 1,332–1,933 行本身就是協調器，前後又有多組硬體政策與資料政策；大量程式是可辨識的功能，但被塞在單一研究政策物件，不等於都該保留。它也會啟停 IMU capture 並封存 `imu.jsonl`，與目前 Phase 1 不以 IMU 驗收的目標不符。

退役時必須明確搬走或重用兩項安全語意，而非連舊研究策略一起照搬：`close()` 會取消執行中工作；停止未獲確認時 `_control_owner_retained` 會阻止重新啟動研究；釋放 torque/disable 前會要求近零速度讀回，必要時重試。若舊 runner 在新 coordinator 上線後仍能被呼叫，安全收尾必須由共用 position/motor service 保證，不能只靠刪除 runner 測試或把 callback 改名。

計畫決策：不把整個 runner 原樣拆成一套新的模組樹。先將 cap-ladder public API 標成 legacy；在遷移清單確認後，移除 start/cancel/status 路由及相應硬體 runner。保留任何仍被報告／匯出工具使用的 archive schema reader，直到資料去向與相容需求確認；保留的 archive parser 應與硬體 runner 分離。僅當 `T_ref` workflow 明確需要且能由測試證明時，才抽通用安全／封存能力。不得將歷史專用的 cap gate、resume policy 或隨機路徑塞入新 `T_ref` runner。

### 4. `motion_duration_study_runtime.py`：有用的流程能力與過期研究政策混在一起

它負責路徑／候選更新率／時間參數驗證、session 建立與重用 rate qualification、啟動 worker thread、取消與 close、擷取參考、控制 CAN enable/速度限制、執行 group、等待 Encoder 到位、取 command/speed/encoder traces、判定結果、清理與 manifest/checksum。建構子要求十多個 callback，表示 runner 並不持有硬體，但對 API 適配層和資料格式仍高度耦合。

它自己實作 session lifecycle、JSON/JSONL、UTC/monotonic 錨點和 manifest；同時借用 `gimbal_sweep_runtime.py` 的寫檔／時間函式，以及 `motion_runtime.py` 的常數。`motion_speed_ladder_runtime.py` 又各自實作相近的 lifecycle、group、trace 和封存，因此兩者是重複工作流而非真正共用的 experiment framework。

更關鍵的是其政策仍以 `duration_start_seconds` 和 duration candidates 作為直接研究變因；operator `T_ref` path 是另一條 API 方法，使用 `operator_motion_path.py` + `pointing_geometry.py` 將路徑長度換成 requested duration。兩者並非同一介面，不能把舊 duration study 換名就宣稱已實作 `T_ref` 研究。

計畫決策：此 runtime 的專用候選時間搜尋流程退役；抽取並保留的只有新 Phase 1 確實需要的、定義清楚的服務（session metadata/event journal、append-only samples、UTC/monotonic 時間對照、manifest/checksum、取消生命週期、共用 endpoint／timing 判定）。這些服務不應依賴舊 runner，也不應變成通用巨型 runner。以固定 path + `T_ref` + 固定更新率為輸入重新實作薄的 Phase 1 coordinator，讓幾何／尺度計算留在純函式，硬體控制呼叫明確的 position port。

不應把舊 runtime 裡表面上「通用」的流程全部抽成 framework：它同樣有 session 啟動／取消、封存、軸準備與解除保持、終點追蹤判定。先逐項確認哪些服務有第二個真實呼叫者和穩定語意，再抽取。舊資料格式由 `motion_study_archive.py` 讀取；歷史 manifest 沒有操作者輸入的 `t_ref_seconds`。報表可算 `planned_duration × π / path_length` 作為 `derived_scale_equivalent` 並加警語；不可把推算值回寫成舊 session 的使用者設定。

### 5. `gimbal_control_api.py`：名字像 API，實際仍是控制核心的大部分

早期靜態快照約 5,110 行；基底 `cbee193` 的 source count 為 6,374 行，含 `ApiState`（始於第 470 行）、CameraStatusCache／相機控制、HTTP `Handler`（始於第 5,643 行）與 `main()`。`ApiState` 管理 CAN bus session、status/health、電源觀察、研究 callback adapters、速度 lease、位置 API、T_ref API、F5 運動迴圈、Encoder/速度輪詢、事件持久化、安全停止、motor/fan/power。Handler 還處理 JSON/HTTP、狀態查詢、trace/artifact 傳輸與命令驗證。這些責任有些已在 facade/core 分離，有些仍只存在舊單體路徑。

repository 同時有兩套不能混為一談的架構：split core/API 的 source files 和 systemd unit 已存在；但 `docs/gimbal-release.md` 明確說 split 架構目前 **不受 apply/deploy 支援**，受支援的 control runtime 發布仍更新舊 `pan-tilt-gimbal-api.service` monolith。Lyra 實際跑哪一套仍須讀取 runtime，不能由 unit 檔或 source 推定。

無論 split unit 是否已安裝，split core 目前都 `import gimbal_control_api as api`，用 `api.ApiState(...)` 建立控制狀態；control core artifact identity 也把此檔列入。split HTTP facade 又匯入同一個 module，使用 `api.set_camera_power`、例外與常數。systemd split core unit 的 `ExecStartPre` 也要求該檔存在。故這不是可直接刪掉的 dead file：真正拆分需先將 `ApiState` 的 CAN／控制職責移入核心服務，並把 facade 依賴的 camera、錯誤和常數介面獨立出來，最後才移除舊 Handler 或令它成為薄啟動器。

面板的姿態操作確實存在：`web/gimbal_pose_controls.mjs` 送出 reference/release 和 `POST /api/motion/position/path`，payload 包含雙軸 waypoint、`t_ref_seconds` 和 `update_rate_hz`；`web/gimbal_panel.html` 定期讀取 `/api/motion/position/path/status`。面板按 server capability `t_ref_path_scaling === true` gate。monolithic `Handler` 有這些 `T_ref` 路由；split facade/core/RPC source 也已實作 operator path 的 start、retarget、cancel 和 status dispatch。相關 tests 覆蓋單體與 split contracts。這只證明 repository source 有此路徑，不代表 split 已獲准發布或 Lyra 正在執行它。

速度階梯和 duration study 的舊操作頁面已不在面板；`test_panel_information_architecture.py` 明確要求不得出現這些研究控制。但 monolithic `Handler` 還保留 start/cancel/status/manifest/artifact；`gimbal_motion_speed_ladder_fetch.py` 仍依賴 speed-ladder manifest/artifact HTTP route 下載資料。duration archive 則由獨立 `motion_study_archive.py` 校驗舊 schema 並重算報表。因此「面板不顯示」不等於「程式沒有人用」；先移除硬體執行 API，再按讀取工具與 archive schema 決定 reader 的保留期限。

精確落差是：monolith 與 split source 都有 operator 姿態 `T_ref` path contract；目前正式 control-runtime release 仍只支援 legacy monolith，split apply/deploy 不受支援。重構計畫需保住目前 contract，並把 split owner handoff、rollback、runtime identity 與發布支援列為獨立 release gate；不可因 source 已實作就宣稱 Lyra 可透過 split 操作。

### 發布與相依圖上的約束

- 執行期必須只有一個 CAN owner；目前受支援 owner 是 legacy monolith。`gimbal_control_core.py` 是另一套 split source，不因名稱或 systemd unit 存在就成為本次重構目標或正式 owner。split 架構必須先補齊安全 owner handoff 才可列入部署。
- runtime artifact 路徑重複列於 `gimbal_control_api.py:CONTROL_RUNTIME_ARTIFACT_PATHS`、`tools/gimbal_control_runtime_deploy.py:ARTIFACT_PATHS` 及其內嵌遠端 `ARTIFACTS`、`tools/gimbal_release.py:CONTROL_RUNTIME_ARTIFACTS` 與 `CONTROL_RUNTIME_PATHS`、`tools/gimbal_runtime_status.py`。`gimbal_control_runtime_deploy.py` 有 pinned adapter digest；變更它也要同步更新 release digest 與 hash 測試。新模組需同步更新完整相依閉包、component 分類、manifest/hash 驗證和 release tests。
- `tools/gimbal_release.py` 把 control runtime 與 panel 分屬不同 release component；`web/gimbal_pose_controls.mjs` 是 panel artifact。移動 pose client 或改 API schema 時，panel manifest/hash 也要同步，不能只發布 control runtime。
- `docs/gimbal-release.md` 明確限定 control runtime adapter 只更新 legacy monolithic API；split API/Core 尚不可透過 apply 發布。不可把「unit 存在、測試通過」等同「已支援安全發布」。
- 有直接測試覆蓋：`test_motion.py`、`test_motion_runtime.py`、`test_pointing_geometry.py`、`test_motion_api.py`、`test_motion_speed_ladder_runtime.py`、`test_motion_duration_study_runtime.py`、`test_motion_duration_study_report.py`、`test_motion_speed_ladder_handoff.py`、`test_motion_speed_ladder_emergency_stop.py`、`test_control_core.py`、`test_control_api_facade.py`、`test_control_service_split.py`、`test_gimbal_release.py`、`test_motion_speed_ladder_fetch.py`。測試數量不代表功能目前可由正式 facade 使用；需把「核心行為」「legacy Handler」「公開 facade/RPC」分層標記。

### 位置 runtime 與 Encoder/CAN 的實際邊界

`motion_runtime.py` 本身不開 bus，但它的回授方法由 `gimbal_control_api.py::_motion_control_loop` 驅動。現在 position loop 先推 `step()` 並送 F5；路徑運動期間會避免同步 feedback 讀取卡住命令 tick；到終點等待階段才執行 0x31 Encoder 和 0x32 speed 讀回。另有較低頻的 speed readback；運動期間 API loop 也會從唯一 owner 的 `EncoderFeedback.samples(...)` 讀取 per-axis EncoderFeedback sample ring 中已收到的 sequenced raw 0x35 Encoder telemetry，與每 tick 的位置 trace 一起記錄。故 runtime 的 `update_feedback`、`record_motion_encoder_readback` 和 trace sequence 目前依賴 API loop 的時序與資料來源，抽出後要定義 typed `PositionFeedbackSample`，不能讓回授物件反向呼叫 bus。raw 0x35 telemetry 沒有與 0x31 reference 對齊，不能當位置／settle feedback。

`can_rx_dispatcher.py` 和 `encoder_feedback.py` 提供 polling／auto-return 與 latest-sample 年齡統計；commit `e45c69b`／`d6c9732` 已由既有 monolithic `ApiState.bus_session()` 的唯一 CAN owner 接入，並將 sequenced raw 0x35 樣本寫入 motion encoder telemetry trace，記錄 CAN receive time、程式觀察時間和 sample age。這些 raw 0x35 samples 與 0x31 零點座標沒有已知對齊關係，只能作 telemetry／角速度觀察，不作位置誤差、planner feedback 或 endpoint/settle 證據；0x31 仍負責位置修正與停穩確認。運動期間的 polling／auto-return rate、freshness、漏讀與 TX 時序驗收由 P1-HW（TODO/02）統籌。重構不得新增第二個 RX/Encoder owner，也不得把 raw telemetry 誤升格為閉迴路位置回授。

## 目標模組與依賴方向

```text
HTTP facade / typed RPC
          ↓
Application services (motor, position, Phase 1 study)
          ↓
Pure domain (motion profiles, planners, T_ref geometry)
          ↓ typed ports
Control core adapters (single CAN owner, encoder cache, motor power)
          ↓
Append-only study storage / manifest / offline report
```

- 純規劃和路徑尺度不能依賴 HTTP、CAN、env vars、研究 session 或檔案系統。
- HTTP facade 只處理 schema、狀態碼、RPC 轉送和檔案讀取授權；不持有 CAN、不實作運動迴圈。
- 現行重構先由受支援 legacy monolith 繼續建立唯一 CAN owner、position service 與 feedback source；未完成獨立 handoff/release 工作前，不切換到 split core。運動 tick 不等待 HTTP、磁碟 flush 或第二套 polling worker。
- Phase 1 coordinator 只編排研究步驟；研究結果由 archive/report 層保存與解讀；面板與 runner 呼叫相同應用服務。
- 優先用明確 request/sample/result dataclass 或 Protocol；取代跨層無型別 `dict[str, Any]` 和十多個彼此獨立的 callback。

責任切片盤點。標為「現有」的是 main 已有的 source；「未來選項」只是責任邊界候選，不代表檔案已存在或本計畫要求照檔名新增。新檔必須由實際 caller、狀態 owner 和獨立測試邊界證明有需要。

| 現況／候選責任 | 單一責任 | 規模參考（非行數驗收） | 狀態與依賴邊界 |
|---|---|---|---|
| `motion_types.py` | 軸限制、運動意圖與共用純資料型別 | 小型資料契約；按穩定性與 cohesive ownership 維護 | 現有 domain module；多個 caller 仍經 `motion.py` 相容匯出 |
| `motion_profiles.py` | S 曲線段與基本曲線數學 | 以可獨立驗證的曲線責任為界 | 現有 domain module |
| `axis_planner.py` | 單軸 rest-to-rest/replan 狀態計算 | 以單一規劃責任為界 | 現有 domain module |
| `coordinated_planner.py` | 雙軸共同時間軸和 waypoint 曲線 | 以單一規劃責任為界 | 現有 domain module；`T_ref` 幾何依賴 normalized curve sampling |
| `position_coordinates.py` | 軸比例、平台角度／F5 座標轉換與 F5 可表示性 | 純轉換責任可獨立測試 | 現有 module；它不是機械安全限位。獨立軟限位責任若日後需要抽離，檔名與範圍屆時再決定 |
| `axis_position_state.py` | 單軸位置/reference 狀態轉移 | 依完整單軸狀態生命週期與測試邊界判斷 | 現有 module |
| `position_controller.py` | 雙軸協調、setpoint 與目標生命週期 | 依生命週期責任與 state owner 判斷 | 現有 module；Gate 2 caller/Protocol 收斂仍未完成 |
| `position_feedback.py` | feedback、settle、endpoint correction 計算 | 依計算與狀態 ownership 決定 | 現有 module；不持有 CAN transport |
| `motion_trace.py` | 有界 trace、時序分布與查詢 | 依 trace ownership 拆分；行數僅供審視 | 現有 module；API/runtime 整合仍是獨立邊界 |
| `motor_service.py` / `position_service.py` | 速度 lease／安全命令與姿態用例 | 只有存在獨立 caller、owner 和測試邊界才抽 | 未來選項；目前由受支援 monolith 的 `ApiState` 協調，不能先建立通用服務殼層 |
| `bus_session.py` | 單一 CAN serial session adapter | 聚焦 transport/session，不含 motor policy | 未來選項；目前唯一 owner 與 session 在 `tools/gimbal_control_api.py` 的 `ApiState.bus_session()`，不得新增第二 owner |
| Encoder sample port | position controller 消費具時間戳的 Encoder sample 契約 | 小型、來源中立 Protocol／資料型別 | 尚無單一 encoder-specific port module；可沿用 `operator_motion_path.py` 與 `phase1_study_session_ports.py` 的現有 Protocol 作依據。polling/auto-return 由唯一 monolith owner 接線；實機 rate/freshness 驗收歸 P1-HW（TODO/02） |
| `api/routes_*.py` / `api/schemas.py` | 分領域 HTTP 路由與輸入驗證 | 按領域切分，避免單一大路由檔 | 未來選項；目前 split source 在 `tools/gimbal_control_api_facade.py` 和 `tools/gimbal_control_core.py`，但 split deploy unsupported |
| `phase1_study_coordinator.py` | 固定 path、rate、`T_ref` 的實驗順序 | 只協調 use cases；storage／acceptance 留給專責元件 | 現有 `src/gimbalctl/phase1_study_coordinator.py` 是離線 domain source，尚未連到 production study caller |
| Phase 1 archive/capture modules | append-only 原始樣本、manifest、checksum 與 capture lifecycle | 按資料生命週期分責，archive writer 不呼叫 CAN | 現有 `phase1_study_archive.py`、`phase1_study_capture_session.py`、`phase1_study_encoder_capture.py` 等 collaborator；不要再造虛構的 `research/archive.py`／`research/samples.py` package |
| `tools/gimbal_phase1_study.py` | 無 UI 的 HTTP client CLI：start/status/cancel/download；不直接匯入 CAN owner | 薄 client，不含研究策略 | 未來選項；main 尚無此 CLI 或 Phase 1 HTTP session endpoint |
| `tools/gimbal_control_app.py` | composition root 建構唯一 CAN owner 與應用服務，不實作策略 | composition root 只負責 wiring | 未來選項；main 尚無此檔，現由受支援 `tools/gimbal_control_api.py` entrypoint/`ApiState` 組合 |
| `tools/gimbal_control_api.py` | 目前 monolithic HTTP/control runtime；未來可逐步成為薄相容入口 | 依責任拆分而非行數承諾 | 現有且仍是受支援 control-runtime release target；不是目前的薄啟動器 |
| `tools/gimbal_control_core.py` | split-source control entrypoint | 不列入本次行數承諾 | 現有 source；split apply/deploy 不受支援，本計畫不切換 CAN owner |

這不是要求一次建立所有檔案。只在某責任真正被抽離時建立對應模組，避免空泛的架構殼層。

## 分階段執行計畫

### Gate 0：凍結範圍與行為契約

1. 以 `rg`／AST 列出 public imports、API method、HTTP route、RPC operation、面板 call、systemd entry、release artifact 和測試對應表；更新本文件中的 verified inventory。
2. 把入口標記為 `release-supported legacy monolith`、`split-source but deploy-unsupported`、`offline reader` 或 `unused candidate`。面板 source 送 `T_ref` path request 並輪詢 status；monolith 與 split source 都有 operator path start/retarget/cancel/status contract，但目前正式 control-runtime release 仍只支援 monolith。每次發布前仍 fresh-read Lyra runtime，不能只依 source 分類 live caller。
3. 記錄位置狀態轉移和安全 invariant：reference、ready/running/stopping/settling/fault、freshness、soft bounds、signed-24-bit、generation、stop/relax、CAN 唯一所有權。
4. 記錄現有 session/archive schema 與 report/fetch consumer。duration schema 有 `motion_study_archive.py` 純 reader；speed-ladder archive 有獨立 fetch 工具依賴 HTTP manifest/artifact endpoint。`experiments/` 是忽略的原始證據；程式重構不得碰刪除、搬移或覆寫資料。
5. 對 speed-ladder 和 duration-study 各做入口/consumer 判定。此階段將其視作待退役政策，不預設要保留硬體 runner；report reader 是否保留另行判定。
6. 對照文件契約：本文件是五模組拆分和舊研究 policy 退役細節；`TODO/02-tref-motion-planning-and-phase1.md` 是目前 Phase 1 方法主計畫，`docs/gimbal-motion-phase1-study.md` 中的 `/api/experiment/motion-duration-study`、`duration_start_seconds`、rate candidates 和舊 endpoint 門檻只作歷史相容參考，不是目前研究流程操作指示。新 coordinator 開始實作前，應按 TODO/02 的現行方法同步更新操作文件，避免把歷史 endpoint 當成已核准的新 workflow。
7. 本計畫沿用 TODO/02 的研究路徑範圍與獨立安全邊界：Pan 相對 fresh reference ±60°，Tilt 不另加任意角度窗；同時仍須通過 F5 signed-24-bit 可表示性、已配置的軟限位、planner/runtime admission、真實機械行程與線材淨空檢查。`T_ref` 候選若被任何現有安全或可行性檢查拒絕，必須不送命令，記為未執行／不可行；不得為了實驗繞過限制。signed-24-bit 僅是協定表示範圍，不代表機械安全已量測。
8. Phase 1 的 rate qualification 本身要同一 session 同時檢查運動中的 0x35 rate/freshness/gap、F5 時序及 0x31/0x32 位置讀回；接收品質不足時只能標 `insufficient_feedback`。這項整合驗收歸 TODO/02（P1-HW），不可再把 TODO/01 當作另一個先行、重複計分的硬體任務。Gate 2–5 的架構切片仍可離線獨立推進。

### Gate 1：完成純規劃的 caller 遷移，保留相容匯出

1. 型別、曲線基元、單軸 planner、雙軸 planner 已分別位於 `motion_types.py`、`motion_profiles.py`、`axis_planner.py`、`coordinated_planner.py`；production callers 已改用責任模組。
2. 保留 `motion.py` 舊 import path 相容匯出；production caller 遷移與相容性驗證已完成，是否移除 shim 是獨立決策，不屬於 Gate 1 完成條件。
3. `pointing_geometry.py` 使用 planner normalized sample 的精確導數與 knot boundaries；不要改成對 waypoint 直線距離近似實際曲線。
4. 將 `T_ref` 幾何／尺度輸入輸出做成無硬體副作用的純 domain API。

**Gate 1 acceptance — complete at main `7e44f4a`.** Both remaining production imports (`motion_runtime.py`, `motion_duration_study_runtime.py`) were migrated to the planner owner modules; production code has no import through the compatibility shim. The `motion.py` re-export remains available for compatibility, and legacy-path tests remain. Full `uv run pytest -q` passed (1,536 tests); Ruff and `git diff --check` passed. The `gimbal-control-runtime` release from source commit `7e44f4add4432c566a5dc417ce8e2ad653d30b33` passed verification, with matching artifact hashes and a fresh status readback at `2026-10-04T21:44:23Z` (release ID `63bbf4bdad4468e773d3130f7b8b1dba560c338941aa235809b020a3491e42ed`). Lyra reported API healthy/active, panel active/restored, GPIO17 physically LOW, both axes offline, experiment idle, no speed leases and no CAN/motor commands. No motor or Encoder experiment was performed. Evidence files are `/tmp/gimbal-gate1-release-receipt.json`, `/tmp/gimbal-gate1-verify.json` and `/tmp/gimbal-gate1-preflight.json`. Gate 2–5 and the overall TODO/06 plan remain open; nothing is moved to DONE.

### Gate 2：拆位置 runtime，重接一個控制協調器

1. 將座標量化／範圍、axis state、position orchestration、feedback/settle/correction、trace 分別抽離。
2. 保留 `PlannedMotionRuntime` 相容介面，並讓現有 `ApiState` 和研究測試逐步改依賴窄 Protocol。
3. 明確定義每 tick 的輸入輸出與回讀事件；CAN RX/Encoder cache 由唯一 core owner 提供，不讓 runtime 私自輪詢。
4. 將 status/statistics 格式視為 API contract：新增 versioned typed snapshot mapping，路由層負責 JSON 序列化，避免狀態字典成為跨層無文件內部 API。

#### Gate 2 進度：第五個責任切片

- Commit `19d2501` 將純位置回授計算抽至 `position_feedback.py`，已 rebase/fast-forward 整合至 `main`。
- 該切片的測試通過，獨立 review 通過；本紀錄只確認程式碼整合，不代表實機驗證或部署。
- Gate 2 尚未完成；後續需收斂 caller/窄 Protocol、移除暫時的 runtime path-state proxy，並維持既有安全行為。

#### Gate 2 進度：第六個責任切片

- Commit `71228b2` (`Add typed motion snapshot contract`) 將既有 motion status/statistics mapping 定義成內部 versioned `TypedDict` 契約，已 rebase/fast-forward 整合至 `main`。
- 該切片的目標測試通過，獨立 review 通過；型別版本只供內部 Python 契約使用，既有 JSON 回應結構不變。
- 目前只確認程式碼整合，尚未部署或做實機驗證；Gate 2 仍未完成，後續需收斂 caller/窄 Protocol、移除暫時的 runtime path-state proxy，並維持既有安全行為。

#### Gate 2 進度：第七個責任切片

- Commit `37c963c` (`Refactor position command metrics`) 將 per-axis F5 command counters、reset/events 和衍生 metrics 移入 `PositionCommandMetrics`，由 `PlannedMotionRuntime` 委託。鎖、axis gates、時間戳、generation、CAN 流程及 trace 寫入仍由 runtime 負責。
- Runtime/trace focused tests 62 項及 release-closure 定向測試 3 項通過；獨立 review 未發現 P1/P2。這只抽出 metrics 責任，沒有完成 runtime 協調器拆分。

#### Gate 2 進度：第八個責任切片

- Commit `af056d0` (`Extract per-axis planned position state`) 新增 `axis_position_state.py`，將單軸 reference、target、planner advance、settling/correction、stop/release/fault/deactivate/generation 狀態抽成明確 state object。`PlannedMotionRuntime` 仍擁有輸入驗證與 runtime lock，並負責雙軸 path coordination、共同 settle barrier、API/CAN 呼叫和相容 snapshot。
- 新模組當時為 **481 行**。這是檢視責任邊界的提示，不代表接近任何硬上限；單軸狀態轉移保持內聚。後續再依雙軸 lifecycle 的實際 ownership 決定切片，不為達成行數而切碎同一狀態機。
- `tests/test_axis_position_state.py` 與 `tests/test_motion_runtime.py` 共 57 項通過；獨立行為與架構/release review 未發現 P1/P2，artifact/hash closure 亦有定向測試。已整合 source/test/release closure；沒有部署或即時 Lyra/runtime 讀回。

#### Gate 2 進度：第九個責任切片

- Commit `4a44421` (`Refactor coordinated path lifecycle ownership`) 新增 `position_controller.py` 與 `coordinated_path_planning.py`，將雙軸路徑 admission/planning 邊界、路徑啟動與共同生命週期／settle barrier 移出 `PlannedMotionRuntime`。CAN/API owner、runtime lock 與每軸狀態仍由既有 runtime 結構持有；本切片不更換控制 owner。
- Focused PositionController/path tests 189 項及 release-closure tests 14 項通過。此拆分仍是 transitional：`PlannedMotionRuntime.__getattr__`／`__setattr__` 動態轉送 `_waypoint_planner`、`_coordinated_path_axes`、`_coordinated_path_moving_axes`、`_waypoint_elapsed_seconds`、`_waypoint_summary`、`_waypoint_terminal_state` 六個私有欄位；`test_motion_api.py`、`test_motion_runtime.py` 和相容 facade tests 仍直接檢查這些 runtime 私有名稱。Gate 2 尚須移除這種兼容轉送、遷移 caller/test 至明確窄 Protocol，並完成 tick/readback contract；目前切片是重要 ownership 收斂，不代表 Gate 2 完成。

#### Gate 2 後續：移除 path-state forwarding 與測試私有 introspection

- Commit `28f5b92`（已包含於目前 main 基底）移除 `PlannedMotionRuntime` 對六個 `PositionController` 狀態欄位的 `__getattr__`／`__setattr__` 動態 forwarding；第九切片記錄的是當時狀態，保留作歷史脈絡。production 直接跨模組讀取這些 path-state/private planner 欄位的 caller 為 0；`PlannedMotionRuntime` 仍是其 owner 與唯一 runtime 協作者。
- Commit `655a577`（已在目前 main）將 `test_motion_runtime.py` 兩個 `runtime._position_controller`／planner 私有狀態檢查改為使用 `set_waypoints` 回應與 public `snapshot`、`step()`、`PositionSetpoint` path metadata。對稱等長雙軸 waypoint 以公開 path duration 的一半驗證內部邊界；retarget progress 以公開 path duration 重算。未新增 production getter 或 API。該切片後，測試不再直接 introspect `PositionController`／planner 私有狀態。
- Gate 2 仍未完成：caller/RPC/route 的窄 Protocol 遷移，以及 tick/readback contract 尚待完成；F5 evidence producer 尚未接 Phase 1 reducer/session，0x31 read-cycle/freshness 仍缺實機證據。此切片未部署、未讀回 Lyra，也未操作硬體。

#### Gate 2 進度：第十個責任切片（F5 command-attempt evidence producer）

- `PositionSetpoint` 帶可選的 path instance ID、planner normalized progress、waypoint segment index/count；雙軸 `PositionController` 在同一個 elapsed-time 更新點以 planner 的實際 cumulative segment durations 決定索引。Progress `0` 屬 segment 0，內部邊界精確歸入下一段，progress `1` 屬最後一段；retarget 產生新 path ID。單軸／非 path setpoint 這些欄位皆為 null。
- `PositionWriteAttempt` 與 bounded per-axis F5 trace 記錄每個已開始寫入的 attempt start/end/duration/status、axis/generation/setpoint；命令成功／失敗 accounting 與 CAN 時序量測分開。CAN 更新率和間隔只用成功 CAN TX receipt 的 `write_completed_monotonic_seconds`，attempt completion 保留為獨立 envelope 證據；moving-write 時序與寫入耗時排除 hold、無 receipt 的成功與失敗 attempt。最近一秒內少於兩筆 moving receipt 時 rate/interval 為 null，`can_update_timing_status` 標示資料不足；有重複或倒退的 receipt completion 時整組 cadence 標示不可用，不輸出負間隔。只有 CAN TX receipt 存在時才填 wire-write timestamps 與 `can_write_duration_ms`；無 receipt 或 write error 時這些欄位保持 null，envelope 一律只放 `attempt_*` 欄位。被 generation gate 擋下的 stale setpoint 不算一次 attempt。
- Sequence 是每軸當前 reference epoch 內的 attempt 序列；capture 新 reference 會清空 ring 並重設 sequence/drop counter；`dropped_samples` 是該 epoch 中因 ring 滿而被移出的 attempt rows。這沿用既有 trace reset contract，path ID 協助跨 reference/path 區分路徑身份。
- 本切片只產生記憶體內離線可讀 evidence，不新增 CAN owner、控制 tick I/O 或新鎖；receipt 時間一致性驗證以 float timestamp 的 ULP 誤差上界處理長 uptime 精度，不放寬到固定大容差。尚未串進 Phase 1 reducer/session/archive/API，也未補 0x31 read-cycle/freshness、未做 Lyra 實測、部署或實機驗證。Phase 1 coordinator 必須消費成功與失敗 rows，不能把 attempt envelope 誤作精確 TX 時間。
- Focused contract tests 覆蓋成功、write error、stale skip、waypoint 起始／內部／終點邊界、retarget identity 與既有 trace 欄位相容；Gate 2 與 Gate 4 均未因此完成，TODO/02 仍不得移入 DONE。

#### Gate 2 進度：F5 position command writer extraction (`071c607`)

- Commit `071c607` 新增 `tools/position_command_writer.py`，集中處理 generation-validity check、F5 batch write 與 attempt evidence。`ApiState` 留下位置 gate、tick/scheduling、失敗及 stop orchestration；trajectory 與 hold command 繼續共用原寫入路徑。這使 CAN command write boundary 有獨立 collaborator，沒有新增 bus owner，也沒有把 CAN I/O 移入純 motion planner。
- 主線完整 `uv run pytest -q` 報告 1,543 passed（68.73s），Ruff、`git diff --check` 通過，獨立 review 無 P1/P2。pytest 完成後 Python threading teardown 卡住，Ctrl-C 僅結束測試後的清理階段。
- `gimbal-control-runtime` release `0b3892891f95ba34eb075b68c0c2ed0ae71b132ff312e340e03170615d76fb9c` 於 `2026-10-04T22:14:38Z` verifier 通過；source `071c60746a8607ab60eb1c03f5d2c0656cfc84af`，process `629171`／instance `9aad567de74747758f2c0a8c03db8a9d`，87/87 artifact hashes 相符（writer SHA-256 `9f41763e8fbff8aa25658839f8f4bd4a7139d1623d378baf5fab4f2474caabb7`），API active、panel active/restored。GPIO17 LOW、experiment idle、無 CAN/motor commands，Encoder capture 未啟動。
- 這是 writer source/test/release/runtime-idle-readback 節點，不是硬體運動或 Encoder 回授驗收。Gate 2 仍須完成 caller/RPC/route 窄 Protocol 與 tick/readback contract，將 F5 evidence producer 接入 Phase 1 reducer/session，並取得 0x31 read-cycle/freshness 所需實機證據。Gate 2、Gate 4 與 TODO/06 均未完成。

#### Gate 3 進度：第一個 host-side 切片

- Commit `8760d81` (`Extract camera host adapter from control API`) 將 camera status cache 與 power adapter 抽至 `tools/gimbal_camera_host.py`。後續 commit `1406292` 修正錯誤相容性：legacy facade 將例外類別名稱作為 HTTP `error` 欄位，因此 camera service/readiness failures 保持 `GpioError`；測試確認 400 response payload 和失敗啟動後停止 camera service 的行為。此 adapter 只控制 Pi host 上的 camera service，不接觸 CAN；`ApiState`、motor/position services 和 HTTP routes 仍留待後續切片。
- Camera/facade/release-closure focused validation 35 項通過，涵蓋上述相容修正。此切片建立了清楚的 host adapter 邊界，但不代表 Gate 3 完成，也沒有部署或 runtime readback。

#### 相關資料工具：Encoder archive 離線重算

- Commit `03754da` 新增唯讀 `tools/gimbal_encoder_log_report.py`，只解析 gimbal_sweep archive 的 raw 0x35 `encoder.jsonl`／observation schema；8 個專項測試通過。這個 archive 工具本身不是 active CAN 接收器，也不是 0x31 motion feedback trace；目前 polling／auto-return receive path 的 monolithic owner 接線由 `e45c69b`／`d6c9732` 完成，兩者是不同責任。
- 完整序列與 receive timestamps 不足時，報告將 rate 留為 unavailable，並只計相鄰有效樣本間隔；這避免把不完整 archive 的速率誤當 CAN bus 真實 RX 頻率或推論封包丟失。

#### Phase 1 archive writer（資料元件已整合，workflow 未接線）

- Commits `cb33371`、`4bcee67` 新增 `src/gimbalctl/phase1_study_archive.py`：append-only events/samples、有界非同步 writer、UTC/monotonic timestamp anchor、sequence、manifest 和 SHA-256。queue overflow 與 writer error 都 fail closed；overflow 計數會黏著保留，終態必為 `partial`，即使後續 safety-stop event 成功寫入也不會被覆蓋成 complete。
- Archive 專項測試 5 項、archive + legacy report focused set 27 項通過，獨立 review 通過。這是 storage collaborator，不是 coordinator/session API。於該 archive slice 整合時，`Phase1StudyApplication` 尚無 production `tools/` composition caller；後續 main 已接入獨立的單一 candidate canary API，但未把 `Phase1StudyApplication` 或這個 archive writer 接成完整研究 workflow。這些 source/test facts 本身不代表已部署或執行實驗。

#### 歷史 Gate 狀態快照（main 基底 `d6c9732`；只記錄當時狀態，現況見本文件末 `fbc9ada` 快照）

- **Gate 1：完成 source slice。** 純 planner domain 已拆分並保留舊 import 相容層；不代表 deployment 或實機研究完成。
- **Gate 2：進行中。** trace/store、座標、軸 profile、純 feedback、typed snapshot、metrics、per-axis state、雙軸 `position_controller.py`/coordinated-path slices、F5 success/error attempt evidence、planner-sourced path provenance，以及以 receipt completion 計算並明確標示資料不足的 moving CAN cadence 已有 source/offline test slices。`28f5b92` 已移除六個 path-state 欄位的 runtime 動態代理，production 跨模組 caller 為 0；`655a577` 已整合 main，tests 不再直接讀取 `PositionController`／planner 私有狀態。窄 Protocol 遷移及 tick/readback contract 尚待完成。F5 trace 尚未接 Phase 1 reducer/session，0x35 motion rows 仍是 telemetry，不取代 0x31 endpoint/settle feedback；0x31 read-cycle/freshness 實機證據亦未完成。
- **Gate 3：進行中。** camera host adapter 已抽離；`ApiState`、motor/position services 和 HTTP route/facade decomposition 尚未完成。
- **Gate 4：當時進行中（candidate API 尚未接入）。** append-only archive writer 和純 Phase 1 policy helpers 已有 source／offline tests，但當時尚無 production study consumer。每個 rate tier 要求三次 trial 個別都通過；二分只接受完整 evidence 下的 tracking／endpoint／settle 運動品質失敗，並以 `MotionAxis.PAN/TILT` 明確標示軸別。這些 frozen policy 函式沒有 coordinator/session API/CLI 呼叫；端到端 rate qualification、`T_ref` search 與資料封存 workflow 尚未實作，舊 duration study 與 speed-ladder hardware routes/runners 尚未退役。TODO/02 的 operator `T_ref` path contract 不等於研究 session workflow。後續新增的單一 candidate canary 狀態見下方歷史 `f36526f` 快照及最新 `fbc9ada` source audit。
- **Gate 5：進行中。** import-direction 與直接 CAN constructor ownership guards 已建立（見下方進度）；2026-10-05 另加 production 模組體積棘輪測試（500 行以上須有已審 ceiling，只增不減會失敗；它不取代責任審查）。舊 facade 清除與 caller/RPC/route 遷移仍未完成。行數回歸檢視以責任異常為提示，不以 500 LOC 硬性判定。

#### Gate 5 進度更新（main `e951bdb`）

main 已整合一個架構守門切片：`tests/test_architecture_boundaries.py` 檢查 `src/gimbalctl/` 不反向依賴 `tools/`、`web/`、`deploy/`，並限制 module-scope alias 可追蹤的 `CanOwnerRuntime`／`SlcanBus` 直接建構位置；函式或類別內匯入這些 constructor/module 也會被拒絕。`docs/software-architecture.md` 記錄了守門範圍與限制。這只完成 import-direction 與直接 CAN constructor ownership guard；responsibility/size review、舊 facade 清除、caller/RPC/route 遷移及其餘 Gate 5 工作仍未完成。

- **其他 TODO 未完成（此處是 2026-10-04 的歷史判斷）**：TODO/01 的 polling／auto-return 軟體接線已存在於唯一 monolithic owner；Lyra 實際 receive rate、freshness、漏讀與 TX 互擾量測仍未做。當時 TODO/03 面板計畫的 deploy/runtime readback 尚未完成；它後來在 `b0e3cad`（2026-10-04 10:45 +08）完成並移至 [DONE/03](DONE/03-panel-layout-and-control-modes.md)。TODO/04 依序刻意排在 Phase 1 之後。此處的「六份主要計畫」只描述該歷史快照，不能當成現況清單。
- **歷史全套驗證（snapshot HEAD `4bcee67`；不含後續 `e45c69b`／`d6c9732` telemetry 與本分支 policy slice）**：當時全 repo `uv run pytest -q` 為 1027 passed、4 個 socket `ResourceWarning`；Ruff 與 `git diff --check` 通過。全套測試包含保留的 staged release-v2 changes。Approved control-runtime deployer engine SHA-256 `0cb1e0437e31aa2bbc0a4ac7ddf9fc60b641a9f15aedbaab69cb7f4976c89687` 僅為 source/release-closure 證據，不是部署或運行 readback。
- **行數快照（HEAD `4bcee67`，只供責任審視）**：`motion_runtime.py` 1,397 行、`axis_position_state.py` 481 行、`position_controller.py` 475 行、`coordinated_path_planning.py` 182 行、`gimbal_camera_host.py` 170 行、`gimbal_control_api.py` 5,774 行、`phase1_study_archive.py` 428 行。這些數字不構成模組通過／失敗；後續 review 依主要變更理由、狀態 owner、呼叫者與測試邊界，判斷是否還有可獨立抽離的責任。特別是 archive writer 尚無 production consumer，不能因為封存元件已抽出就假定整個 workflow 邊界健康。
- **Live state：未查／未部署。** 本快照只根據 Git source、offline tests 和 release artifact closure；沒有新的 Lyra process/version readback、CAN/Encoder live readback 或 Phase 1 motor experiment。

### Gate 3：拆開 `ApiState`，先保留受支援的單體 CAN owner

1. 從 `ApiState` 抽出 `BusSession/CAN transport adapter`、motor service、position service、power interlock、health/event journal 和 trace store；先由 legacy `gimbal_control_api.py` 建立並注入，維持現有受支援程序仍是唯一 CAN owner。
2. 每完成一項抽取，舊 `ApiState` 只作狀態協調／delegator；不一次改動安全順序、CAN protocol、service owner 或 systemd handoff。
3. 將 camera status/power 拆為無 CAN 的 host adapter；facade 不再 import 大型控制模組取得 camera helper、HTTP error 或通用常數。fan 仍由其獨立 API/service 管理，控制 runtime 不接管 GPIO26。
4. 將 HTTP routes/serialization 拆離 `ApiState`，讓 `gimbal_control_api.py` 最終成為 legacy 入口／薄相容層；仍由受支援 monolith 入口建構完整 app。不要為了程式拆分就切換到尚不支援部署的 split core。
5. 新模組納入 legacy runtime identity 和 control runtime release adapter 的完整 artifact 閉包；同時更新檔案清單、component classification、pinned deployer digest、rollback/manifest 測試與 unit preflight。確保部署仍更新同一 CAN owner。
6. 把 `gimbal_control_core.py`／split facade 切換定為後續獨立 release migration：只有當 race-free owner handoff、rollback、runtime identity、API contract 與 apply adapter 完整後，才把它列入可部署目標。到那之前，不要求目前 refactor 刪除 monolith 的 Handler/main，也不以 split source 宣稱已完成遷移。

### Gate 4：Phase 1 流程收斂（歷史設計；目前執行責任已拆清）

Rate qualification 與 rate 通過後的 bounded `T_ref` workflow 已接入正式 monolithic CAN owner；它的硬體操作與驗收歸 [TODO/02](02-tref-motion-planning-and-phase1.md)（P1-HW）。舊研究 runner 退役、archive 唯讀保留、舊文件校正、測試與受支援發布已由 [TODO/07](DONE/07-phase1-legacy-study-retirement.md)（P1-SW）於 2026-10-05 完成並讀回。不得把下方歷史 Phase 1 實作契約解讀成第三份執行計畫。

保留歷史設計要求供 P1-SW 對照：舊 runner 不再能啟動硬體動作；有用的 archive/report 仍可唯讀讀取；新 Phase 1 workflow 保持使用既有唯一 owner、append-only evidence 與明確的取消／收尾生命週期。`TODO/02` 是數值與實機驗收門檻的唯一真相來源；此處不再複製或修改它的門檻。

### Gate 5：刪除 facade 與防止 god file 回歸

1. 逐一確認 public import、route、RPC、panel、tool、systemd 和 release mapping 已遷移或退役。
2. 移除舊相容 exports、monolith-only endpoints 和重複 helper；刪除與保留 archive reader 的決策寫入 TODO/DONE 對應紀錄。
3. 建立 production module 責任／體積檢視；500 行可作預設 review 警示，不能作通用硬 fail。測試、資料 schema、generated/protocol tables可採不同規則。例外需說明責任是否仍不可分；200–300 行常值得優先考慮，但只有出現獨立變更理由、owner 或測試邊界時才拆。此檢視用來防 god file，不以數字取代架構驗收。
4. 做 import graph 檢查，禁止 domain import API/hardware/storage；禁止 core 建立第二個 bus owner；禁止研究模組 import `gimbal_sweep_runtime` 私有 helper。

## Phase 1 實作契約：研究行為、API 與判定

本節的 Phase 1 方法、尺度與候選終止規則從屬於 [`TODO/02-tref-motion-planning-and-phase1.md`](02-tref-motion-planning-and-phase1.md)；若兩文件有差異，以 TODO/02 為準並先修正本文件。所有既有軟體 admission、硬體行程、driver／thermal 和 F5 表示邊界仍有效；coordinator 不得放寬、覆寫或跳過它們。

### A. 軸限制與 `T_ref`

1. 每個 session 記錄 Pan/Tilt gear ratio、軸 `AxisLimits`（速度、加速度、jerk、軟限位）、F5 subdivision/speed scale、位置更新率與 runtime artifact identity；同一比較組中只按 TODO/02 改變當前指定的單一變因。任何硬體、driver／thermal、安全設定變更都要獨立記錄，不得混入候選比較。
2. 不把可編碼的 F5 速度欄位上限固定為實驗設定或目標。依 TODO/02 固定路徑與曲線，先驗證實際更新率，再固定更新率逐步縮小 `T_ref`。Pan 路徑維持每組 fresh reference ±60°；Tilt 不加任意軟體角度窗。所有座標仍須通過 F5 signed-24-bit 表示性與既有軟限位、機械行程、線材淨空及 driver/runtime 檢查。
3. `AxisLimits` 是 planner/runtime 可行性與安全檢查的一部分，不是可以略過的診斷欄位。候選若 planner 或 runtime 拒絕、超過既有安全限制、不可表示或不可行，必須在傳送前拒絕；記錄為未執行／不可行，不送 F5、不靜默裁切、不改成較慢候選，也不把它算作實測 motion failure 或搜尋 bracket。只有 admission 通過並實際送出的運動，才可依 TODO/02 的完整資料與運動品質規則判讀。
4. `T_ref_start`、候選縮放／解析度 floor、rate qualification、settle/readback 門檻、重現次數和 outcome 全沿用 TODO/02 的現行定義；不得在此複製出另一套數值或把歷史 960°/s cap 梯階當成前置條件。候選必須逐段檢查成功 F5 write 數和證據完整性；sample-resolution／資料不足仍不得冒充機構運動失敗。
5. 尺度採 nominal captured-reference Pan/Tilt unit-sphere 模型。報告標明它不是 world-calibrated camera pose、mechanical travel 或完整 SO(3) 姿態距離；Phase 1 不暗中加入相機外參標定。

### B. 固定 session 流程與搜尋法

1. 每次 start 必須由呼叫端提供有序的 1–12 個雙軸 waypoints，單位為 degrees，座標相對本次 fresh Encoder reference；不使用隨機路徑、不猜方向、不自動 home/zero。輸入必須是 finite JSON number（bool 不接受為數字）、每個 waypoint 恰有 `pan_degrees` 和 `tilt_degrees`，拒絕未知欄位、空陣列和超過 12 點。保存 reference frame 和完整 waypoints，同一 session 內不得修改。每組走 reference → waypoints → 反向 waypoints → reference。
2. 一次 session 自動依序跑 rate qualification `[100, 200, 500] Hz`，每級跑 3 次相同路徑 round trip，固定 `T_ref_start`、只改 update rate。選最高一個「時序合格且運動合格」的 rate。若 100 Hz 都不合格，終態為 `completed` 且 `outcome=no_qualified_update_rate`，不進 T_ref 搜尋。時序不合格本身不急停；CAN 寫入錯誤、interlock/health 改變、端點失敗或停止未確認才受控終止。高速度運動品質判定另依第 6 點 Encoder 量測門檻；不夠的回讀不會被寫成 pass。
3. 每軸時序合格條件：成功 F5 write 的平均實際 rate ≥設定 rate 的 90%；moving-sample write interval p95 ≤1.5 個目標週期；late interval 比率 ≤1%。三項都需通過。量測窗由第一筆 moving write 至最後一筆 moving write；hold 和 endpoint wait 不列入分母，但仍保存 trace。CAN TX 不代表馬達已跟上。
4. 運動合格條件：無 F5 write error；runtime 到達 `settled`；最後 3 筆不同 CAN read cycle、非 stale Encoder sample 的位置誤差均 ≤0.35°、驅動器回讀速度絕對值均 ≤0.25°/s、feedback age ≤0.5 s，且三筆跨越至少 0.2 秒。runtime 的 0.20° tracking diagnostic 仍原樣記錄，但不作本研究通過線；0.35° 是既有 study endpoint deadband，避免把 Encoder 低速死區當成規劃失敗。
5. 動態跟隨合格：每一有移動的軸，運動中實際 Encoder samples 的最大絕對 tracking error ≤`max(0.35°, 0.10 × 該軸本 session 最大絕對目標偏移)`；零位移軸不套用此門檻。回讀未涵蓋足夠運動區間時標為 `insufficient_feedback`，不能判通過。此指標不代表量到高頻機械振動。
6. 對每個 100/200/500 Hz target，運動品質證據須有每軸有效 Encoder rate ≥該 target 的 80%，Encoder sample age p95 ≤2 個 target period，且無超過 3 個 target period 的連續資料缺口。否則該組標為 `insufficient_feedback`，session 終止、不再升頻或進 T_ref 搜尋；保留已完成 F5 TX 診斷和 partial manifest。這些量測由 TODO/02 的 P1-HW session 對運動期間 `0x35` 一次統籌，另以 `0x31/0x32` read-cycle 判位置及停穩；不得拆成重複的 TODO/01 gate。本重構不能另建或接管 CAN owner。
7. Rate qualification 後固定通過率、reference 和路徑；候選數、`T_ref` 縮放與 sample floor 沿用 TODO/02，不在本文件重複定義。只有實際執行且證據完整的 tracking／endpoint／settle 運動品質失敗能形成搜尋 bracket。planner/runtime admission 拒絕的 `T_ref` 候選必須不送命令，記為未執行／不可行；不得繞過 `AxisLimits`，也不得將此結果當成運動失敗或二分上界。CAN／安全停止、時序、feedback 或資料完整性故障依 TODO/02 終止流程，不可作二分上界。
8. Outcome 依搜尋證據明確判定：有實際運動失敗形成通過／失敗 bracket 時，必須先完成上述有界 refinement，再對選出的最快通過候選額外連跑 3 次；三次都通過時序、動態跟隨、終點和受控釋放，才標為 `fastest_reproducible_t_ref`。沒有運動失敗 bracket 時，只有實際送出並通過精確 `T_ref_sample_floor` 候選，才標為 `fastest_within_tested_floor`。若十個候選名額（含已通過的 `T_ref_start`）都耗盡，最多九個後續候選已測、解析下限尚未實測且沒有運動失敗 bracket，標為 `candidate_limit_reached`，不能宣稱已測到解析下限或物理極限。有任何實際運動失敗 bracket 都先走 refinement，不得改標為 `candidate_limit_reached`。三次 reproducibility 確認中任何一次失敗，都以 `failed` 終止並記錄確認失敗；先前通過候選保留為證據，不改報上述三種成功搜尋結果。

#### 統計與總工作量的固定定義

- 所有間隔以 `time.monotonic_ns()` 的成功事件時間計算；不以迴圈排程時間、UTC 時鐘或預定 tick 數替代實際 CAN write/read 時間。每軸 moving write 至少兩筆才可計頻率；否則 timing verdict 為 `insufficient_samples`。
- 成功 TX 實際平均頻率定義為 `(成功 moving write 數 - 1) / (最後成功 write 時間 - 第一成功 write 時間)`。Encoder rate 同樣以不同 read-cycle sequence 的有效 samples 計算 `(不同有效樣本數 - 1) / (最後接收時間 - 第一接收時間)`。分母為零或樣本不足時不合格。
- p95 採 nearest-rank：排序後取第 `ceil(0.95 × n)` 個值（1-based）。間隔 `> 1.5 × target_period` 算 late；Encoder gap 以相鄰有效樣本 receive monotonic 時間差計算。sample age 為判定時刻 monotonic time 減該樣本 receive monotonic time。每個統計都同時保存原始間隔／樣本數，報告可重算。
- 起點的 3 次 rate qualification round trip 中，所選 rate 的結果直接算作十個 `T_ref` 候選名額的第一個；之後最多九個較短候選，不重跑相同基準。最多 9 個 rate qualification round trips + 9 個後續候選 round trips + 4 個二分 round trips + 3 個最快值確認 round trips，共 25 個 round trips。實際數量依首個停止條件遞減；取消或失敗不補跑。`insufficient_command_samples` 是解析／排程解析度不足，不是機構運動失敗；該結果本身不證明解析下限已被實測並通過，不得改報 `fastest_within_tested_floor`。
- 候選只在「時序合格且運動合格」時記為通過。運動品質失敗可作二分上界；時序失敗、安全停止失敗、feedback 不足或資料無效都立即終止 session，不拿來二分，也不再試更短候選。有實際運動失敗 bracket 時必須先做有界 refinement，完成最快通過候選的三次確認後才可報 `fastest_reproducible_t_ref`。無失敗 bracket 時，只有實際測試並通過解析下限，才報 `fastest_within_tested_floor`；若十個名額（包含 `T_ref_start`，最多九個後續候選）用完仍未測解析下限，報 `candidate_limit_reached`。取消、session failure、evidence insufficient、reproducibility confirmation failure 等終端失敗狀況優先於這三種搜尋成功 outcome；不得為了套用搜尋結果而將它們改標成 `fastest_reproducible_t_ref`、`fastest_within_tested_floor` 或 `candidate_limit_reached`。三種搜尋 outcome 都不宣稱找到了物理極限。

### C. 到位後解除保持與故障收尾

1. 每個 round trip/group 結束先受控停止並確認 fresh Encoder settle。停止未確認時進 `manual_recovery_required`，保持兩軸 driver enable，不開始下一組。
2. 確認靜止後先 release position references，再由唯一 CAN owner 分別對兩軸下 driver disable；不切 GPIO17、不關 Pi、不開第二 CAN client。只有 `enabled=false` 回讀才算保持力矩解除成功。開始下一組前由同一 owner 重新 enable、確認回讀，再重抓兩軸 Encoder reference 並確認 settled。
3. disable 明確回覆 `motor_is_still_moving` 時，每 50 ms 重試，最多 5 秒；其他錯誤 fail closed。5 秒仍未確認 disable 時保持 enable、終止 session，留下錯誤 trace 和 partial manifest。
4. 自動研究前做一次受監督 torque-release canary：在安全空間確認 disabled 後沒有下墜、可見移動或線材受力。若有移動或無法確認位置穩定，不開始自動研究；不得以盲目解除保持取代安全確認。canary 不得切 GPIO17。CLI start 前要求操作者輸入 `TORQUE_RELEASE_CANARY_OK` 確認已親自完成；把確認時間和聲明保存於 manifest，該欄位是操作者聲明，不冒充感測器驗證。

### D. 新 session API 與資料契約

1. 新入口固定為 legacy monolith 的 `POST /api/experiment/phase1-motion-study`、`GET /api/experiment/phase1-motion-study/status`、`GET /api/experiment/phase1-motion-study/manifest?session_id=...` 和 `GET /api/experiment/phase1-motion-study/artifact?session_id=...&path=...`。POST start 接受 `{action:"start", waypoints:[{pan_degrees, tilt_degrees}, ...], torque_release_canary_acknowledged:true}`；取消接受 `{action:"cancel"}`。rate、threshold、軸限制和搜尋係數由版本化 server policy 固定，不由 request 修改。只有 CLI 在操作者輸入確認字串後才設定 ack，API 將它記為人工作業聲明。Mutating request 沿用現有 owner/time/nonce idempotency gate；endpoint 綁定和 artifact path allowlist 沿用現有 API 安全規則。
2. Start 成功回 `202 {session_id,state:"preflight",status_url,manifest_url}`；同時只允許一個 session。無 session 時 status 回 `404 study_not_found`；有一個進行中 session 時不帶 ID 回目前 session；指定 ID 時只回該 session 的最新狀態，ID 不存在回 `404 study_not_found`。狀態固定為 `preflight`, `rate_qualification`, `t_ref_search`, `confirming`, `stopping`, `completed`, `failed`, `cancelled`, `manual_recovery_required`。status JSON 固定含 `schema`, `session_id`, `state`, `stage`, `stage_index`, `group_index`, `group_count`, `requested_rate_hz`, `actual_rate_hz`, `t_ref_seconds`, `requested_duration_seconds`, `latest_result`, `cancel_requested`, `error_code`, `error_message`, `manifest_available`, `updated_at_utc`。completed outcome 僅可為 `fastest_reproducible_t_ref`, `fastest_within_tested_floor`, `candidate_limit_reached`, `no_qualified_update_rate`, `insufficient_feedback`, `insufficient_command_samples`；`invalid_data` 是 failed 的 reason。重複 start 回 `409 study_active`；非法輸入／canary ack 缺失回 `400`，設備／owner/preflight 不滿足回 `409 preflight_blocked`。取消 idempotent，回 `202 {session_id,state:"stopping"}`；安全停止、fresh settle 和 release 都確認後才標 `cancelled`，否則標 `manual_recovery_required`。終結 session 不 resume，重跑建立新 session，不覆寫舊資料。
3. Manifest schema 固定為 `pan-tilt-gimbal.phase1-motion-study.v1`；session 目錄建立在現有 runtime 注入的實驗資料根目錄下，使用 `phase1-motion-study-<UTC timestamp>-<session id>` 唯一名稱，以 exclusive create 和目錄權限 `0700` 建立；沒有設定有效實驗根目錄時 preflight fail closed，不退回目前工作目錄或 `/tmp`。必填欄位為 `session_id`, `schema`, `source_commit`, `runtime_release_id`, `policy_version`, `configuration_sha256`, `calibration_sha256`, `axis_limits`, `reference_capture`, `waypoints`, `planner_version`, `path_length_radians`, `rate_groups`, `t_ref_candidates`, `final_outcome`, `started_at_utc`, `finished_at_utc`, `monotonic_anchor`, `operator_torque_release_canary_acknowledged_at_utc`, `files[{path,size_bytes,sha256}]`。每個 group 記錄 requested/actual update rate、`T_ref`, derived duration, endpoint/following verdict, torque-release verdict, timestamps 和 failure reason。每筆 raw sample 帶 UTC、monotonic timestamp 和 sequence；UTC 由 session anchor 加 monotonic 差值生成。Artifact 路徑只可讀該 session manifest 列出的相對路徑，解析後仍須在 session root 內且不得經 symlink 越界；越權／path traversal 回 `404`，缺檔或 checksum mismatch 回 `410 artifact_missing`／`409 artifact_integrity_error`。
4. 每組唯一目錄至少保存 `commands-axis-{id}.jsonl`（planner reference、F5 fields、write start/end/status）、`encoder-axis-{id}.jsonl`（raw counts、0x32 RPM、來源、receive monotonic、sequence）、`result.json`、`events.jsonl` 和最後 `manifest.json`。報告由原始 trace 重算，不以估算值冒充實測峰值。
5. 控制 tick 不等待磁碟。Samples 走有界 writer queue；queue 滿、磁碟錯誤或 sample sequence 缺口時，請求受控 stop、記錄遺失數、將 session 標為 `invalid_data`，不默默丟資料後繼續或進下一組。取消、故障和 partial session 都要產生終態 manifest。
6. API process 重啟時不恢復或續跑活動 session。啟動先檢查 session journal 和唯一 CAN owner 狀態；若上一個 session 沒有 terminal manifest，記為 `manual_recovery_required`，不重送動作、不自動 disable/enable 馬達。只有完成新鮮硬體 preflight 和操作者明確建立新 session 後才可重新開始。worker、cancel request、fault stop 共用單一 stop latch；任何來源觸發後只允許一個 stop/release 流程執行，其他來源等待其終態，避免雙重清理。

### E. 模組責任與整合驗收

1. 行數是 code review 的輔助指標，不是通用上限或完工條件。遇到大型 production `.py` 應列出主要責任、變更理由、state/data ownership 與可測邊界，再決定是否拆；200–300 行常值得優先考慮，但不得只為符合行數拆碎緊密狀態機，也不得藉搬檔保留 god object。模組責任以表格為準，增刪或改名先更新本計畫。
2. Gate 1–4 每個抽取切片先有 legacy behavior characterization tests，再有新模組 unit/contract tests；每個 Gate 驗收本 gate、相關 regression、import direction、artifact closure 和 release plan/verify dry-run。control runtime deployment 僅經正式 legacy-owner adapter 和 fresh hardware preflight，不由 refactor 自動部署。
3. 新 API 對受支援的 legacy Handler 做 contract tests。研究功能不新增專用面板或操作 UI；既有 operator panel 只保留姿態控制路徑的 capability gate，不負責啟動研究 session。未來可評估新增無 UI 的 HTTP client CLI（候選名 `tools/gimbal_phase1_study.py`，目前不存在），提供 start/status/cancel/download；CLI 只用 HTTP，先 GET `/api/status` 估算 Pi 時間並取得 owner ID，再產生現有格式 mutation key。HTTP mutation timeout 後不自動重送，先查 status。split facade 的 contract tests 不代表 split 可部署或是本次產出。舊 duration 和 speed fetch routes 只在新 workflow 可用且舊資料 reader 確認後移除。
4. 最終交付附五個原大型檔案和新增 production modules 的實際行數、直接 caller 遷移表、測試／release 證據；無 import cycle、第二 CAN owner、研究資料覆寫或漏列 release artifact。Phase 1 不錄影、不錄音、不用 IMU 作通過條件；只保存命令、Encoder/driver feedback 和狀態事件。

## 行為驗收與證據

離線驗證需覆蓋：planner 時間與正規化樣本、`T_ref` 長度／時間換算、軸範圍和 F5 representability、停止／取消和過期 feedback、settle/correction 狀態、trace 統計、研究 partial finalization、manifest/checksum、舊資料 reader、facade schema/RPC allowlist 和 release artifact 閉包。測試按領域拆入對應檔案，不再把所有 API adapter 測試堆在單一 `test_motion_api.py`。

實機驗證另行進行：先確認唯一 CAN owner 與安全停機，再驗證低速姿態單次來回、參考釋放／重抓、到位、停止和恢復。離線測試通過不代表部署；程式合併、測試、release receipt、實際運行版本、CAN/Encoder 讀回須分開回報。

## 已替計畫作的技術決定

- 用行數提示責任可能混雜，不訂全域硬上限；優先考慮 200–300 行可獨立理解的模組，同時依責任內聚、state ownership 和跨層依賴決定真正邊界。
- 純規劃算法已分置 domain modules，production callers 也已遷移；保留 `motion.py` 相容匯出供 public/legacy import 與相容測試使用，是否移除另行審核。
- 不移植 speed-ladder 的整套程式；理由是它解的是舊 cap 階梯問題，且正式 split surface 未暴露此功能。
- duration-study 的候選絕對時間策略退役，重新以 `T_ref` 定義 Phase 1；理由是舊 API 直接暴露的時間語意不等於使用者選定的正規化路徑尺度。
- CAN owner 保持唯一且仍由目前支援發布的 legacy monolith 擁有；面板／研究 runner 不新增 CAN 存取。理由是 split core 雖有 source，release 文件仍不允許透過正式 adapter 部署或切換 owner。
- position runtime 只消費帶來源和時間戳的 feedback sample，不自行選 polling/auto-return；雖然唯一 monolithic owner 已接收並記錄 raw 0x35 telemetry，它未與 0x31 參考對齊，不能升格成 position runtime 的位置／settle feedback。控制 tick 也不應綁死某種 transport。
- session reader、archive reader 不與硬體 runner 綁在一起；理由是研究政策可以退役，已產生資料的可讀性應獨立處理。

## 第二輪核實：已解開的未知

| 問題 | 查核結果 | 重構後果 |
|---|---|---|
| `T_ref` 姿態 client 是否存在？ | 存在於 `web/gimbal_pose_controls.mjs`；送雙軸 waypoint、`t_ref_seconds`、`update_rate_hz`；面板按 capability gate。 | 保留同一 user contract；route 必須進受支援 API/RPC，不要重造另一種 path schema。 |
| 正式 panel source 能否使用 `T_ref`？ | 面板、legacy monolith 和 split facade/core/RPC source 都有 operator `T_ref` path contract；目前只有 legacy monolith 是受支援的 control-runtime release target。Live unit/release 未讀回，不能宣稱 Lyra 已可用。 | 保持 capability=false 時 controls disabled；把 split deploy support 作獨立安全閘。 |
| split core 是目前受支援的發布架構嗎？ | 否。`docs/gimbal-release.md` 說 split apply 尚未支援；受支援的 control runtime adapter 更新 legacy monolith。 | 拆檔與 runtime release 先支持 monolith；完成 owner handoff、rollback、identity 後才遷移 split。 |
| API facade 真的脫離單體 API 嗎？ | 部分脫離 CAN I/O，但仍 import `gimbal_control_api` 取得 camera power adapter、errors/constants；core 更直接依賴 `ApiState`。 | 先抽出 host/camera adapter 和純契約，再拆 `ApiState`；不能把 facade 說成完全獨立。 |
| 研究 UI 消失是否代表 runner 無呼叫者？ | UI 有明確不展示研究 controls 的測試，但 monolith routes、speed fetcher 和 duration archive/report 仍存在。 | 退役馬達 runner 與保留唯讀 archive/report 分開決策；API 路由下線要同步 fetch 工具。 |
| duration study 是否已是 `T_ref` study？ | 不是。它輸入 duration 起點與候選壓縮；`operator_motion_path` 才把正規化球面路徑長度與 `T_ref` 換成 requested duration。舊 session 無原始 `t_ref_seconds`，archive report 只能推算 `derived_scale_equivalent`，並警告不是紀錄的使用者輸入。 | 舊 workflow 不可只改名；新 Phase 1 coordinator 使用真實 `t_ref_seconds` 欄位並保存換算來源與曲線 provenance。 |
| 拆出的檔案如何進 runtime fingerprint/release？ | artifact 有多份明列清單與 adapter hash pin；pose JS 靜態資產屬 panel component，不屬 control runtime。 | 每次抽模組必須更新 artifact closure、component ownership、approved adapter digest 及 release tests。 |

## 第三輪自我審查：呼叫鏈、狀態與文件契約

以下以兩個本地靜態自審角度整理：A 從外部 caller／API／發布入口往內追，B 從控制狀態／研究資料流與安全收尾往外追。兩者由同一作者完成，並非獨立審查；也只檢查 repository，沒有讀取 Lyra 即時程序或硬體狀態。

### A. Caller 與發布鏈

1. **姿態操作是真實 client contract。** `web/gimbal_pose_controls.mjs` 取得相對參考、送耦合 waypoint + `t_ref_seconds` + `update_rate_hz`，再讀 path status；`web/gimbal_panel.html` 掛載該 module。面板按 server capability `t_ref_path_scaling` gate。改 API schema 時需同步 panel asset、hash 和 panel release，不能只改 Python。
2. **Source contract 與 release support 是兩個狀態。** 受支援 legacy Handler 與 split facade/core/RPC source 都有 operator T_ref path start/retarget/cancel/status contract；`docs/gimbal-release.md` 仍拒絕 split apply/deploy。剩餘差距是安全 owner handoff、release adapter、rollback 和 live identity，不是缺少 split path operation。這不證明 Lyra 目前使用 split 或可透過 split 部署。
3. **舊研究入口仍有非 UI consumer。** speed fetch tool 依賴舊 manifest/artifact route；duration 報表只讀 archive。移除 runner 前先將 fetch tool 標成退役或遷移並移除路由依賴；唯讀舊 schema reader 的支持期限另記。
4. **發布閉包比 Python imports 更大。** 新 runtime source 需同步進 loaded-artifact identity、release manifest path list、遠端 deploy adapter file tuple、pinned adapter digest、rollback 和 preflight；panel module 走另一個 panel adapter。完成時需做 release plan/verify dry-run 與測試，不能直接部署或只確認本地 import。

### B. 控制執行、資料與安全生命週期

1. **`T_ref` 是現有 operator 尺度，不是舊 study 欄位。** `plan_operator_t_ref_path` 取已 reference 的 settled software pose 和 waypoints，經 `normalized_pan_tilt_curve_length_radians` 對 coordinated planner 正規化曲線取樣積分球面弧長 `L`，再以 `requested_duration = T_ref × L / π` 呼叫 planner。planner 動態 limits 提供最短可行時間診斷；不能以舊 study 的 `duration_start_seconds`、waypoint chord length 或任意直線距離替代。新資料需分欄保存 `T_ref`、曲線算法版本、`L`、推導 duration、limits snapshot 和規劃結果。
2. **命令與觀測是兩條時間線。** `PlannedMotionRuntime.step()` 產生 setpoint，legacy API loop 負責送 F5；運動期間避免同步 readback 阻塞 command tick；feedback／settle 階段另有 0x31 Encoder 和 0x32 driver-speed readback。Feedback port 需帶 sample source、monotonic receive time、raw counts／decoded position、freshness 與 sequence；「設定 500 Hz」不等於 Encoder 500 Hz 或閉迴路已追上。
3. **研究 runner 收尾包含狀態轉移，不只是檔案清理。** speed ladder 在失敗／取消時要停路徑、確認停止與速度，再決定是否釋放 torque；未確認 stop 時保留 owner lockout。duration study 也負責 axis prepare/release、終點等待、trace 和 finalize。抽取時建立有型別的 motion lease/stop result，並測試「停止狀態不明 → 不解除 torque、不開始下一組」；不可在 runner、API、service 各複製一套 policy。
4. **API restart 會觸發控制語意。** `_safe_stop_on_start()` 可能清 speed lease，並在 GPIO17 已開時送 stop/disable。部署不是中性的 reload；預檢需確認 legacy owner、GPIO17 實際讀回低、無 active motion/lease/capture，再透過受支援 adapter 維持同一 owner 並讀回 process identity。這是未來實作／發布閘，不代表現在授權部署。
5. **raw Encoder telemetry 不等於 runtime position feedback。** `can_rx_dispatcher.py`／`encoder_feedback.py` 的 polling／auto-return 已由 `e45c69b`／`d6c9732` 接入唯一 monolithic owner，raw 0x35 樣本可用於 rate、freshness 和速度觀察；它與 0x31 零點座標未對齊，因此 position／endpoint／settle 仍使用原有 0x31／0x32 readback。Lyra 運動期間的收件率、freshness、漏讀和命令／讀回交錯影響由 P1-HW 同一組 session 驗收。不得在重構暗中啟動第二個 CAN 接收者。
6. **歷史報表只能重算，不能改寫來源。** 舊 duration manifest 可算 `derived_scale_equivalent`，不能恢復原始 `T_ref` 輸入。`experiments/` 是忽略的原始證據；本重構不得刪除、搬移或覆寫 session。新 schema 用 append-only samples 和 checksum，部分失敗 session 也要寫出可辨認結果的 manifest。

目前 source 定位（以本文件基底 `cbee193` 為準；行號可能隨後續修改改變）：`motion.py` 是 20 行 re-export shim；domain planner 分別在 `motion_types.py`、`motion_profiles.py`、`axis_planner.py`、`coordinated_planner.py`。`motion_runtime.py` 的 `PlannedMotionRuntime` 在 160 行、`step` 在 574、feedback 在 694／787、snapshot 在 1414；speed ladder 的 class 在 164、`_run_session` 在 1332、`_run_group` 在 2762、archive finalize 在 4632；duration study 的 class 在 126、`_run_session` 在 460、`_run_group` 在 733、prepare/release 在 867／904、finalize 在 1261；`ApiState` 在 470、motion loop 在 2628、safe-stop-on-start 在 4078、HTTP `Handler` 在 5643，operator path status/POST route 在 5812／6161。行數來自多個狀態機、協定橋接和歷史研究規則累積；行數不等於演算法含金量，也不能未分類就全判為垃圾。

直接測試邊界：planner=`test_motion.py`、幾何=`test_pointing_geometry.py`、位置狀態與回授=`test_motion_runtime.py`／`test_control_safety.py`、單體 API／T_ref 與舊研究 routes=`test_motion_api.py`、runner=`test_motion_speed_ladder_runtime.py`／`test_motion_duration_study_runtime.py`、duration archive=`test_motion_duration_study_report.py`、speed fetch=`test_motion_speed_ladder_fetch.py`／handoff tests、split surface=`test_control_core.py`／`test_control_api_facade.py`／`test_control_service_split.py`、面板契約=`test_panel_information_architecture.py`、release/runtime identity=`test_gimbal_release.py`／`test_release_identity.py`。測試要分層維護；搬模組不能只改 import 而漏掉 route 或 RPC surface。

## 偏離與未完成盤點

### 本輪進度補記：成果、未完成、偏離與決策

- **成果**：`4bcee67` 的基底已有 position command metrics、單軸 position state、雙軸 coordinated-path lifecycle、camera host adapter、唯讀 Encoder archive report 與 Phase 1 append-only archive writer source slices；其後 `e45c69b`／`d6c9732` 接入 sequenced raw 0x35 telemetry；本分支另加入純 Phase 1 policy helpers。各切片的驗證和責任邊界記於上方 Gate 子項。
- **未完成（此處為 2026-10-04 歷史快照）**：這些 source slices 不能讓整份計畫搬到 DONE。Phase 1 coordinator/API/rate qualification/`T_ref` search 和舊 runner 退役、Gate 3 的 `ApiState`/services/HTTP split、Gate 5 responsibility/import guard、TODO/01 live polling/auto-return 都未完成。TODO/03 當時的面板 deploy/runtime readback 後來於 `b0e3cad` 完成並移至 DONE/03；TODO/04 依序等 Phase 1。
- **Deviation 與決策**：`axis_position_state.py` 為 481 行，`position_controller.py` 為 475 行；將大小記為後續 architecture review 的提示，先檢查 ownership 與可分離責任，不為達到 200/300/500 行數而機械切檔。新模組是否健康，以責任和依賴是否單一、狀態是否有唯一 owner、測試是否能獨立保護行為為準。
- **Decision**：以已測 source/test/release closure 作為「程式切片整合」證據；deployment、live owner/version、CAN/Encoder 讀回與硬體結果分開驗證。這些切片都沒有部署或 fresh runtime/hardware readback，不能宣稱 live 完成。

- 本次發現 `TODO/05-software-architecture-and-file-scope.md` 已有高層架構規則，但未記錄五檔的現況路由差異、release support 邊界與 split RPC 缺口；本文件補充成可執行的模組計畫，不取代 05 對其他 TODO 項目的通用規範。
- 本次只依本機 source、tests、deploy units 和 docs 做靜態盤點，沒有呼叫 Lyra 或讀取實際運行版本；實機現況仍未知。
- 尚未讀取 Lyra 的實際運行版本／unit；因此無法判定該機當下使用哪個 API process、panel pose client 是否對應運行版本、或 endpoint 實際是否可用。
- `docs/gimbal-motion-phase1-study.md` 仍保留舊 duration-study endpoint/candidate 的歷史操作內容；`TODO/02-tref-motion-planning-and-phase1.md` 已記錄目前 Phase 1 的 `T_ref` 方法。Gate 4 前置是把操作文件標記為歷史相容並同步到現行流程；這份重構計畫不改研究門檻。
- 本文件所列 A/B 是本地兩輪靜態自審，不能算獨立代理 review。之後整合的 metrics 與 AxisPositionState 程式切片另有代理 review；review 範圍和結果記於上方進度紀錄，不能倒推成這份計畫文件本身受過獨立審查。

## Historical source and gate snapshot (main `f36526f`, 2026-10-04)

The exact source counts were read with `wc -l` at main commit `f36526f`: `src/gimbalctl/motion.py` 20; `src/gimbalctl/motion_runtime.py` 1,668; `src/gimbalctl/motion_speed_ladder_runtime.py` 4,750; `src/gimbalctl/motion_duration_study_runtime.py` 1,303; and `tools/gimbal_control_api.py` 6,453. The monolithic API still constructs, snapshots, closes, and exposes both legacy study runners through HTTP routes. Both remain active source paths; the speed-ladder fetch tool also consumes its manifest/artifact route, while the duration archive/report reader is a separate offline consumer. Removing the old panel controls did not retire these code paths.

- **Gate 0: source inventory current; live classification incomplete.** This file records source callers, routes, tests, and release closure at `f36526f`, including the production candidate endpoint. Lyra process/runtime identity and live callers have not been read; a source inventory cannot substitute for that check.
- **Gate 1: partial.** Planner types and algorithms are split into domain modules, while `motion.py` remains a 20-line compatibility re-export. Its only direct production imports are `motion_runtime.py:26` and `motion_duration_study_runtime.py:16`; tests still import it in `test_motion_api.py:38`, `test_axis_position_state.py:4`, and `test_coordinated_retarget.py:7`. Migrate the two production imports and decide shim compatibility separately.
- **Gate 2: partial.** Metrics, coordinate/profile helpers, feedback calculations, axis state, coordinated path lifecycle, correlated settle-readback cycles, and trace collaborators have been extracted. `PlannedMotionRuntime` remains 1,668 lines and still owns orchestration, validation, reference/lifecycle state, tick production, feedback integration, and snapshots. The API control loop at `gimbal_control_api.py:2655` still crosses the runtime boundary to send F5 and coordinate feedback. Narrow caller Protocol migration and the broader tick/readback contract remain incomplete; correlated 0x31/0x32 source records do not establish live sample quality.
- **Gate 3: partial.** The camera host adapter is separated, but the 6,453-line API still composes CAN ownership, motor/position controls, legacy research runners, candidate-study service, and HTTP routes. Split core/facade/RPC is not an approved deployment target; its operator `T_ref` path source contract does not change release support.
- **Gate 4: incomplete, with a limited production canary.** Main now wires `/api/experiment/phase1-candidate` through `Phase1CandidateService` (`gimbal_control_api.py:661`, GET/status routes at 5767–5768, POST at 6006). This endpoint accepts one axis/target/`t_ref_seconds`/update rate for a single candidate; `Phase1CandidateOperation` is a 434-line production orchestrator that still accepts `state: Any` and accesses monolithic API state. Its session, routes, service, operation, feedback, cleanup, capture, window, and evidence modules are included in the control-runtime artifact identity and release closure (`gimbal_control_api.py:161–174`, release closure tests `test_gimbal_release.py:326–358`). This is a source/release-supported monolithic canary path, not a full study workflow. `Phase1StudyApplication` still has no production `tools/` caller; rate qualification, repeat/search coordination, multi-case execution, and the integrated append-only study workflow are not connected. No release or Lyra verification is established by this snapshot.
- **Gate 5: incomplete.** The current architecture test guards only domain-to-composition/UI/deployment import direction and reviewed direct `CanOwnerRuntime`/`SlcanBus` construction locations (with selected local-import checks). It does not broadly enforce module responsibility/size or complete caller/RPC/route migration, and does not retire the legacy facade.
- **TODO/04: primitives only.** The `position_stream_*` domain modules are source/test slices; no API/core production consumer, F5 sink, or Phase 3 vision/mobile/joystick adapter was found.

This snapshot is a repository-source audit, not a Lyra runtime/version readback. Historical commit IDs, test counts, and line counts above remain useful only as dated evidence for their original slices. No gate or plan is marked complete by this status refresh.

#### Gate 2 / Gate 4 progress: correlated settle-readback source slice (integrated in main `f36526f`)

- The current worktree adds `MotionFeedbackCycle` and an injected capture adapter for the already-owned monolithic CAN session. Each axis gets a monotonic read-cycle ID and owner instance ID; the dispatcher preserves request-start and receive monotonic timestamps for 0x31 and 0x32 replies. Runtime evidence is bounded and immutable, with explicit complete/partial/failed outcomes. Successful 0x31 settle and 0x32 speed trace rows share the same cycle ID, receive timestamps and sample freshness; incomplete cycles are retained without claiming freshness.
- The adapter is called only from the existing position settle readback path. It does not open another bus, change motor state, or issue motion. Release artifact lists include both new production modules. Offline contract tests feed the emitted trace rows to the existing frozen evidence reducer and confirm a passed motion assessment; this demonstrates schema sufficiency only, not live feedback quality.
- This narrows one Gate 2 tick/readback evidence gap, but Gate 2 remains incomplete: callers/Protocol migration and the broader tick/readback contract remain. Gate 4 also remains incomplete: the later single-candidate API does not connect `Phase1StudyApplication`, rate qualification, `T_ref` search, or the append-only multi-case experiment workflow. No release or Lyra verification occurred for this feedback-cycle slice.
- Excluded follow-up: auto-return capture preflight HTTP 409 currently stringifies `RuntimeError`, discarding the structured per-axis preflight reads/timestamps and creating no failure archive event. That diagnostic contract belongs to TODO/01 capture preflight, not this position settle 0x31/0x32 Phase 1 source slice. A separate change should add a typed preflight failure carrying each axis's original readback, source/monotonic timestamp and failure reason, persist the partial/failure event through the existing append-only capture archive, and return a stable API error code plus structured details. Do not mix its session/API schema with the settle-cycle producer.

## Historical source audit (`fbc9ada`, 2026-10-04)

This section supersedes the `f36526f` inventory above for source facts only. I checked out `fbc9ada448e4d4cc159a56338e414f1becc8bddd`, used `wc -l` for sizes, and traced import/call sites, routes, tests, artifact closure and release policy. Line counts are exact for this snapshot and are diagnostic context, not acceptance thresholds. The earlier f365 records remain historical facts: the monolithic API grew from 6,453 to 6,456 lines; its other previously listed large-file counts did not change.

### Five-file source inventory

| File at `fbc9ada` | Lines | Current responsibility and direct caller | Status / next proof |
|---|---:|---|---|
| `src/gimbalctl/motion.py` | 20 | Compatibility re-export of domain types/planners; production imports remain in `motion_runtime.py` and `motion_duration_study_runtime.py`; tests retain legacy-path checks. | Gate 1 partial. Move the two production imports to owning modules, retain/test shim compatibility until consumer migration is complete. |
| `src/gimbalctl/motion_runtime.py` | 1,668 | `PlannedMotionRuntime` still owns runtime-level validation, reference/lifecycle orchestration, tick output, feedback integration and snapshots. It composes `position_coordinates.py`, `axis_position_state.py`, `position_controller.py`, `position_feedback.py`, metrics and trace collaborators. `tools/gimbal_control_api.py::_motion_control_loop` drives it and performs F5 writes / feedback callbacks. | Gate 2 partial. Need narrow caller contracts and an end-to-end tick/readback contract; do not treat a `step()` unit test or 0x35 telemetry as 0x31 endpoint evidence. |
| `src/gimbalctl/motion_speed_ladder_runtime.py` | 4,750 | Legacy cap-ladder policy/session/archive runner. `ApiState` still constructs, snapshots and closes it; monolithic `Handler` exposes start/status/artifact routes; `tools/gimbal_motion_speed_ladder_fetch.py` consumes its archive routes. | Retired from panel, but not retired in code/API. Remove the hardware runner only after confirming the fetch/archive reader path and preserving its required data contract. |
| `src/gimbalctl/motion_duration_study_runtime.py` | 1,303 | Legacy duration-candidate study runner. `ApiState` still constructs/snapshots/closes it and `Handler` still exposes the legacy endpoints; `tools/motion_duration_study_report.py` plus `src/gimbalctl/motion_study_archive.py` remain offline report/read path. | Legacy policy, not the current `T_ref` study design. Preserve offline reading as needed; remove active motion routes/runner only after the replacement production workflow is wired and verified. |
| `tools/gimbal_control_api.py` | 6,456 | Supported legacy composition root and monolithic HTTP handler; constructs the sole CAN owner, motor/position services, legacy research runners and the single-candidate Phase 1 service. It also owns the live motion loop and routes. | Gate 3 partial. Split API/Core source is still outside supported `apply`; this monolith remains the supported release target. No current Lyra owner is inferred from that source fact. |

### Adjacent production seams and evidence matrix

| Area | Source owner / caller | Evidence present at `fbc9ada` | Still missing |
|---|---|---|---|
| Candidate canary control | `phase1_candidate_control.py` defines `Phase1CandidateControlPort`; `Phase1CandidateOperation` depends on that port; `Phase1CandidateApiAdapter` is the sole explicit adapter to `ApiState`; `ApiState` composes `Phase1CandidateService`; `phase1_candidate_routes.py` serves its GET/status/POST contract. | Typed port, adapter, focused cancellation/control-port tests, and release-closure tests. New candidate modules are included in `CONTROL_RUNTIME_ARTIFACT_PATHS`, local/remote control-runtime artifact lists and runtime identity; release component support still routes through the pinned legacy-owner adapter. | This is one axis/one candidate operation, not the full study application. Code/release closure does not prove a live endpoint or a completed experiment. Obtain exact release receipt and fresh runtime identity for deployment claims; use fresh Encoder/read-cycle evidence for motion claims. |
| Full Phase 1 study | `Phase1StudyApplication` composes `Phase1StudyCoordinator`, rate workflow, `T_ref` search, feedback, cleanup and append-only evidence. Its production `tools/` caller search is empty; references are source definitions/tests. | Domain/application modules and offline test suites; individually classified research source files in release inventory. | Production use-case composition, rate-qualification endpoint/CLI, candidate-port adapters, full-session archive wiring, end-to-end contract and runtime verification. Gate 4 incomplete. |
| Position stream (Phase 2 foundation) | `position_stream_intent`, mailbox, filter and coordinator form a source/test domain cluster. Search finds test callers only. | Typed domain primitives and offline tests; paths classified as `experiment-evidence`. | No production API/core consumer, F5 sink, shared safety arbitration, or vision/mobile/joystick adapter. Do not count manifest classification as runtime support. |
| Architecture guard | `tests/test_architecture_boundaries.py` checks domain-to-composition/UI/deploy import direction and reviewed direct `CanOwnerRuntime` / `SlcanBus` construction sites. | Guarded rules are test-enforced. Release closure tests separately check pinned artifact inventories. | No general responsibility/size rule, full ownership/caller graph assertion, API decomposition gate, or proof that god files cannot grow. Gate 5 incomplete. |

The checked source confirms exactly one production `CanOwnerRuntime` construction in `tools/gimbal_control_api.py` and one `SlcanBus` construction in its lazy bus factory. This supports the repository ownership inventory; the architecture guard and source search do not establish which process currently owns Lyra's serial device. `docs/gimbal-release.md` remains authoritative for what the release CLI can apply: the monolithic control runtime is supported; split API/Core/RPC is not apply-supported. Static systemd units, source modules, hashes and manifest classification cannot override that boundary.

### Deployment and live-state boundary

No saved release manifest or receipt with a verifiable timestamp was present in this worktree, and **no verified current Lyra readback is available to this source audit**. Therefore this source audit makes **no current deployment or live-owner claim** for `fbc9ada`; the prior `f36526f` source snapshot also was not deployment evidence. When a durable receipt is available, record it as a component-scoped control-runtime release (commit, release ID, timestamp, selected component, verifier result) and separately record fresh process identity/status. Neither release artifact closure nor source/test green status proves motor movement, Encoder freshness, or Phase 1 experiment completion.

Gate 0 is updated for repository source, callers, component boundaries and evidence requirements at `fbc9ada`; live runtime classification remains pending fresh readback. Gates 1–5 and the full plans remain open as listed above. This refresh does not move any plan to DONE.

## Historical source audit (`e060a4a`, 2026-10-05)

本節刷新並取代上一個 `fbc9ada` source audit 的目前 caller 判斷；早期 `f36526f`、`fbc9ada` 數字與狀態仍是各自日期的歷史快照。這次只檢查 `e060a4a8f4e7d9ce98f53d2b9fe896ab3f215f05` 的 source、routes、callers、tests 和 release contract；沒有部署、Lyra 讀回或硬體測試。

### Current large-file inventory

| File at `e060a4a` | Lines | Current responsibility / direct production use |
|---|---:|---|
| `tools/gimbal_control_api.py` | 6,701 | Supported monolithic composition root, CAN owner, motor/position loop, research service wiring and HTTP routes. |
| `src/gimbalctl/motion_speed_ladder_runtime.py` | 4,750 | Legacy cap-ladder policy, worker, trace and archive runner, still constructed and exposed by monolithic API. |
| `src/gimbalctl/motion_runtime.py` | 1,674 | Planned position lifecycle/tick/feedback/snapshot runtime, driven by the API loop which still sends F5 commands. |
| `src/gimbalctl/motion_duration_study_runtime.py` | 1,303 | Legacy duration-candidate runner, still constructed and exposed by monolithic API. |
| `src/gimbalctl/gimbal_can.py` | 1,256 | Protocol and SLCAN bus implementation; one approved production constructor path remains in monolithic `ApiState`. |
| `web/gimbal_panel.html` | 3,199 | Large panel entrypoint importing `gimbal_pose_controls.mjs`, `gimbal_control_interlocks.mjs`, and `gimbal_stop_requests.mjs`; these are real partial extractions, while substantial shell/client behavior and cross-module state/event/DOM ownership remain in scope. |
| `src/gimbalctl/phase1_study_application.py` | 425 | Phase 1 session/application used by the rate-only study API. |

These counts are exact for this checked source tree and should be recounted after later changes. They guide responsibility review; no fixed LOC ceiling substitutes for cohesion or callers.

### Reconciled Phase 1 and remaining gates

#### Source wiring status at `e060a4a`

`Phase1StudyService.start(path, stage=...)` supports rate-only and combined rate-then-`T_ref` search. The combined stage injects `Phase1StudyCandidatePort` using the existing study session ID and pinned `CanOwnerBinding`; it does not reserve or pin a second owner. The typed study application remains the sole workflow coordinator and archive lifecycle. Candidate operation results continue through its recorder, including raw F5, Encoder, speed/read-cycle and torque-release evidence. Route and service tests cover stage validation/composition; existing application/coordinator tests cover rate-gated search, shared archive, cancellation and exactly-once cleanup. The runtime artifact identity and ordered release closure include the adapter. This is source/test evidence in the feature worktree only; deployment/readback and all physical rate or motion qualification remain pending.

- **Rate qualification now has a production API caller.** `ApiState` wires `Phase1StudyService` through `Phase1StudyApiAdapter`; `phase1_study_routes.py` exposes `/api/experiment/phase1-rate-study` start/cancel, status, archive and artifact reads. `Phase1StudyService.start()` constructs `Phase1StudyApplication` with `StudyStage.RATE_QUALIFICATION_ONLY` and `candidate_port=None`. This corrects the fbc9ada-era statement that the application had no production caller. It proves source composition only, not deployment or an experiment result.
- **Bounded `T_ref` search is still a separate missing production stage.** The rate-only session qualifies the update rate using its internally computed planner start scale and records rate-trial acceptance, cleanup and append-only evidence; it does not accept or search operator `T_ref` candidates. `phase1_study_tref_search.py` is present as source, but `Phase1StudyService.start()` fixes `StudyStage.RATE_QUALIFICATION_ONLY` and passes `candidate_port=None`; the route start schema accepts waypoints and torque-release acknowledgement, not a study stage or candidate-search request. `/api/experiment/phase1-candidate` is a distinct one-axis, one-target candidate canary with a requested `t_ref_seconds` and update rate. Remaining Gate 4 work is an explicit combined-stage request contract, production candidate-port wiring, selected-rate bounded search/repeatability acceptance, and archiving/replaying those candidate results within the production session. Do not describe either existing endpoint as the full Phase 1 workflow.
- **Legacy runner retirement is still open.** The API continues to construct the duration-study and speed-ladder runtimes and retains their HTTP start/status/manifest/artifact routes. The speed-ladder fetch tool consumes its archive API; duration report/reader tools still consume the historical schema. Gate 4 must map active execution callers separately from offline archive readers, remove or disable old hardware execution through a deliberate compatibility change, and preserve any required read-only archive interpretation.
- **Phase 2 still lacks a production stream sink.** `position_stream_*` are domain/test modules; no production API/core caller feeds filtered latest-wins output into F5 through the sole owner. Gate 04 requires a typed stream use case, owner-bound sink, safety/expiry/handoff behavior, and end-to-end tests before source adapters. Vision/mobile/joystick adapters remain later work against the same contract.
- **Architecture guard remains narrow.** `tests/test_architecture_boundaries.py` checks forbidden dependency direction from `src/gimbalctl/` and reviewed direct CAN-owner/SLCAN construction sites, including selected local import patterns. It does not enforce complete ownership/caller boundaries, API responsibility decomposition, module-size trend, legacy facade removal, or general protection against god-file growth. Gate 5 remains incomplete; add guards only around stable responsibility contracts with production evidence to assert.

The current supported release target remains the legacy monolith; split API/core/RPC source and artifact closure do not change its deploy-unsupported status. Treat every deployment, live CAN-owner, Encoder-quality, and motor-motion statement as unverified unless backed by a fresh component receipt/readback or experiment evidence.

## Historical feature-worktree source status (`2a18b06` base, 2026-10-05)

The Phase 1 start contract now accepts `stage=rate_qualification_only` (default) or `stage=rate_and_t_ref_search`. For the combined stage, the service creates the candidate adapter from its existing lease, owner binding, session ID, and path. The coordinator only invokes the bounded `T_ref` workflow after rate qualification succeeds; both operations record into one application archive and use one cancel/finalization/cleanup path. Candidate evidence remains in the application recorder and includes raw trace families and per-axis torque-release evidence. Focused route, service, coordinator, application, candidate-port, and release-closure checks passed in this feature worktree. The ordered control-runtime artifact inventory, API identity, and pinned deploy-engine digest are updated here; main integration, supported deployment/readback, and all physical qualification remain pending. Historical `e060a4a` rows above retain the state of that earlier source snapshot.

## Historical source and Lyra readback (`d252fbb`, 2026-10-05)

This section supersedes the `e060a4a` main snapshot and the later feature-worktree-only status above. Source counts were recalculated from the `d252fbb` checkout. Deployment facts below come from the fresh Lyra verify/status readback for this commit; they describe that readback only and do not imply a motor experiment.

The supported monolithic control runtime is deployed from source commit `d252fbb`, release ID prefix `3d5dff4b…`. Fresh verify/status reports API commit `d252fbb`, 86/86 artifacts matching, health `ok`, GPIO17 `LOW`, and CAN/motor commands `false`. The combined Phase 1 study stage is therefore deployed, while physical movement, rate qualification and `T_ref` search remain unperformed.

### Current large-file and Phase 1 seam inventory

| File at `d252fbb` | Lines | Current responsibility / status |
|---|---:|---|
| `tools/gimbal_control_api.py` | 6,702 | Supported monolithic composition root, sole CAN owner, motion loop, study wiring and HTTP routes. |
| `src/gimbalctl/motion_speed_ladder_runtime.py` | 4,750 | Legacy cap-ladder policy, worker, trace and archive runner; still constructed and exposed by the API. |
| `src/gimbalctl/motion_runtime.py` | 1,674 | Position validation, lifecycle, tick, feedback and snapshots; API loop still owns F5 writes/read scheduling. |
| `src/gimbalctl/motion_duration_study_runtime.py` | 1,303 | Legacy duration-candidate runner; still constructed and exposed by the API. |
| `src/gimbalctl/gimbal_can.py` | 1,256 | SERVO42D/SLCAN implementation behind the single owner. |
| `src/gimbalctl/axis_position_state.py` | 484 | Per-axis reference and position-state transitions. |
| `src/gimbalctl/position_controller.py` | 518 | Coupled position target and setpoint lifecycle; inspect cohesion and ownership, not a numeric size threshold. |
| `src/gimbalctl/coordinated_path_planning.py` | 183 | Coordinated path planning collaborator. |
| `src/gimbalctl/phase1_study_application.py` | 426 | Study sequencing, cancellation, evidence recorder and one-session archive lifecycle. |
| `tools/phase1_study_service.py` | 398 | Reserves one study session and pins its owner; defaults to rate-only or composes the combined stage. |
| `tools/phase1_rate_trial_operation.py` | 447 | Performs one rate/candidate trial lifecycle, evidence capture and controlled cleanup. |
| `tools/phase1_study_candidate_port.py` | 139 | Adapts candidates to the existing study reservation/binding/session. |
| `tools/phase1_candidate_operation.py` | 412 | Separate single-candidate canary path, not the combined multi-candidate study. |

Line count is review evidence, not a gate. The very large API and legacy runners contain distinct service, policy, transport and archive change reasons and remain priority ownership work. Smaller modules can still be tightly coupled; `position_controller.py` at 518 lines should be split only if state ownership and an independently testable responsibility justify it. The 200–300 LOC range is a useful design target for cohesive, independently changing modules, not a hard limit.

### Reconciled gates

| Gate | Current state at `d252fbb` | Still required |
|---|---|---|
| 0 — source, release and owner inventory | Source commit and deployed runtime are aligned at the reported fresh readback; 86/86 artifacts match and the single supported owner is the monolithic API. GPIO17 was low and CAN/motor commands were false. | Re-read for any later deployment or hardware claim; this snapshot does not qualify motion or feedback. |
| 1 — planner module ownership | Planner math is split into domain modules; `motion.py` remains a 20-line compatibility shim with production imports still to migrate. | Move production callers to owning modules, preserve public compatibility where needed, and verify import contracts. |
| 2 — runtime and feedback boundary | Axis state, position controller, feedback, trace and correlated read-cycle collaborators exist. `motion_runtime.py` remains 1,674 lines, and the monolith still schedules ticks, sends F5 and coordinates readback. | Narrow caller/Protocol boundaries and verify the broader tick/write/readback contract; hardware freshness requires real measurements. |
| 3 — API and service ownership | The monolithic API is still the supported release and CAN owner; the split API/core/RPC target remains apply-unsupported. | Continue extracting cohesive service and route responsibilities without changing owner; separately design and qualify any future split-owner handoff. |
| 4 — study workflow and legacy runner retirement | **舊 runner 退役已完成並發布（2026-10-05，source `79746c9`）**：speed-ladder 與 duration-study 硬體 runner、其 API 回呼／owner mode 已移除；兩者 base／status／POST 回 `410 study_retired`（replacement `/api/experiment/phase1-rate-study`），舊 session 的 manifest／artifact 由唯讀 archive reader 服務。Lyra control-runtime 與 IMU observer 已各自走正式 adapter 並讀回（見本文末「Legacy runner 退役完成紀錄」）。rate-only 與 `rate_and_t_ref_search` workflow 共用 reservation、owner binding、session/archive 並已部署；Auto-return refusal evidence 曾在 Lyra 真實觸發並讀回，細節見 TODO/01。 | 退役的程式與發布已無待辦；仍未完成：操作員機械淨空確認及監督 torque-release canary 尚無新證據；Phase 1 polling/回授、更新率及 `T_ref` 實機 qualification 未完成（歸 TODO/02）。拒絕路徑測試不等同 Encoder capture。 |
| 5 — boundary and god-file guard | Import direction and reviewed CAN constructor locations are tested. | Add responsibility/caller ownership checks around stable boundaries; retire legacy facade only after all callers and supported release paths migrate. |

### Evidence boundary and completion status

The readback proves the named release, process identity, artifact match and reported idle/safety state at that time. `CAN/motor commands=false` means no such command was active in that readback; it is not movement or encoder evidence. No Phase 1 motion, update-rate qualification, bounded search, repeatability result or physical stop-quality acceptance had been recorded by this status update. Gate 4 and the overall TODO remained open, and nothing here was moved to DONE.

## Gate 4 progress: retire the speed-cap ladder execution surface

### Reference inventory and compatibility decision

- **Motion producer:** the sole old production execution path was `ApiState` in `tools/gimbal_control_api.py`, which constructed `MotionSpeedLadderRuntime` and injected motion callbacks into the already-owned `motion_runtime`/monolithic CAN owner. The POST `/api/experiment/motion-speed-ladder` start/cancel endpoint and GET base/status endpoint exposed that runner. Manual stop dispatch, power-off preparation and shutdown also held runtime references; all are removed. The standalone 4,750-line runner, its handoff/emergency-stop tests, and obsolete speed-ladder-specific preflight/monitor adapters are removed. The unrelated Sine Matrix and Phase 1/T_ref routes are unchanged.
- **Shared duration-study adapters:** the old ladder callback names had also been injected into the duration-study runner. That runner is now retired too (TODO/07 step 3): its callbacks, the `motion_duration_study` owner mode, the encoder-trace capture gate and the F5 cap helper `f5_speed_scale.py` are removed. The earlier branch commit had wired the constructor to `_motion_study_*` callbacks that did not exist (a startup `AttributeError`); removing the runner fixed it, and `test_api_state_init_only_references_defined_private_members` now guards that class of bug.
- **Historical readers:** the independent `MotionSpeedLadderArchiveReader` remains the only runtime module with ladder-specific archive access. GET `/api/experiment/motion-speed-ladder/manifest` and `/artifact` remain read-only and resolve through its finalized-manifest allowlist. `gimbal_motion_speed_ladder_fetch.py`, its report formats, and existing ignored `experiments/` data are retained. No experiment data is deleted, rewritten, or migrated.
- **Observer:** the IMU observer's capture-owner handshake previously treated an active speed-ladder snapshot as permission to create a new `imu.jsonl`. Since there is no longer a producer that can create such an active session, that live capture owner is removed; Sine Matrix capture still works. Existing IMU files and historical records remain untouched and readable as files.
- **Release / identity:** the control-runtime identity and exact transfer closure exclude the deleted runner and include the archive reader plus `f5_speed_scale.py`. The release apply/runtime safety checks no longer wait on a speed-ladder-idle field that is no longer produced. Observer source is part of its existing observer release component; no systemd unit or new CAN owner was added. Superseded: both components were later released (see the completion record at the end of this document).

### Acceptance state

Rebased source commit `2eaa6cb` (base `7b98394`) passes the focused retirement/API/archive/release suite (263 tests), full suite (1,560 tests), Ruff, and `git diff --check`. The API tests verify old execution/status routes return 404 without invoking owner callbacks and legacy manifest/artifact reads still return archived bytes. Release tests verify the removed runner is absent while its archive reader and duration compatibility helper are present in every exact closure; runtime-status helper pin now matches the checked-in helper SHA-256. No independent review, deployment, runtime readback, CAN activity, capture, or hardware movement has occurred in this worktree. The source change touches the `gimbal-control-runtime` and `imu-observer` release components; they still require main integration, review, separate supported releases, and live readback. This closes only Gate 4 item 1 (obsolete cap-ladder execution retirement); Gate 4 still needs the complete Phase 1 study workflow and real hardware qualification/search, and TODO/06 remains open.

## Historical source and Lyra readback (`c26fd35`, 2026-10-05)

This section superseded the d252fbb current snapshot at the time it was recorded. The source counts below were recalculated from `c26fd35` with `wc -l`; deployment fields are from that fresh Lyra verify/status readback. A later `7e44f4a` release and Gate 1 acceptance are recorded at the end of this document.

The supported monolithic control runtime is deployed from source/API commit `c26fd35`, release ID `29e78ebd669cc2b70c175935dad2e6ceeabdf61106068e4c4598c966f044db17`. Fresh verify/status reports 87/87 artifacts matching, health `ok`, API active, panel active/restored, GPIO17 `LOW`, experiment idle and no CAN/motor commands. No capture/preflight failure was triggered, no polling/auto-return rate capture occurred, and no motor movement occurred. The readback establishes deployment and reported runtime state, not motion or Encoder qualification.

### Current source inventory at `c26fd35`

| File at `c26fd35` | Lines | Responsibility / status |
|---|---:|---|
| `tools/gimbal_control_api.py` | 6,721 | Supported monolithic composition root, sole CAN owner, motion loop, study wiring and HTTP routes. |
| `src/gimbalctl/motion_speed_ladder_runtime.py` | 4,750 | Legacy cap-ladder policy, worker, trace and archive runner; still constructed and exposed by the API. |
| `src/gimbalctl/motion_runtime.py` | 1,674 | Position validation, lifecycle, tick, feedback and snapshots; API loop still owns F5 writes/read scheduling. |
| `src/gimbalctl/motion_duration_study_runtime.py` | 1,303 | Legacy duration-candidate runner; still constructed and exposed by the API. |
| `src/gimbalctl/auto_return_encoder_capture.py` | 792 | Stationary auto-return capture lifecycle and admission checks. |
| `src/gimbalctl/gimbal_can.py` | 1,256 | SERVO42D/SLCAN implementation behind the single owner. |
| `web/gimbal_panel.html` | 3,199 | Panel entrypoint with three extracted modules; substantial shell/client and cross-module state/event/DOM ownership remain. |
| `src/gimbalctl/axis_position_state.py` | 484 | Per-axis reference and position-state transitions. |
| `src/gimbalctl/position_controller.py` | 518 | Coupled position target and setpoint lifecycle; inspect cohesion and ownership, not a numeric size threshold. |
| `src/gimbalctl/coordinated_path_planning.py` | 183 | Coordinated path planning collaborator. |
| `src/gimbalctl/phase1_study_application.py` | 426 | Study sequencing, cancellation, evidence recorder and one-session archive lifecycle. |
| `tools/phase1_study_service.py` | 398 | Reserves one study session and pins its owner; defaults to rate-only or composes the combined stage. |
| `tools/phase1_rate_trial_operation.py` | 447 | Performs one rate/candidate trial lifecycle, evidence capture and controlled cleanup. |
| `tools/phase1_study_candidate_port.py` | 139 | Adapts candidates to the existing study reservation/binding/session. |
| `tools/phase1_candidate_operation.py` | 412 | Separate single-candidate canary path, not the combined multi-candidate study. |
| `tools/phase1_study_api_adapter.py` | 67 | Study-port composition adapter into the legacy API state. |
| `src/gimbalctl/stationary_capture_preflight_evidence.py` | 303 | Typed v2 refusal-evidence schema, stable failure codes and immutable standalone record. |
| `src/gimbalctl/stationary_capture_preflight_probe.py` | 186 | Owner-bound per-axis status reads with source and UTC/monotonic timing, preserving partial failures. |

LOC is a responsibility-review signal, not a pass/fail threshold. A 200–300 LOC module can be healthier when it owns one independently changing responsibility; splitting a cohesive state machine solely to hit that range would add indirection. `position_controller.py` at 518 lines still warrants review by its state and caller boundaries, not a line-count-only split.

### Reconciled gates at `c26fd35`

| Gate | Current state | Still required |
|---|---|---|
| 0 — source, release and owner inventory | `c26fd35` source/API identity is aligned in the reported readback; 87/87 artifacts match, health is `ok`, API/panel are active, experiment is idle, GPIO17 is low, and no CAN/motor commands were active. | Re-read before any later deployment or hardware claim; this is not movement/feedback evidence. |
| 1 — planner module ownership | Planner math is split into domain modules; `motion.py` remains a 20-line compatibility shim with production imports still to migrate. | Move production callers to owning modules, preserve public compatibility where needed, and verify import contracts. |
| 2 — runtime and feedback boundary | Axis state, position controller, feedback, trace and correlated read-cycle collaborators exist. `motion_runtime.py` remains 1,674 lines, and the monolith still schedules ticks, sends F5 and coordinates readback. | Narrow caller/Protocol boundaries and verify the broader tick/write/readback contract; hardware freshness requires real measurements. |
| 3 — API and service ownership | The monolithic API is still the supported release and CAN owner; split API/core/RPC remains apply-unsupported. | Continue extracting cohesive service and route responsibilities without changing owner; separately design and qualify any future split-owner handoff. |
| 4 — study workflow and legacy runner retirement | Optional `rate_qualification_only` (default for old requests) and `rate_and_t_ref_search` share one reservation, pinned owner binding, study session and archive; both are deployed. The v2 auto-return preflight refusal record is also in this release. | Exercise the preflight evidence path, complete operator clearance/canary and actual Phase 1 qualification/search, then map old archive consumers before retiring hardware runners. Overall Phase 1 acceptance remains open. |
| 5 — boundary and god-file guard | Import direction and reviewed CAN constructor locations are tested. | Add responsibility/caller ownership checks around stable boundaries; migrate the legacy facade only after all callers and supported release paths move. |

That readback contained no hardware capture or movement result. Gate 4 and the overall TODO remained open; that status sync did not move any plan to DONE.

## Gate 1 acceptance and Lyra readback (`7e44f4a`)

The production callers in `motion_runtime.py` and `motion_duration_study_runtime.py` now import from their owning planner modules; production code no longer imports through `motion.py`. The 20-line `motion.py` compatibility re-export remains, and legacy-import tests remain in place. Full `uv run pytest -q` passed (1,536 tests); Ruff and `git diff --check` passed. TODO/06 Gate 1 is complete for planner caller ownership, compatibility and release verification. Gates 2–5 and TODO/06 as a whole remain open.

The `gimbal-control-runtime` release from main source commit `7e44f4add4432c566a5dc417ce8e2ad653d30b33` has release ID `63bbf4bdad4468e773d3130f7b8b1dba560c338941aa235809b020a3491e42ed`. Release verification passed with 87/87 artifact hashes matching. The Lyra status readback at `2026-10-04T21:44:23Z` confirmed source/resolved-source consistency, healthy/active API and active/restored panel. GPIO17 physical readback was LOW; both axes were offline, the experiment idle, no speed leases active, and no CAN/motor commands active. No motor or Encoder experiment was performed. Evidence receipts on this host: `/tmp/gimbal-gate1-release-receipt.json`, `/tmp/gimbal-gate1-verify.json`, and `/tmp/gimbal-gate1-preflight.json`. This runtime readback is not movement, Encoder-quality, or Phase 1 acceptance evidence; no plan was moved to DONE.

## Recorded TODO/01 TX arbitration software release (`6891699`, 2026-10-04)

The existing bounded `CanTxScheduler` now arbitrates actual auto-return `0x01` configure/disable writes alongside F5 and discardable polling: strict priority is F5 > `0x01` > polling. ACK waiting remains outside the physical TX slot, and one absolute monotonic deadline reaches the SLCAN transport. Existing ACK, quarantine and uncertain-cleanup behavior is retained. This is a cohesive change within the existing scheduler/transport seam; it adds no new module, endpoint/schema, or CAN owner. The source commit is `68916994b7fab1c5b7fb36d004bb314d594b80e0`; full `uv run pytest -q` passed (1,540 tests), Ruff and `git diff --check` passed, and independent review found no P1/P2 issues.

The control-runtime release `1e56d442e9ec5372692c72c6ebe6cb1bbc9af460c1a5f22c2c3374edb108867b` passed verification with 87/87 hashes matching. Fresh Lyra status at `2026-10-04T22:04:37Z` reported source `6891699`, healthy/active API, active/restored panel, GPIO17 physically LOW, experiment idle, and no leases or CAN/motor commands. Direct API readback was `ok`; both axes were offline because motor power was off, encoder feedback `not_started`, and CAN transport `not_required`. Evidence: `/tmp/gimbal-auto-return-arbitration-release-receipt.json`, `/tmp/gimbal-auto-return-arbitration-verify.json`, `/tmp/gimbal-auto-return-arbitration-preflight.json`.

This closes only the source/test/release/readback node for scheduling `0x01` writes. It does not verify polling or auto-return captures, Encoder rate/freshness, dynamic F5/RX coexistence, or movement. TODO/01 remains open for those measurements, and no Gate 2–5 or overall TODO/06 plan is completed or moved to DONE by this release.

## Gate 3 progress: ControlEventJournal extraction (`8edadb2`, 2026-10-04)

`tools/control_event_journal.py` now owns the event sequence/history and JSONL persistence mechanics. `ApiState` keeps event meaning, GPIO semantics and the existing response schema, and remains the supported composition root and sole CAN owner. This is a focused collaborator extraction: it adds no CAN owner and changes no motor command behavior.

At main source `8edadb2d93e27d57714e3b121faab24a94ee0db7`, full `uv run pytest -q` passed (1,548 tests in 69.58s). A custom session-finish thread inventory exited 0 with only `MainThread`; Ruff and `git diff --check` passed. Independent review approved with no P1/P2 findings. The bounded journal compacts after `max_bytes` and keeps at most the most recent 256 rows; this is not a strict hard byte ceiling and is recorded as a P3 limitation.

The official Lyra `gimbal-control-runtime` release `00d1404c71b257752a8573a61ecf3ff95d9b67fe3101fbe4eadfe0c464d20adf`, created at `2026-10-04T22:40:19Z`, passed verification with 89/89 artifact hashes. `tools/control_event_journal.py` was included with SHA-256 `38876b7d41b5c079109e1214cd11ce904abe2549b184363cea4802dc99d66ac1`. API PID `684333` / instance `0a71812ad00b4d43bd68b2b414a14809` was active; the panel was active/restored. Post-release capture status was idle, GPIO17 physical LOW and unchanged, experiment idle, CAN `not_required`, Encoder feedback `not_started`, with no CAN/motor commands and no movement or Encoder experiment.

This closes the event-journal extraction's source/test/review/release/idle-readback node only. It does not validate active-capture event durability or complete Gate 3. The remaining API/service/route decomposition, Phase 1 evidence integration and legacy runner retirement remain open; TODO/06 as a whole and the overall roadmap are not complete and nothing is moved to DONE.

## Gate 3 progress: MotorPowerService extraction (`cf4ebc6`)

`tools/motor_power_service.py` now owns the explicit GPIO17 power-transition sequence. Its injected ports preserve the monolithic API as composition root and sole CAN owner while the service coordinates capture admission, manual power-off confirmation, Phase 1 cancellation/cleanup, best-effort CAN cleanup, GPIO/event publication, and post-power-on auto-return reconciliation. Existing API behavior/schema remains the facade contract; this extraction adds no owner or alternate hardware path.

The source extraction commit was `0bf6e4da46bbe7233532114b17c716a16795cc26`. Its first full pytest run exposed two stale runtime-status helper-pin failures; follow-up commit `cf4ebc663b7142c31203e64b5d5f365797ca5ad4` repaired the pin. The final range has 122 targeted tests passed and 1,554 full-suite tests passed in 68.59s; Ruff and `git diff --check` passed. Independent review of the final range approved with no issue.

The official `gimbal-control-runtime` release `928a073d6c69d993e7464a438be7cf55dbe94dd845e30146fb3cef2133adea50` used source `cf4ebc6` and passed verification. The deployed service hash is `b72c0daf064dffe94a85f32df35b37299ebb2147749f9f9aee463cfe42fb3469`; API PID `745669` / instance `97207ef04eaf44038b7058fb46468610` was active, with panel active before and after release. GPIO17 physical state remained LOW across the release; experiment idle, CAN `not_required`, Encoder feedback `not_started`, and no CAN/motor commands or motion were observed.

This accepts the power-transition service source/test/review/release/idle-readback node only. No real power transition or motion test was run. Gate 3 remains partial: position and other service/route decomposition, Phase 1 evidence wiring, and legacy runner retirement remain open; TODO/06 and the overall plan are not complete and nothing is moved to DONE.

## Gate 3 progress: CAN bus session lifecycle extraction (`52e4bf7`)

`tools/can_bus_session.py` owns the unique persistent SLCAN bus / `CanOwnerRuntime` lifecycle, including opening or reusing the session, powered-state auto-return reconciliation, and owner-before-bus close ordering. The `ApiState` monolith remains the only composition root; its hardware adapters now use a current-owner accessor rather than constructing or independently locating another owner. `io_lock` serialization, shutdown reaper, admission and retry remain API responsibilities, keeping lifecycle ownership separate from concurrency/shutdown orchestration.

At source `52e4bf7b01e79e83fc3972fe8b090ae6397b35ac`, full `uv run pytest -q` passed (1,564 tests in 67.70s); Ruff and cached diff check passed, and independent review approved with no issue. The official `gimbal-control-runtime` release `d0ee42ef26dccc52a7c5bb7a40f10dcba803b54348a2d5912264f1badb838ce7` used source `52e4bf7` and passed verification. `tools/can_bus_session.py` artifact SHA-256: `0fa0c18cc92010874939e5c0771e0755870b2be27dbac5adda3c9c39a44e66ac`. API PID `806071` / instance `1292932f036e4f53b30933bfa7761f50` was active; panel active. GPIO17 physical LOW before and after, experiment idle, CAN `not_required`, Encoder `not_started`; no CAN/motor commands, motion or capture.

This records the software lifecycle extraction and safe idle deployment readback only. It does not show a powered reconciliation, active CAN RX/TX operation, or hardware capture. TODO/01 and Gate 3 remain open for live Encoder/CAN validation and the remaining API/service/route boundaries; TODO/06 and the overall roadmap are not complete and nothing moves to DONE.

## Gate 3 progress: EncoderCaptureCoordinator extraction (`359afd8`)

`tools/encoder_capture_coordinator.py` separates cross-mode capture lifecycle from the polling and auto-return capture engines. It owns the shared reservation and start/finalize/cancel coordination, stop/shutdown cleanup handoff, and fail-closed owner-close decision. The owner stays open until worker completion, archive sealing and (for auto-return) disable acknowledgement are confirmed. The monolithic API remains the composition root and retains sole CAN-owner construction; coordinator does not perform sampling or create an owner.

Source `359afd881eb5aabedd1ca9b1f2486bcc00069666` passed the full test suite (1,583 passed) and independent review approved. Lyra `gimbal-control-runtime` release `d7f732f084ca509293de40d4a5e9c91e527db16c4613868b0b9bb3c2691ef530` passed verification with runtime source identity matching the commit. GPIO17 was physically confirmed LOW during deployment; no CAN/motor commands were sent.

This closes only the source/test/review/release lifecycle-coordination node. No polling or auto-return rate, CAN sampling, capture hardware qualification, or motor motion was tested. TODO/01 and Gate 3 remain open; TODO/06 and the overall plan are not complete and nothing moves to DONE.

## Gate 3 progress: PositionControlService extraction (`18828f3`)

`tools/position_control_service.py` separates operator position admission/orchestration from the monolithic API handler. It coordinates static position targets, coupled waypoints, `T_ref` paths and position update-rate requests via narrow ports. `ApiState` retains locks, CAN-enabled cache, leases/event journal and owner composition; planner math and F5 transmission remain with their existing owners.

At source `18828f3f867b70354b3acac037ff198a3240718a`, full tests passed (1,590), Ruff and diff check passed, and independent review approved. Lyra release `50ea5f59118a8f0f611ebd327af8ed7b3420358dd326e313ecc0f987935ec006` verified with running source identity matched, API active/healthy, and zero artifact differences. GPIO17 was physically LOW and no CAN/motor commands were sent.

This is source/review/test/release/idle-readback evidence only; no motion, capture, or feedback measurement occurred. Gate 3 remains open for remaining service/API responsibility boundaries, and TODO/06 and the overall TODO are not complete or moved to DONE.

## Gate 3 progress: SpeedLeaseRegistry extraction (`f2d4345`)

`tools/speed_lease_registry.py` centralizes per-axis F6 manual-speed lease generation, expiry, heartbeat and guarded-clear state. It does not own command execution: the F6 CAN transaction, `speed_rpm` contract and motor protocol are unchanged, and the registry itself sends no CAN.

At source `f2d43450c8a8fe09e6d8e288c88b6c9980686f3a`, full tests passed (1,597), Ruff and diff check passed, and independent review approved. Lyra release `383423609986c3d2f6b6e6540c1f722b732eb5107e7dd55d5585dec75a6362d1` verified with matching runtime source, active/healthy API and zero artifact differences. GPIO17 was physically LOW; no CAN/motor commands were issued.

This establishes only a software lease-registry milestone. No motor operation or Phase 0 hardware experiment ran; Phase 0 remains incomplete and no TODO moves to DONE.

## 歷史狀態整合（main `6e76721`；Lyra readback 2026-10-05T03:08:32Z）

本段只描述該 source/readback 時點，不是目前 source 或 live runtime 狀態；其後 main 已前進，這次沒有重讀 Lyra。當時 control runtime `e8521ca` 與 panel `3fb1fb9` 均 healthy/active、各自 artifact 差異為 0。GPIO17 為 LOW、兩軸 offline、experiment idle；沒有 Encoder capture 或 motor movement。這只是部署與閒置狀態讀回。

| Gate | 該次 source/readback 時的判定 | 尚需完成 |
|---|---|---|
| 0 — source/release/owner inventory | 本次 source 與 Lyra runtime identity 對應；主 CAN owner 仍為 legacy monolith。 | 後續每個 release/硬體試驗仍需新的 status readback；閒置 readback 不算功能驗收。 |
| 1 — planner module ownership | **完成**：production callers 已改由 owning planner modules import；`motion.py` 20 行相容 shim 保留，驗證與 release/readback 見 `7e44f4a` 段。 | 此 Gate 無其他要求；TODO/06 仍因其他 Gate 未完而保持 TODO。 |
| 2 — runtime/feedback boundary | **部分完成**：position/controller/feedback/trace/read-cycle 等切片及 source tests 已存在；PositionControlService 已抽離部分 operator orchestration。 | caller/tick/readback 窄契約、Phase 1 evidence reducer/session 整合，以及實際 0x31/Encoder freshness 與運動期 feedback 證據。 |
| 3 — API/service ownership | **部分完成**：ControlEventJournal、MotorPowerService、CAN session lifecycle、EncoderCaptureCoordinator、PositionControlService、SpeedLeaseRegistry 已各自有 source/test/review/release/idle-readback 節點。 | 這些都是局部抽取，不能合稱 Gate 3 完成；剩餘 API/route/service 邊界、caller ownership、研究 evidence wiring 仍待整理。legacy monolith 仍是受支援的唯一 CAN owner/release target。 |
| 4 — study workflow and legacy runner retirement | **部分完成**：rate-only 與 `rate_and_t_ref_search` workflow 共用 reservation、owner binding、session/archive 並已部署。Auto-return refusal evidence 路徑也曾在 Lyra 真實觸發並讀回，細節見 TODO/01。speed-ladder execution producer/route 與 observer capture producer 退休已整合進 main（source/test-only，尚未部署），保留舊 archive read/fetch。 | 退休變更的 control-runtime + IMU observer 發布讀回；舊 duration-study runner 退役（見 TODO/07）；操作員機械淨空確認及監督 torque-release canary 尚無新證據；Phase 1 polling/回授、更新率及 `T_ref` 實機 qualification 未完成。拒絕路徑測試不等同 Encoder capture。 |
| 5 — boundary/god-file guard | **部分完成**：除既有 import/CAN constructor guard 外，測試現在要求 `CanBusSessionService` 只在 `ApiState.__init__` 建構一次（main `6e76721`）。 | 仍需為更多經 review 的 owner/caller seams 加行為導向 guard，覆蓋 API decomposition；不得只加行數上限或僅以搬檔算完成。 |

下游依賴維持：Phase 2 可先推進不接硬體的 domain/contract 離線工作；production F5 sink 接線和串流實機驗收須等 Phase 1 硬體 qualification。Phase 3 adapters 等 Phase 2 共用 contract 與 sink 驗收後再接入。Phase 1 clearance/canary 尚未確認，因此不得從本次閒置 runtime status 推定可以開始運動。TODO/06、TODO/01、TODO/02、TODO/04、TODO/05 均仍未完整完成，沒有任何一份應移入 DONE。

## Gate 4 progress: legacy archive read boundary

`MotionSpeedLadderArchiveReader` now owns session-directory resolution, finalized manifest reads, and manifest-allowlisted artifact path validation. It has no CAN, motor, experiment lifecycle, or runner dependency. The legacy runtime delegates its existing archive methods to this reader, preserving the current manifest/artifact response contract while creating a tested seam for retiring the obsolete speed-cap execution path. The production release closure and runtime-status artifact inventory include the new module; their source pins were updated to exact reviewed bytes.

The focused archive/runtime tests passed (71), release/runtime-status tests passed (122), the full suite passed (1,614), Ruff passed, and `git diff --check` passed. Independent review approved with no findings. Commit `e8521ca6f6139ef83f2b786ae4b7facffc2e5d80` was released through the supported monolithic control-runtime adapter as release `da8161a94845306f79935bc13a3cdbe65266e0f7a86bb0acab05509b62d10cdd`; apply and component verifier passed. Fresh Lyra status at `2026-10-05T02:48:21Z` reports source/process commit `e8521ca`, API healthy/active (PID `1215435`), 96/96 runtime artifacts matching, and panel healthy/active. API readback reports GPIO17 LOW, both axes offline with motor power off, experiment idle, and CAN `not_required`; release receipt confirms no CAN/motor commands and GPIO17 unchanged. No capture or movement was performed. **This does not disable or remove the old speed-ladder runner, entrypoints, or archive API, and does not constitute Gate 4 or TODO/06 completion.** Existing ignored `experiments/` data was not modified.

### Transition safety follow-up (2026-10-05)

The retirement change rebases onto the panel release node and keeps the retired ladder out of runtime/post-release checks. Upgrade preflight now has a transition-only compatibility gate: a legacy API that still reports `motion_speed_ladder` must be terminal before the service is replaced, while already-retired runtimes may omit the field. The check fails closed on malformed or unknown reported state. Archive manifest/artifact GET and fetch/report remain read-only; historical session data is untouched. Do not deploy until independent review and main integration.

## Gate 5 progress: CAN session construction ownership guard (`6e76721`, 2026-10-05)

`tests/test_architecture_boundaries.py` now recognizes `CanBusSessionService` as a CAN-owner lifecycle constructor and asserts that its single production construction site remains `ApiState.__init__`. This complements the exact `CanOwnerRuntime` and `SlcanBus` constructor allowlists; it prevents the API from accidentally creating multiple bus-session services. It changes no runtime code and has no deployment target.

The focused architecture suite passed (8 tests), Ruff on the changed test passed, and `git diff --check` passed. Commit `6e76721bd9a6fd0d8f76a25c52c1e83f616b961e` was rebased (no-op) onto current main and fast-forward integrated. The guard is deliberately specific and does not claim to trace indirect/dynamic factories or complete Gate 5. Gate 5, TODO/06 and the overall plan remain open.

## Source audit through main `9d629c4` (2026-10-05)

Since the `6e76721` gate snapshot, main added the offline Phase 2 F5 target mapper (`3a9e5d9`) and further panel boundaries, including `gimbal_telemetry_history.mjs` (`78395e3`). These are source milestones; the F5 mapper has no production consumer or owner-bound sink, and panel extraction does not complete TODO/05. A line-count check at this source snapshot reports `motion_runtime.py` 1,671 lines, `motion_duration_study_runtime.py` 1,304, `motion_speed_ladder_runtime.py` 4,701, `gimbal_control_api.py` 6,297, and `gimbal_panel.html` 2,456. Counts are review clues, not completion criteria. Main still contains the speed-ladder execution API and its runtime references.

Superseded (2026-10-05): the `codex/retire-speed-ladder` commits were cherry-picked onto main (one pin conflict resolved), the duration-study runner was retired afterwards, both were released and read back on Lyra, and the branch was deleted. See the completion record below.

## Legacy runner 退役完成紀錄（2026-10-05）

- **Source（main）：** `56a6190`／`9ade511`／`8ac0b11`（speed-ladder，取自 `codex/retire-speed-ladder`）、`51f7114`（duration-study 退役，新增唯讀 `MotionDurationStudyArchiveReader`、`410 study_retired` 路由、legacy 升級守門 `motion_duration_study_idle`）、`bc32d25` 與 `79746c9`（release 工具：被退役的 runner 路徑保持分類為 control-runtime 刪除，引擎於 apply 時刪除這兩個舊檔，引擎內容釘選已更新）。完整測試 1,789 項通過、`uv run ruff check .` 與 `git diff --check` 乾淨。
- **Lyra 發布：** control-runtime（release `c9b7eab5c155`，source `79746c9`）preflight 23/23、apply `success`、獨立 verify passed；`status --compare` 顯示運行提交相同、process／health／一致性正常。IMU observer（release `1081d111206b`）preflight 17/17、apply `success`。馬達電源在整個過程維持 off，GPIO17 前後皆為 low；未送任何 CAN／馬達命令。
- **Lyra 實測（唯讀）：** 舊 duration-study 與 speed-ladder 的 GET base／status 與 POST 皆回 `410 study_retired`；manifest 路由對不存在的 session 回 404；新 release 目錄只含兩個 archive reader，不含舊 runner 或 `f5_speed_scale.py`。
- **已知限制：** 發布後單獨重跑 IMU observer verify 為 `False`，唯一失敗項是 `sensor_gap_estimates_are_zero`（gyro 3、accel 4 的累積取樣間隔計數；observer 為 52.9 Hz、artifact 一致，apply 當下的同一檢查為通過）。此檢查要求累積計數恆為 0，運行一段時間後必然失敗，未放寬。Lyra `get_throttled` 為 `0x50000`，供電／降頻歷史待另查。
- **殘留：** 位置迴圈中「運動中 0x31 encoder trace」分支（`due_encoder_axes` 固定為空）現為死碼，因觸及即時 CAN 路徑未一併移除，待另開任務。
- **邊界：** 這是 source、發布與唯讀 readback；不是 Phase 0／Phase 1 的硬體驗收，沒有任何實機動作證據。
