# 軟體架構與檔案責任

## 最近記錄的 Gate / Lyra 摘要（2026-10-05T03:08:32Z）

這是歷史閒置 readback，不是目前 runtime 狀態。本次 source 已更新至 main `9d629c4`，但沒有重新查詢 Lyra。

該次 readback 顯示 Lyra control runtime source/process `e8521ca`、panel `3fb1fb9`，兩者均 active/healthy、artifact 差異為 0。GPIO17 為 LOW、兩軸因供電關閉而 offline、experiment idle；這是閒置狀態而非硬體功能驗收。Gate 1 已完成；Gate 2–4 部分完成，Phase 1 實機 qualification、舊研究 runner 退役和後續 owner-bound stream 尚未完成。Gate 5 新增唯一 `CanBusSessionService` 建構位置 regression guard，但整體 responsibility/caller guard 仍不完整。TODO/06 末尾記錄各 gate 範圍。

Auto-return refusal evidence v2 曾在 Lyra 真實 API preflight refusal 路徑中觸發並保存（source `071c607`、release `0b389289`；詳見 [TODO/01](01-encoder-feedback-and-auto-return.md)）。後續某次 release readback 沒再次觸發 refusal，只描述該次操作，不能抹除先前 exercise；同樣也不能把拒絕路徑驗證當成 Encoder capture/rate 或運動期共存驗證。

## Phase 1 study source and release status

Phase 1 service 有兩種明確 stage：舊 request 省略 `stage` 時維持 `rate_qualification_only`；`rate_and_t_ref_search` 使用相同 reservation、pinned CAN owner、application、session、取消／收尾生命週期與 archive。Combined stage 已併入 main。Planner production caller migration 於 Gate 1 完成，`motion.py` 相容 shim 保留。後續 Gate 2/3 source、release 與 runtime 節點依各自 dated sections 記錄；Lyra 部署不代表已做運動測試，也不會退役舊研究 runner 或完成整體 Phase 1 計畫。

## 目的

所有計畫都採最佳程式開發實踐：先確認職責和依賴，再修改小而明確的範圍，讓數學、控制、硬體 I/O、研究工作流、資料保存與 UI 可以分別理解、測試和替換。

`motion_duration_study_runtime.py`、`motion_runtime.py`、`motion_speed_ladder_runtime.py` 是目前明顯的反例，不可再延續其模式：

- **行數是責任審視的線索，必須連同快照日期閱讀。** 這些檔案於 2026-10-04 的 `f36526f` source snapshot 分別為：`motion_runtime.py` 1,668 行（最初規劃估值約 2,081 行）、`motion_duration_study_runtime.py` 1,303 行、`motion_speed_ladder_runtime.py` 4,750 行。不得把規劃估值或較早快照稱為目前數值。
- 在該快照中，`PlannedMotionRuntime` 同時管理設定／軸狀態、參考座標、路徑與停止、setpoint tick、feedback、endpoint correction、trace、健康摘要和 snapshot；duration-study runner 同時處理輸入驗證、session lifecycle、研究排程、group 執行、硬體準備／解除、endpoint 等待、trace 收集、判定、檔案讀寫與封存；speed-ladder runner 則把 cap screening、隨機路徑、resume、interlock、動作執行、readback guard、資料統計、級距判定與封存在同一大型模組。

問題不是行數本身，而是多種責任與變更理由集中在同一個大類別／檔案，令局部改動需要理解並回歸大量不相關路徑。這三個模組不得再承接新職責；拆分依責任和依賴方向，不設定任意行數上限，也不以搬檔名代替真正的解耦。

## 初步檔案範圍盤點

這是對各計畫可能觸及之程式範圍的架構盤點，不是目前未提交變更清單。開始實作前仍須讀當時 `git status`、呼叫鏈、release allowlist，保護既有修改；若需擴大範圍，先更新計畫。可變的 source 數量及 caller 狀態須以本文末最新 dated snapshot 為準；舊 snapshot 只保留其原始時間點。

| 計畫 | 現有主要入口 | 預期的責任拆分 | 不應塞入的責任 |
|---|---|---|---|
| Encoder polling／auto-return | `src/gimbalctl/gimbal_can.py`（`f36526f` 快照 1,256 行）、`tools/gimbal_control_api.py` 控制迴圈（6,453 行）、`tools/gimbal_control_core.py`、`src/gimbalctl/motion_runtime.py` | protocol codec、serial/CAN transport、RX dispatcher、TX scheduler、Encoder latest-sample cache／velocity estimator 分層；目前受支援的發布組裝仍由 legacy monolith 建立唯一 CAN owner | API handler 不收 CAN frame；motion planner 不輪詢 serial；不可產生第二個 CAN owner；split core source 尚不代表可發布的 owner |
| `T_ref`／Phase 1 | `src/gimbalctl/motion.py`（20 行相容 re-export shim；production callers 已遷移）、planner domain modules、`motion_runtime.py`、舊研究 runtime 與 Phase 1 candidate API | 球面幾何和時間尺度為純數學元件；運動狀態機與研究協調器分離；sample capture、acceptance、archive、report 分開 | planner 不管理 session、HTTP 或 JSONL；study runner 不實作 CAN／位置控制迴圈；單次 candidate endpoint 不等於完整研究 session |
| 面板 | `web/gimbal_panel.html`（`f36526f` 快照 3,199 行）、`web/gimbal_panel.css`、`web/gimbal_pose_controls.mjs`、`web/gimbal_control_interlocks.mjs`、`web/gimbal_stop_requests.mjs`、`web/gimbal_control_api_client.mjs`、`web/gimbal_telemetry_history.mjs`、`tools/gimbal_panel.py`、`tools/gimbal_tailnet_panel_deploy.py`、panel docs/tests | 已從 HTML entrypoint 抽出姿態控制、控制互鎖、停止請求佇列、HTTP transport 與瀏覽器 telemetry data/persistence；HTML 保留結構、DOM、SVG 和互動協調。後續再分 shell/layout、速度控制、影像、研究狀態與 diagnostics，並釐清跨模組 state/event/DOM ownership | UI/API 功能和部署讀回已由 [DONE/03](DONE/03-panel-layout-and-control-modes.md) 完成；模組化已部分完成但整體拆分仍未完成。JavaScript 不另造控制器；部署 adapter 不重啟 CAN owner；頁面不把後端實驗流程搬到瀏覽器 |
| Phase 2/3 | `src/gimbalctl/position_stream_*` domain primitives、legacy API composition、面板 | 已有 typed intent、latest-wins mailbox、input filter、stream coordinator 的 source/test slices；仍需 production use case、F5 sink、source adapters，讓視覺／手機／搖桿共用來源中立契約 | 離線 domain/contract 工作可先進行；production consumer、owner-bound F5 sink 與實機串流驗收仍等 Phase 1 硬體 qualification。Phase 3 vision/mobile/joystick adapters 等 Phase 2 contract/sink 通過驗收後再接入。現有單軸 `MotionIntent` 不是 position stream；各來源不得直連 CAN、新增 owner 或重寫安全檢查；split core/facade/RPC 雖有 `T_ref` path source contract，目前仍不支援部署 |
| 舊研究流程收斂 | `motion_speed_ladder_runtime.py`、`motion_duration_study_runtime.py` 及相應 API/facade/tests | 共用 session primitive、group executor、capture、acceptance、archive、report；分階段撤除過時 cap-ladder 入口 | 不把舊 speed ladder 改名或合併成新的大 runtime；刪除前先確認 session 資料已另行處理並保有必要離線解讀能力 |

### 分層方向

```text
Web UI / HTTP routes
        ↓ typed intent / query
Application use cases (operate / study / stream arbitration)
        ↓ ports / protocols
Pure domain math and state machines     Append-only capture / archive
        ↓ hardware port                   ↑ timestamped samples
Single CAN owner: TX scheduler + RX dispatcher
        ↓
SERVO42D / Pi GPIO / sensors
```

- **Domain**：球面路徑幾何、`T_ref` 換算、濾波、mailbox 和小型狀態機；不讀環境變數、不碰硬體、不寫檔。
- **Application**：以明確 use case 協調開始、執行、取消和收尾；依賴 port，不解析 CAN frame 或自己畫報表。
- **Adapters**：CAN/SLCAN、GPIO、HTTP、相機／遠端來源、JSONL/archive；adapter 做 I/O 與格式轉換，不決定運動數學。
- **Composition root**：目前可發布的 control-runtime composition root 是 legacy monolith（`tools/gimbal_control_api.py` 及其正式 adapter）；它持有唯一受支援的 CAN owner。`tools/gimbal_control_core.py`／facade／RPC 已有部分 source contract（包括 `T_ref` path），但 split deployment 尚不受支援，也不能據此推定 Lyra 的 live owner。先由 monolith 或其專責 builder 建立物件、注入 port、管理生命週期；不在 composition root 實作控制策略。只有另行完成 race-free owner handoff、release 與 rollback 後，才可把 split core 列為發布組裝入口。
- **UI**：呈現狀態、發出意圖；不當控制時鐘、不開 CAN、不複製安全狀態機。

## 必須遵守的開發方法

1. **先有責任表，再寫程式**：每項改動列出新增／修改／刪除檔案、每檔單一責任、資料流、呼叫者及不包含的範圍。
2. **純計算與副作用分開**：planner、幾何和指標重算可在無 Pi/CAN 環境執行；硬體、時鐘、網路和檔案系統由 adapter 注入。
3. **小型明確資料契約**：跨層使用具型別的 request、sample、result、state；角度單位、軸 ID、monotonic timestamp、資料來源與 schema version 明確，不以巨大泛用 dict 串接所有子系統。
4. **研究 runtime 只作薄協調器**：將 session 設定／狀態、group 執行、CAN 動作 port、feedback 收集、接受條件、封存及分析分離。協調器描述順序，不實作每個細節。
5. **即時路徑有界且不阻塞**：F5 scheduler 使用 latest-wins；RX 更新有界 cache/ring；不得在運動 tick 等 HTTP、磁碟 flush 或一筆同步 CAN response。
6. **生命週期可重入**：start/cancel/close/finalize 有明確狀態轉移；cleanup 可安全重試，partial session 仍能封存；背景 task 有唯一 owner、停止事件和 join timeout。
7. **安全規則共用**：CAN ownership、stale feedback、mode handoff、stop 和座標包絡不能由面板與每個來源各自複製。
8. **先鎖定舊行為再拆分**：為要遷移的現有 API、位置/停止狀態機、資料 schema 建立 contract tests／recorded fixture，再小步抽取，保留薄相容介面直到 callers 遷完。
9. **原始證據可重現**：raw samples append-only、摘要可重算、檔案有 checksum；失敗／取消也保存 partial evidence。讀取率和命令率從真實 timestamp 算，不從設定值推定。
10. **範圍小、review 清楚**：不在一個變更同時改 protocol、運動數學、UI 和部署。每個垂直切片可以獨立 review、測試、回復及部署。
11. **god-file 防線**：需要讓大型類別同時改動 API、I/O、狀態和 persistence 才能加功能時，先抽出具名 collaborator；新增 module 需有單一用途和穩定 public API。行數是警訊，不是拆分本身的完成標準。

## 各計畫建議修改邊界

### 01 — Encoder 回授與 auto-return

- `src/gimbalctl/gimbal_can.py` 目前把 frame encode/decode 和 SLCAN request/response 放在一起；先抽離 protocol codec 與 transport/RX dispatch，再接 auto-return，不把 dispatcher 繼續加進該檔。
- 新增獨立的 RX dispatcher、TX scheduler port、Encoder feedback sample/cache/estimator 元件；具體命名在 implementation design review 定案。
- `motion_runtime` 消費 typed snapshot/event，不直接呼叫串列埠；目前唯一受支援的發布路徑由 legacy monolith 組裝 CAN owner。split core 可作 source-level 開發與測試，不得被文件或實作計畫描述為已部署或可透過正式 adapter 發布。
- `tools/gimbal_control_api.py` 在 `f36526f` source snapshot 為 6,453 行，不能再累積新研究排程／frame parsing；保留 HTTP route/composition 邊界，必要時抽 route/use-case adapter。更早的約 5,013 行是規劃盤點值，不是此快照的行數。
- 測試分層：codec、transport parser、dispatcher、scheduler/fake clock、estimator、core contract；不要將所有新測試塞入 `test_gimbal_can.py`。

### 02 — `T_ref` 與 Phase 1

- 單位球／姿態距離及 `T_ref` 換算由純數學 domain modules 承擔；`src/gimbalctl/motion.py` 是 20 行相容 re-export shim，不是 planner 本體。Production callers 已遷移；保留 shim 供 public/legacy import 與相容測試使用，移除與否另行審核。
- 把 `motion_runtime.py` 目前混合的 profile/config、position state machine、feedback/settle、trace/metrics 拆成有 typed interface 的 collaborators；保留 facade 讓 callers 分階段遷移。
- 把 `motion_duration_study_runtime.py` 拆為 session coordinator、rate qualification、group runner、capture、acceptance、archive、report 元件；runtime facade 留 lifecycle orchestration。
- `motion_speed_ladder_runtime.py` 停止擴充；移除入口前確認歷史 session 處置、離線報表需要和 API tests，不將它搬家後原樣留存。

### 03 — 操作面板程式模組化（UI/API 功能已完成；模組拆分進行中）

- [DONE/03](DONE/03-panel-layout-and-control-modes.md) 已完成面板功能改版及所需 API 的部署與 runtime readback；這項完成紀錄不代表內部程式拆分已完成。面板已抽出姿態控制、控制互鎖、停止請求、presentation CSS、HTTP API client，以及 `web/gimbal_telemetry_history.mjs` 瀏覽器資料／歷史模組；telemetry-store 節點以 source `78395e3` 整合，並透過 release receipt `dcfd063d231a9b7718079eb86330be0c50627489f74ea02af2eac74491baaafb` 僅發布及驗證 `tailnet-panel`。`web/gimbal_panel.html` 仍是大型 entrypoint；後續要把頁面 shell/layout、mode coordinator、速度控制、影像、研究狀態和 diagnostics 邊界逐步整理，並定義穩定的 state/event/DOM ownership contract，不讓模組互相修改全域 DOM 狀態。
- `tools/gimbal_panel.py` 限於靜態服務／routing；`tools/gimbal_tailnet_panel_deploy.py` 的 artifact allowlist、資產雜湊與 rollback 驗證同步涵蓋新資產。
- 面板呼叫公開 use case；不在 HTML/JS 放研究 workflow 或控制安全判定。

### 04 — Phase 2/3

- Phase 2 已有 typed 雙軸絕對位置 intent、latest-wins mailbox、input filter、stream coordinator 等 domain source/test primitives；目前缺 production consumer、F5 sink、source adapters 及完整串流控制用例。各層以 fake clock／fake CAN 獨立測試。現有單軸 `MotionIntent`／`IntentMailbox` 是 planner-domain 輸入（`ANGLE`／`CRUISE`／`TRACK`／`STOP`），不可算作此雙軸串流介面。
- 新 use case 先經目前受支援的 legacy monolith 唯一 CAN owner 接入；split core/facade/RPC 現有 `T_ref` path 原始碼只構成 source contract。split owner 要等獨立 handoff、正式 release/rollback adapter 與運行驗證完成後，才可成為部署目標。
- Vision、mobile、joystick 只實作 input adapter，使用共同 stream coordinator 管理 priority、TTL、handoff、stale-stop。
- 即時 stream 與 Phase 1 archive 分開；研究 runner 不成為 runtime control bus。

## Review gate

每個實作變更須能回答：修改的檔案各自負責什麼？新的依賴方向是否單向？CAN 與控制時鐘是否仍各唯一？fake 環境是否能測取消和錯誤？資料能否由原始時間序列重算？release allowlist 是否包含新靜態資產／服務檔？若不能簡潔回答，先調整模組邊界再擴功能。

## Revision note

2026-10-03：依目前 source 與 release policy 區分 legacy monolith 可發布的唯一 CAN owner，和已有部分 source contract、但尚不支援部署的 split core/facade/RPC；另明確記錄 Phase 2/3 尚無 production stream consumer/F5 sink，且單軸 `MotionIntent` 不是 position-stream interface。

2026-10-03：新增 `motion_snapshot.py`，為既有普通 motion status dict 加上 V1 `TypedDict` 契約；runtime 原地建構、JSON 欄位和值不變，變更僅通過離線測試，尚未部署或實機驗證。

2026-10-05：面板 CSS 從 `gimbal_panel.html` 抽至獨立 `gimbal_panel.css`，並加入面板服務、artifact allowlist、部署清單及 runtime-status 清單；此節點通過程式／部署驗收後只發布 `tailnet-panel`，不重啟 CAN owner。此拆分只建立 presentation 邊界，不代表面板其餘 client state/DOM 職責已整理完成。

2026-10-05：瀏覽器 HTTP transport 與控制 owner/idempotency policy 抽至 `web/gimbal_control_api_client.mjs`。該模組持有一般 JSON API request timeout/error mapping、舊版 API 相容判斷、owner-clock 對時、控制 mutation idempotency/retry、camera facade 獨立 key，以及頁面隱藏時的 keepalive 雙軸緊急速度停止；HTML 保留 DOM/event 與速度控制狀態，並明確委派緊急停止事件。新模組加入面板服務快取、artifact allowlist、部署與 runtime-status closure，並測試 owner 尚未確認時 mutation 不發送、unknown outcome 沿用 key、camera key 不依賴 CAN owner，以及 emergency-stop key 生命週期。這只抽 transport/security identity，尚未拆除其餘大型頁面 state/render/event 協調。

2026-10-05：系統健康與 IMU stream data/persistence 從 HTML 抽至 `web/gimbal_telemetry_history.mjs`。模組只負責樣本正規化、localStorage migration/retention、既有 IndexedDB v1 chunk persistence/query/downsampling、歷史/live merge 與 receive-rate/drop-gap 計算，不持有 DOM、SVG 或控制狀態；HTML 保留曲線渲染和視窗互動。新增模組加入面板 server、release allowlist、runtime status、雜湊 artifact closure 與 serving contract；runtime-status inventory 改動也更新受保護遠端 helper 的 SHA pin。測試鎖定 legacy key/schema、stale health gap、raw IMU、sequence/drop semantics、rate window、merge 和 IndexedDB v1 upgrade、同秒 chunk ordering、prune/query/downsample 等保留語義。source `78395e3` 已整合；release receipt `dcfd063d231a9b7718079eb86330be0c50627489f74ea02af2eac74491baaafb` 記錄僅發布並驗證 `tailnet-panel`。這只驗收面板軟體部署，不代表運動或硬體性能驗收。面板其餘 state/render/event 協調仍待整理。

## Historical source snapshot (`f36526f`, 2026-10-04)

`wc -l` at this commit reports: `src/gimbalctl/motion.py` 20; `src/gimbalctl/gimbal_can.py` 1,256; `src/gimbalctl/motion_runtime.py` 1,668; `src/gimbalctl/motion_duration_study_runtime.py` 1,303; `src/gimbalctl/motion_speed_ladder_runtime.py` 4,750; `tools/gimbal_control_api.py` 6,453; and `web/gimbal_panel.html` 3,199 lines. These are dated source counts, not live-runtime facts or a health score. The API still constructs, snapshots, closes, and serves both legacy research runtimes. They are active source paths, not merely historical files.

The Phase 1 study policy, coordinator, application, session evidence, and recorder have source/test slices, but no production `tools/` composition caller was found for `Phase1StudyApplication`; the API instead wires `Phase1CandidateService` for one single-axis, single-candidate A→B canary. That endpoint does not compose the full rate-qualification, repeat/multi-case, `T_ref` search, and study-archive workflow. The legacy duration-study and speed-ladder runners remain separately wired and exposed by the API. Likewise, `position_stream_*` domain primitives have tests but no production API/core consumer or F5 sink. Static modules and release-manifest entries are not proof of a live application caller or deployed operation.

The split API/core and RPC surface remains deployment-unsupported according to the release contract; source-level classes and artifact registration do not change that boundary. The architecture test currently guards only (1) imports from `src/gimbalctl/` back into `tools`, `web`, or `deploy`, and (2) reviewed direct `CanOwnerRuntime` / `SlcanBus` construction sites, including selected local-import cases. It does not enforce production module responsibility/size, general dependency ownership, API/service decomposition, or removal of the legacy facade. Gate 5 therefore remains incomplete.

These are repository-source findings at `f36526f`. DONE/03 records completion of the panel UI/API release and runtime readback; that work does not complete the panel module split described above. The source snapshot does not establish the current Lyra process/version or hardware behavior; obtain a fresh runtime readback for such claims.

## Historical source and ownership snapshot (`fbc9ada`, 2026-10-04)

This snapshot was re-counted with `wc -l` and the caller/release inventory was checked against the checked-out source at commit `fbc9ada448e4d4cc159a56338e414f1becc8bddd`. Counts are source facts only, not quality thresholds or evidence of a running process. Relative to `f36526f`, the named legacy files are unchanged except `tools/gimbal_control_api.py`, which is now 6,456 lines (the historical count remains 6,453). Current counts: `motion.py` 20; `gimbal_can.py` 1,256; `motion_runtime.py` 1,668; `motion_duration_study_runtime.py` 1,303; `motion_speed_ladder_runtime.py` 4,750; `gimbal_control_api.py` 6,456; `gimbal_panel.html` 3,199; `axis_position_state.py` 482; `position_controller.py` 518; `coordinated_path_planning.py` 183; `phase1_candidate_control.py` 92; `phase1_candidate_api_adapter.py` 227; and `phase1_candidate_operation.py` 412. The newer module counts are included to expose ownership seams for review, not to imply that a 200–300 LOC target is mandatory.

| Capability | Source implementation and caller | State at this source snapshot | Authoritative next evidence |
|---|---|---|---|
| Legacy single-axis velocity and dual-axis position control | `tools/gimbal_control_api.py` `ApiState` / `_motion_control_loop` remains the supported monolithic composition root and sole CAN owner; the position runtime and planner collaborators remain under `src/gimbalctl/`. | Source and release-supported; a checked-in service unit or artifact list alone does not establish which process Lyra is running. | Before any live claim, use the release CLI's component-scoped runtime identity/status verification; do not infer from unit files or installed files. |
| Phase 1 candidate canary | API composes `Phase1CandidateService(Phase1CandidateApiAdapter(self))`; `phase1_candidate_routes.py` handles the candidate contract; the adapter is the explicit composition seam into `ApiState`; `Phase1CandidateOperation` uses the typed `Phase1CandidateControlPort`. | The single-axis, single-target candidate source path is production-wired. It does **not** call `Phase1StudyApplication`, the rate-qualification coordinator, the bounded `T_ref` search, or the full append-only study archive workflow. The canary source is not a completed Phase 1 research workflow. | Source caller: `tools/gimbal_control_api.py`; routes: `tools/phase1_candidate_routes.py`; release identity/closure: `CONTROL_RUNTIME_ARTIFACT_PATHS`, `tools/gimbal_control_runtime_deploy.py`, `tools/gimbal_release.py`, and release closure tests. Runtime verification is a separate gate. |
| Full Phase 1 study | `Phase1StudyApplication` composes `Phase1StudyCoordinator`, rate qualification, candidate search, cleanup and archive ports. Search in `tools/` finds no production composition caller; current references are source definitions and tests. | Domain/application source and offline tests exist; no production session endpoint/CLI caller is wired. Therefore the full rate qualification + `T_ref` search + repeatability + archive workflow remains unimplemented as an integrated production path. | A production composition root and endpoint/CLI contract test, then full workflow tests and a component-scoped release/runtime readback. |
| Phase 2/3 position stream | `position_stream_*` modules are domain primitives with tests; no production API/core caller or F5 command sink is present. | Source-only primitives; no streaming operation and no vision/mobile/joystick adapters. Release-manifest classification as `experiment-evidence` is not a production consumer or deploy receipt. | Typed application use case + single-owner F5 sink + source adapters + control-runtime artifact closure and live acceptance. |
| Architecture boundary guard | `tests/test_architecture_boundaries.py` covers `src/gimbalctl/` dependency direction and reviewed direct `CanOwnerRuntime` / `SlcanBus` construction sites. | Implemented guard for those specific rules only. It does not prove module responsibility, general state ownership, broad API decomposition, or absence of god files; Gate 5 remains incomplete. | Add behavior-oriented ownership/caller checks that fail when production boundaries regress; review the test's concrete coverage on each change. |

The `f36526f` snapshot above is historical, not a competing current inventory. `fbc9ada` source checks show the candidate operation's typed control port and composition adapter are in the legacy runtime artifact closure; source registration and matching hashes establish packaging eligibility, not by themselves a deployment or a hardware experiment. The full study application remains disconnected even though its modules and tests exist. Live Lyra status must be read afresh whenever it is needed; no source snapshot establishes present runtime identity or motor behavior.

## Historical source status (`e060a4a`, 2026-10-05)

本節取代 `fbc9ada` 快照中「Phase1StudyApplication 沒有 production tools caller」的舊結論，並刷新大檔行數。歷史 commit 與其行數仍只代表原快照；以下是對 `e060a4a8f4e7d9ce98f53d2b9fe896ab3f215f05` 的 source/caller/release-contract 檢查，不代表 Lyra live process、部署或硬體結果。行數是檢視責任邊界的線索，不是品質門檻。

### Source counts at `e060a4a`

| File at `e060a4a` | Lines | Source responsibility / status |
|---|---:|---|
| `tools/gimbal_control_api.py` | 6,701 | Supported legacy monolithic composition root; constructs the sole production CAN owner, Phase 1 rate-only study service, legacy study runners, motor/position controls and HTTP handler. |
| `src/gimbalctl/motion_speed_ladder_runtime.py` | 4,750 | Legacy speed-cap ladder hardware runner and archive/session lifecycle; still API-wired. |
| `src/gimbalctl/motion_runtime.py` | 1,674 | Planned position lifecycle, validation, tick production, feedback and snapshots; API loop still performs F5 output and coordinates feedback. |
| `src/gimbalctl/motion_duration_study_runtime.py` | 1,303 | Legacy duration-candidate hardware runner; still API-wired. |
| `src/gimbalctl/gimbal_can.py` | 1,256 | SERVO42D/SLCAN protocol and bus implementation used through the monolithic owner. |
| `web/gimbal_panel.html` | 3,199 | Large panel entrypoint importing `gimbal_pose_controls.mjs`, `gimbal_control_interlocks.mjs`, and `gimbal_stop_requests.mjs`; these are real partial extractions, while substantial shell/client behavior and cross-module state/event/DOM ownership remain in scope. |
| `src/gimbalctl/phase1_study_application.py` | 425 | Asynchronous study session/application and archive lifecycle; now used by the production rate-only service. |

### Production caller and gates at `e060a4a`

| Area | Current source evidence at `e060a4a` | Remaining gate |
|---|---|---|
| Phase 1 rate qualification | `ApiState` composes `Phase1StudyService(Phase1StudyApiAdapter(self))`; `/api/experiment/phase1-rate-study` serves start/cancel, status and archive/artifact reads. The service creates `Phase1StudyApplication` with `StudyStage.RATE_QUALIFICATION_ONLY` and no candidate port. | This stage already records rate trials, cleanup and its append-only archive. Add an explicit combined rate-and-`T_ref` request contract, inject the candidate port, connect bounded search/repeated-candidate acceptance, and archive/replay the added stage; then verify the complete workflow and release/runtime separately. |
| Single-candidate `T_ref` canary | `/api/experiment/phase1-candidate` is separately wired for a single axis/target with requested `t_ref_seconds` and update rate. | It is not the dual-axis rate-then-search study and does not replace reproducible multi-candidate search/verification. Keep its scope explicit. |
| Legacy research runners | `ApiState` still constructs/snapshots/closes duration-study and speed-ladder runners; monolithic GET and POST routes remain. The speed-ladder fetcher still consumes its archive endpoints; duration reports use the legacy archive reader. | Remove hardware start/cancel execution only after a caller/reader migration map and compatibility decision. Retain any needed offline archive reader separately; do not infer retirement from removed panel controls. |
| Phase 2/3 position stream | `position_stream_*` types/coordinator have source and offline tests, but production composition contains no consumer; no filtered setpoint-to-F5 sink exists. | Implement one typed production use case and owner-bound F5 sink with shared safety/admission/expiry behavior. Only then add vision/mobile/joystick source adapters to that contract. |
| Architecture boundary guard | `tests/test_architecture_boundaries.py` guards `src/gimbalctl/` imports away from `tools`, `web`, `deploy`, and reviewed direct `CanOwnerRuntime` / `SlcanBus` construction sites, including selected local-import cases. | Gate 5 remains incomplete: no general responsibility/size or complete caller/state-ownership rule, API decomposition check, legacy facade retirement check, or proof that god files cannot regrow. Expand behavior-oriented guards around actual module ownership seams. |

The rate-only study endpoint and candidate endpoint are repository source facts. `docs/gimbal-release.md` still limits supported control-runtime apply to the legacy monolith; source, tests, service files, hashes, and manifest inclusion do not establish deployed state or motor/Encoder behavior. No Lyra readback or hardware operation was part of this audit.

## Historical source, release and gate snapshot (`d252fbb`, 2026-10-05)

This section supersedes the `e060a4a` source snapshot and the earlier rate-only wiring description. The source counts below were recounted from the `d252fbb` checkout with `wc -l`. The live-state fields are from the fresh Lyra verify/status readback supplied for this snapshot; they are time-bound evidence, not a claim about later state or a Phase 1 experiment.

The monolithic control runtime is deployed at source commit `d252fbb`, release ID prefix `3d5dff4b…`. Fresh verify/status reports API commit `d252fbb`, 86/86 artifacts matching, health `ok`, GPIO17 `LOW`, and CAN/motor commands `false`. The combined Phase 1 stage is present in that deployment, but no hardware movement, rate qualification, or `T_ref` search has been performed.

### Current source counts

| File at `d252fbb` | Lines | Responsibility / review signal |
|---|---:|---|
| `tools/gimbal_control_api.py` | 6,702 | Supported monolithic composition root, sole production CAN owner, motion loop and HTTP routes. |
| `src/gimbalctl/motion_speed_ladder_runtime.py` | 4,750 | Legacy speed-cap ladder runner with hardware policy, session and archive responsibilities; still API-wired. |
| `src/gimbalctl/motion_runtime.py` | 1,674 | Position lifecycle, tick, feedback and snapshots; the API loop still sends F5 and coordinates reads. |
| `src/gimbalctl/motion_duration_study_runtime.py` | 1,303 | Legacy duration-study runner; still API-wired. |
| `src/gimbalctl/gimbal_can.py` | 1,256 | SERVO42D/SLCAN protocol and bus implementation behind the owner. |
| `web/gimbal_panel.html` | 3,199 | Panel entrypoint with three extracted modules; substantial shell, client state and DOM/event ownership remain. |
| `src/gimbalctl/axis_position_state.py` | 484 | Single-axis position/reference state transitions. |
| `src/gimbalctl/position_controller.py` | 518 | Coupled position lifecycle and setpoint coordination; size alone does not justify splitting. |
| `src/gimbalctl/coordinated_path_planning.py` | 183 | Coordinated path sampling and planning collaborator. |
| `src/gimbalctl/phase1_study_application.py` | 426 | Phase 1 session sequencing, cancellation, recorder and archive lifecycle. |
| `tools/phase1_study_service.py` | 398 | Production study reservation, owner binding and stage composition. |
| `tools/phase1_rate_trial_operation.py` | 447 | One rate/candidate trial lifecycle, motion evidence capture and controlled cleanup. |
| `tools/phase1_study_candidate_port.py` | 139 | Adapts T_ref candidates to the enclosing study trial without a second reservation. |
| `tools/phase1_candidate_operation.py` | 412 | Separate single-candidate canary operation. |
| `tools/phase1_study_api_adapter.py` | 67 | Composition adapter from study ports into the legacy API state. |

Counts are diagnostics, not caps. Review for cohesive ownership and independent change reasons; 200–300 LOC can be a useful size for a single-purpose module, while splitting a tightly coupled state machine only to satisfy a number adds indirection rather than maintainability.

### Current callers and remaining gates

| Area | Current source / release evidence | Remaining gate |
|---|---|---|
| Phase 1 rate-only study | `/api/experiment/phase1-rate-study` remains compatible when `stage` is omitted. | Run operator clearance and the actual rate-qualification procedure; deployment and idle safety readback are not measurement results. |
| Combined Phase 1 study | `rate_and_t_ref_search` runs rate qualification before bounded `T_ref` search. The candidate port reuses the same reservation, pinned owner binding, session ID, application lifecycle and archive. This production path is deployed in `d252fbb`. | No physical movement or qualification has occurred. Complete canary, rate qualification, candidate search, repeatability and archive review before treating Phase 1 as accepted. |
| Legacy research runners | Duration and speed-ladder runtimes and their monolithic routes remain. Read/report consumers still need an explicit migration map. | Retire hardware execution only after mapping callers and archive readers; preserve any required offline readers. |
| Phase 2/3 position stream | `position_stream_*` remains domain/test primitives without a production consumer or filtered-setpoint F5 sink. No Phase 3 source adapters are wired. | Build and test an owner-bound production sink with safety, expiry and handoff semantics; then add vision, phone and joystick adapters against that contract. |
| Architecture / API ownership | The architecture guard checks dependency direction and reviewed CAN constructor sites. The monolithic API remains the supported CAN owner and release target. | Gates 1–3 and 5 remain partial: migrate old imports, narrow tick/readback contracts, continue cohesive service/facade extraction, and add behavior-oriented ownership guards. Do not switch to unsupported split API/core/RPC deployment. |

The fresh readback establishes deployed artifact identity and the listed idle/safety state only. It does not establish Encoder qualification, movement quality, or Phase 1 completion. Neither this snapshot nor the release moves this plan to DONE.

## Historical source, release and gate snapshot (`c26fd35`, 2026-10-05)

This section superseded the d252fbb snapshot at the time it was recorded. The source counts below were recalculated at `c26fd35` with `wc -l`; deployment facts are from that fresh Lyra verify/status readback. The newer `7e44f4a` source, release and Gate 1 acceptance are recorded below.

The supported monolithic control runtime was deployed from source/API commit `c26fd35`, release ID `29e78ebd669cc2b70c175935dad2e6ceeabdf61106068e4c4598c966f044db17`. Fresh verify/status reported 87/87 artifacts matching, health `ok`, API active, panel active/restored, GPIO17 `LOW`, experiment idle, and no CAN/motor commands. The Phase 1 combined stage remained deployed. The same release included auto-return preflight failure evidence v2; no capture/preflight failure was triggered, no polling/auto-return rate capture was conducted, and no motor movement occurred. This historical readback does not establish physical clearance, encoder qualification, or Phase 1 motion acceptance. The newer `7e44f4a` release and Gate 1 result are recorded below.

### Source counts at `c26fd35`

| File at `c26fd35` | Lines | Responsibility / review signal |
|---|---:|---|
| `tools/gimbal_control_api.py` | 6,721 | Supported monolithic composition root, sole production CAN owner, motion loop and HTTP routes. |
| `src/gimbalctl/motion_speed_ladder_runtime.py` | 4,750 | Legacy speed-cap ladder runner with hardware policy, session and archive responsibilities; still API-wired. |
| `src/gimbalctl/motion_runtime.py` | 1,674 | Position lifecycle, tick, feedback and snapshots; the API loop still sends F5 and coordinates reads. |
| `src/gimbalctl/motion_duration_study_runtime.py` | 1,303 | Legacy duration-study runner; still API-wired. |
| `src/gimbalctl/auto_return_encoder_capture.py` | 792 | Stationary auto-return capture lifecycle and admission checks. |
| `src/gimbalctl/gimbal_can.py` | 1,256 | SERVO42D/SLCAN protocol and bus implementation behind the owner. |
| `web/gimbal_panel.html` | 3,199 | Panel entrypoint with three extracted modules; substantial shell, client state and DOM/event ownership remain. |
| `src/gimbalctl/axis_position_state.py` | 484 | Single-axis position/reference state transitions. |
| `src/gimbalctl/position_controller.py` | 518 | Coupled position lifecycle and setpoint coordination; review state ownership, not a numeric threshold. |
| `src/gimbalctl/coordinated_path_planning.py` | 183 | Coordinated path sampling and planning collaborator. |
| `src/gimbalctl/phase1_study_application.py` | 426 | Phase 1 session sequencing, cancellation, recorder and archive lifecycle. |
| `tools/phase1_study_service.py` | 398 | Production study reservation, owner binding and stage composition. |
| `tools/phase1_rate_trial_operation.py` | 447 | One rate/candidate trial lifecycle, motion evidence capture and controlled cleanup. |
| `tools/phase1_study_candidate_port.py` | 139 | Adapts T_ref candidates to the enclosing study trial without a second reservation. |
| `tools/phase1_candidate_operation.py` | 412 | Separate single-candidate canary operation. |
| `tools/phase1_study_api_adapter.py` | 67 | Composition adapter from study ports into legacy API state. |
| `src/gimbalctl/stationary_capture_preflight_evidence.py` | 303 | Typed v2 refusal evidence schema, stable failure codes and immutable standalone archive record. |
| `src/gimbalctl/stationary_capture_preflight_probe.py` | 186 | Owner-bound per-axis status probe with source and UTC/monotonic timing for partial reads. |

Counts are diagnostics, not caps. Review for cohesive ownership and independent change reasons; 200–300 LOC can be a useful size for a single-purpose module, while splitting a tightly coupled state machine only to satisfy a number adds indirection rather than maintainability.

### Current callers and remaining gates

| Area | Current source / release evidence | Remaining gate |
|---|---|---|
| Phase 1 study | Optional `rate_and_t_ref_search` remains production-wired through one reservation, owner binding, session and archive; omitted `stage` stays rate-only. | No motion, rate qualification, or `T_ref` search result. Operator clearance/canary and actual hardware qualification remain required. |
| Auto-return preflight evidence | Typed v2 standalone refusal records preserve per-axis timed/source readbacks, partial errors, stable `error_code`, legacy `message`, and missing-versus-unknown metric reasons. The real Lyra refusal path was exercised at source `071c607` / release `0b389289`; evidence details and hash are in TODO/01. | The later `c26fd35` readback did not trigger another refusal, which does not supersede the earlier successful exercise. No Encoder capture/rate or moving F5/RX coexistence was tested. |
| Encoder polling/auto-return rate | Historical stationary captures exist in the ledger in TODO/01. | This release had no polling or auto-return rate capture and no moving F5/RX coexistence trial; historical rates are not current-release qualification. |
| Legacy research runners | Duration and speed-ladder runtimes and their monolithic routes remain. Read/report consumers still need an explicit migration map. | Retire hardware execution only after mapping callers and archive readers; preserve required offline readers. |
| Phase 2/3 position stream | `position_stream_*` remains domain/test primitives without a production consumer or filtered-setpoint F5 sink. No Phase 3 source adapters are wired. | Build and test an owner-bound production sink with safety, expiry and handoff semantics; then add vision, phone and joystick adapters against that contract. |
| Architecture / API ownership | The architecture guard checks dependency direction and reviewed CAN constructor sites. The monolithic API remains the supported CAN owner and release target. | At this snapshot Gate 1 was partial; later acceptance is recorded below. Gates 2–3 and 5 remain partial: narrow tick/readback contracts, continue cohesive service/facade extraction, and add behavior-oriented ownership guards. Do not switch to unsupported split API/core/RPC deployment. |

The readback establishes deployed artifact identity and the listed idle/runtime state only. It does not establish physical clearance, Encoder qualification, movement quality, or Phase 1 completion. TODO/01 and the overall roadmap remain open; nothing here is moved to DONE.

## F5 command-writer extraction source and release readback (`071c607`, 2026-10-04)

`tools/position_command_writer.py` now owns setpoint generation validation, the owner-bound F5 batch write, and command-attempt evidence recording. `ApiState` retains the position gate, tick scheduling, failure/stop orchestration, and bus-owner composition. Trajectory and hold writes use the same path. The extraction adds no CAN owner or new lock and leaves RX/capture policy unchanged.

At source commit `071c60746a8607ab60eb1c03f5d2c0656cfc84af`, full `uv run pytest -q` reported 1,543 passed in 68.73s; Ruff and `git diff --check` passed, and independent review found no P1/P2. Python threading teardown hung after pytest completion; Ctrl-C was used only to end that cleanup phase. The supported `gimbal-control-runtime` release `0b3892891f95ba34eb075b68c0c2ed0ae71b132ff312e340e03170615d76fb9c` passed verifier at `2026-10-04T22:14:38Z`; process `629171` / instance `9aad567de74747758f2c0a8c03db8a9d`, all checks true, and 87/87 artifact hashes verified, including `position_command_writer.py` SHA-256 `9f41763e8fbff8aa25658839f8f4bd4a7139d1623d378baf5fab4f2474caabb7`. API was active and panel active/restored. GPIO17 remained LOW, experiment idle, no CAN/motor commands, and Encoder capture not started.

This closes the F5 writer extraction's source/test/release/readback node only. It is not hardware evidence for Encoder freshness, dynamic RX coexistence, motor motion, or tracking quality. Gate 2 remains in progress; the broader tick/readback and Phase 1 evidence integration work is still open, as are TODO/01 and the overall architecture plan.

## Gate 1 source and release readback (`7e44f4a`, 2026-10-04)

The production imports in `motion_runtime.py` and `motion_duration_study_runtime.py` now use their owning planner modules. Production code no longer imports through `motion.py`; the compatibility shim remains for public/legacy imports and tests. Full `uv run pytest -q` passed (1,536 tests); Ruff and `git diff --check` passed. TODO/06 Gate 1's source/import-compatibility acceptance is complete, while this architecture plan and TODO/06 remain open.

Lyra's `gimbal-control-runtime` release ID is `63bbf4bdad4468e773d3130f7b8b1dba560c338941aa235809b020a3491e42ed`. The verifier passed for source commit `7e44f4add4432c566a5dc417ce8e2ad653d30b33`. The status readback at `2026-10-04T21:44:23Z` confirmed source identity, 87/87 matching artifact hashes, healthy/active API and active/restored panel. GPIO17 physical readback was LOW, both axes were offline, experiment idle, speed leases absent, and no CAN/motor commands were active. No motor or Encoder experiment was performed. Evidence: `/tmp/gimbal-gate1-release-receipt.json`, `/tmp/gimbal-gate1-verify.json`, `/tmp/gimbal-gate1-preflight.json`. TODO/06 Gates 2–5 and physical Phase 1 qualification remain open; this architecture plan is not moved to DONE.

## Recorded TODO/01 TX arbitration source and release readback (`6891699`, 2026-10-04)

At source `68916994b7fab1c5b7fb36d004bb314d594b80e0`, auto-return `0x01` configuration/disable writes use the existing bounded TX arbitration path, with strict F5 > auto-return > discardable polling priority. ACK waiting remains outside the physical write slot. One absolute monotonic deadline is propagated through `CanTxScheduler` into the SLCAN transport; ACK, quarantine and uncertain-cleanup behavior is preserved. The change stays inside the existing scheduler and transport boundary: no new module, endpoint/schema, or CAN owner was introduced. Full `uv run pytest -q` passed (1,540 tests), Ruff and `git diff --check` passed, and independent review reported no P1/P2 findings.

The supported `gimbal-control-runtime` release ID is `1e56d442e9ec5372692c72c6ebe6cb1bbc9af460c1a5f22c2c3374edb108867b`; release verification passed with 87/87 artifact hashes matching. Fresh Lyra status at `2026-10-04T22:04:37Z` identified source `6891699`, healthy/active API and active/restored panel. GPIO17 physical readback was LOW, experiment idle, with no leases or CAN/motor commands. Direct API readback was `ok`; both axes were offline because motor power was off, encoder feedback was `not_started`, and CAN transport was `not_required`. Evidence: `/tmp/gimbal-auto-return-arbitration-release-receipt.json`, `/tmp/gimbal-auto-return-arbitration-verify.json`, and `/tmp/gimbal-auto-return-arbitration-preflight.json`.

This accepts the bounded `0x01` TX-arbitration software/release node only. No polling or auto-return capture, Encoder rate/freshness measurement, dynamic F5/RX coexistence trial, or motor movement occurred. TODO/01 and the architecture plan remain open; the readback is not hardware qualification or completion evidence for the overall plans.

## ControlEventJournal extraction source and release readback (`8edadb2`, 2026-10-04)

`tools/control_event_journal.py` now owns the control-event sequence/history and JSONL persistence boundary. The API retains the meaning of events, GPIO semantics, and the existing response schema; the extraction does not add a CAN owner or change motor commands. Capacity behavior is bounded by compaction when `max_bytes` is reached, retaining at most the latest 256 rows; this is not a strict hard byte cap and remains a P3 design limitation to address if a strict storage bound becomes necessary.

At source commit `8edadb2d93e27d57714e3b121faab24a94ee0db7`, full `uv run pytest -q` passed (1,548 tests in 69.58s). The custom session-finish thread inventory exited 0 and reported only `MainThread`; Ruff and `git diff --check` passed. Independent review approved the change with no P1/P2 findings.

The supported Lyra `gimbal-control-runtime` release ID `00d1404c71b257752a8573a61ecf3ff95d9b67fe3101fbe4eadfe0c464d20adf` was created at `2026-10-04T22:40:19Z` and passed the official verifier with 89/89 artifact hashes matching. The new module hash was recorded as `38876b7d41b5c079109e1214cd11ce904abe2549b184363cea4802dc99d66ac1`. API PID `684333` / instance `0a71812ad00b4d43bd68b2b414a14809` was active and the panel was active/restored. Post-release capture endpoint status was idle; GPIO17 physical readback was LOW and unchanged, the experiment was idle, CAN was `not_required`, Encoder feedback was `not_started`, and no CAN/motor command or movement/Encoder experiment occurred.

This accepts the event-journal source/test/review/release/idle-readback node only. It does not close Gate 3 or prove event persistence under an active capture, hardware behavior, or the broader architecture plan. TODO/05, TODO/06, and the overall roadmap remain open; no plan is moved to DONE.

## MotorPowerService extraction source and release readback (`cf4ebc6`)

`tools/motor_power_service.py` now owns the sequencing policy for explicit GPIO17 motor-supply transitions behind narrow injected ports. It coordinates capture reservation and power-off exclusion, manual-confirmation semantics, Phase 1 power-off preparation/confirmation, runtime shutdown preparation, best-effort CAN cleanup, GPIO transition/event publication, and post-power-on auto-return reconciliation through the existing bus session. It does not create a CAN owner; the API remains the composition root and retains the external response/event contract.

The extraction is in `0bf6e4da46bbe7233532114b17c716a16795cc26`; its first full test run had two failures because the runtime-status helper content pin was stale. Follow-up `cf4ebc663b7142c31203e64b5d5f365797ca5ad4` corrected the helper pin. Against the final range, the targeted set passed (122 tests), full `uv run pytest -q` passed (1,554 tests in 68.59s), Ruff and `git diff --check` passed, and independent review approved with no remaining issue.

The official `gimbal-control-runtime` release `928a073d6c69d993e7464a438be7cf55dbe94dd845e30146fb3cef2133adea50` used source `cf4ebc6` and passed verification. The deployed `tools/motor_power_service.py` artifact SHA-256 was `b72c0daf064dffe94a85f32df35b37299ebb2147749f9f9aee463cfe42fb3469`. API PID `745669` / instance `97207ef04eaf44038b7058fb46468610` was active; panel was active before and after the release. GPIO17 physical readback was LOW before and after; experiment idle, CAN `not_required`, and Encoder feedback `not_started`. No CAN/motor commands or movement occurred.

This closes only the MotorPowerService source/test/review/release/idle-readback node. It does not exercise actual power-on/off transitions or establish motor behavior, and does not close Gate 3: position-service and route/facade decomposition remain. TODO/05 and the overall architecture plan remain open; nothing is moved to DONE.

## CAN bus session lifecycle extraction source and release readback (`52e4bf7`)

`tools/can_bus_session.py` now owns the process's unique persistent SLCAN bus and `CanOwnerRuntime` lifecycle: opening/reusing the bus, reconciling auto-return-disabled state before a powered session yields, and closing the owner before the bus. Monolith adapters access the current owner through this service. `ApiState` remains the sole composition root. The API retains the outer `io_lock`, shutdown reaper, admission checks and retry orchestration; these were intentionally not folded into the lifecycle collaborator.

At source commit `52e4bf7b01e79e83fc3972fe8b090ae6397b35ac`, full `uv run pytest -q` passed (1,564 tests in 67.70s), Ruff and cached diff check passed, and independent review approved with no issue.

The official `gimbal-control-runtime` release `d0ee42ef26dccc52a7c5bb7a40f10dcba803b54348a2d5912264f1badb838ce7` used source `52e4bf7` and passed verification. The deployed module hash was `0fa0c18cc92010874939e5c0771e0755870b2be27dbac5adda3c9c39a44e66ac`. API PID `806071` / instance `1292932f036e4f53b30933bfa7761f50` was active and the panel was active. GPIO17 physical readback remained LOW before/after release; experiment idle, CAN `not_required`, Encoder feedback `not_started`, and no CAN/motor commands or movement/capture.

This is source/test/review/deploy/idle-readback evidence only. It does not demonstrate powered auto-return reconciliation or runtime CAN RX/TX behavior. TODO/01 and TODO/06 Gate 3 remain open; the session lifecycle extraction does not complete the surrounding CAN feedback or API decomposition work, and no plan is moved to DONE.

## EncoderCaptureCoordinator extraction source and release readback (`359afd8`)

`tools/encoder_capture_coordinator.py` owns lifecycle coordination shared by stationary polling and auto-return capture: exclusive reservation, mode-specific start/finalize/cancel dispatch, stop/shutdown cancellation, and admission for closing the existing CAN owner. It fails closed while capture workers are active, evidence is not sealed, or auto-return disable acknowledgement is incomplete, retaining the owner for safe cleanup. The capture engines retain sampling and evidence responsibilities; the monolithic API remains composition root and sole owner builder.

At source `359afd881eb5aabedd1ca9b1f2486bcc00069666`, full `uv run pytest -q` passed (1,583 tests), and independent review approved. Lyra `gimbal-control-runtime` release `d7f732f084ca509293de40d4a5e9c91e527db16c4613868b0b9bb3c2691ef530` passed verification with the deployed runtime source identity matching `359afd8`. During deployment, GPIO17 was confirmed physically LOW and no CAN/motor commands were sent.

This is lifecycle-coordination source/test/review/release evidence only. It does not establish polling or auto-return rates, CAN sampling behavior, capture hardware qualification, or motor-motion behavior. TODO/01 and TODO/06 Gate 3 remain open; nothing is moved to DONE.

## PositionControlService extraction source and release readback (`18828f3`)

`tools/position_control_service.py` owns operator position-control request admission/orchestration, including static targets, coordinated waypoints, `T_ref` paths and update-rate requests. `ApiState` remains responsible for lock ownership, CAN-enabled cache, leases/event journal and sole owner composition. The service calls the existing motion runtime through explicit ports; trajectory math and F5 transmission remain in their existing owners.

At source commit `18828f3f867b70354b3acac037ff198a3240718a`, full `uv run pytest -q` passed (1,590 tests), Ruff and diff check passed, and independent review approved. Lyra release `50ea5f59118a8f0f611ebd327af8ed7b3420358dd326e313ecc0f987935ec006` passed verification; runtime source matched the commit, API was active/healthy, and artifact differences were zero. GPIO17 physical state was LOW, with no CAN or motor commands.

This accepts the position-request service extraction and source/review/test/release/readback node only. No motion, capture or feedback measurement was performed. Gate 3 and the overall architecture TODO remain open; nothing is moved to DONE.

## SpeedLeaseRegistry extraction source and release readback (`f2d4345`)

`tools/speed_lease_registry.py` centralizes per-axis manual-speed lease bookkeeping: command generations, lease expiry, heartbeat timestamps and conditional clearing of unchanged snapshots. It owns lease state only. The existing F6 CAN transaction, `speed_rpm` contract and motor protocol remain unchanged; this registry neither sends CAN nor defines motor behavior.

At source commit `f2d43450c8a8fe09e6d8e288c88b6c9980686f3a`, full `uv run pytest -q` passed (1,597 tests); Ruff and diff check passed, and independent review approved. Lyra release `383423609986c3d2f6b6e6540c1f722b732eb5107e7dd55d5585dec75a6362d1` passed verification with runtime source matched, API active/healthy, and zero artifact differences. GPIO17 was physically LOW and no CAN or motor commands were issued.

This closes only the lease-state extraction source/test/review/release/readback node. No motor or Phase 0 hardware experiment was performed, so Phase 0 and the overall TODO remain open; nothing is moved to DONE.

## Panel stylesheet extraction source and release readback (`3fb1fb9`, 2026-10-05)

The 192 CSS rules were extracted from the panel HTML into `web/gimbal_panel.css` without changing rule content. `tools/gimbal_panel.py` serves the stylesheet as a static `text/css` asset and includes its loaded bytes in process identity; the panel release/deployer/runtime-status inventories include the same file. Runtime-status helper pin was updated and tested. HTML structure and interaction code remain in the existing entrypoint; this node only establishes a separately reviewable presentation asset and does not finish panel modularization.

The focused panel/release/status tests passed (170); the full suite passed (1,616); Ruff and `git diff --check` passed. Independent review approved with no findings. The supported `tailnet-panel` release `24806c58732a39cbd24402099627ee3ed08809c6dd7c6c258431e71fdbba8e09` deployed source `3fb1fb9440f1f07b8533b9a9d728cea3b09ecab4`; release verification passed all checks and reported the new CSS asset SHA-256 `0fbbbd8e87b9dc963fd57c10a0b553b445424210c655f4b409a316e90190fd15`. The receipt recorded only `pan-tilt-gimbal-panel.service` restart, no CAN/motor commands, and unchanged GPIO17. Fresh status at `2026-10-05T03:03:02Z` showed panel active/healthy with zero artifact differences; the control runtime remained active/healthy at `e8521ca` with zero differences. Lyra loopback requests returned HTTP 200 for the HTML and CSS, and HTML referenced `/gimbal_panel.css`.

This accepts the stylesheet extraction's source/test/review/panel-release/readback node only. Remaining panel shell, API client, mode coordinator, speed, camera, research status and diagnostics ownership work remains open; TODO/05 and TODO/06 are not complete, and no other plan is moved to DONE.
