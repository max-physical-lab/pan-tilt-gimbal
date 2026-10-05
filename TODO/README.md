# Pan-Tilt Gimbal TODO / Roadmap

本資料夾記錄接下來的控制、面板、Encoder 回授與研究流程計畫。這些文件是計畫，不代表已實作、已部署或已在 Lyra 實測。

## 最終目標與階段

| 階段 | 目標 | 本專案要交付的能力 |
|---|---|---|
| Phase 0 | 驗證馬達可用性 | 指定角速度，馬達依指令旋轉；確認方向、停止、放鬆／保持及實際讀回 |
| Phase 1 | 驗證姿態規劃 | 固定路徑與規劃曲線；先量命令更新率，再固定更新率逐步縮小 `T_ref`，找到最快可重現到位、停穩的尺度 |
| Phase 2 | 驗證直接位置串流 | 繞過 Pi 路徑規劃器，將濾波後的位置串流直接送入驅動器；最終探索 500 Hz 以上 |
| Phase 3 | 提供即時目標來源 | 將物件追蹤，以及手機／搖桿操作接到 Phase 2 的同一個位置串流介面 |

Phase 0 的角速度模式要保留為獨立模式。Phase 1 的姿態模式是雙軸耦合：一次指定 Pan、Tilt 目標、`T_ref` 和位置更新率。更新率是命令送出節奏；Encoder 回傳率是實際位置觀測節奏，兩者獨立設定、分開量測。Phase 1 不再使用逐級速度 cap 階梯，也不要求達到 960°/s；機械行程、F5 座標可表示性、driver／thermal 和現有安全／規劃可行性檢查仍然保留，完整規程見 [02 — `T_ref` 與 Phase 1](02-tref-motion-planning-and-phase1.md)。

**Lyra 歷史狀態快照（2026-10-05，前一版 release）：**部署的 control runtime artifact source 為 `3f486ea`，release ID `8c78d3bf29ae2bd7188ba73414da767c962211d030527281fcb0e13aed24acdc`；部署 verifier 通過，載入中的服務健康且 artifact hashes 相符。`/api/experiment/phase1-rate-study` rate-only operation 已接入正式 monolithic CAN owner，提供 start/status/cancel、archive manifest 與 artifact 讀取。其程式部署和服務讀回不代表 CAN/馬達實驗已執行：當時 GPIO17 readback low、兩軸 driver disabled、Encoder 參考為 unavailable，沒有任何 Phase 1 運動或更新率資格結果。此為較早 release 的歷史快照，不代表 Lyra 此刻狀態。

**2026-10-05 rate-qualification source/release node（歷史切片）：**rate-only 100／200／500 Hz qualification 已接入既有 monolithic CAN owner 與 `Phase1StudyApplication`，包含 session start/status/cancel/cleanup recovery、由同一實際 smooth planner curve 推導的最短時間／`T_ref` 路徑長度／planner segment-time fractions、raw success/partial-failure trace archive、metadata 與 artifact 下載。逐組 disable command、ACK、readback 和 monotonic 時間會封存；manual GPIO17 power-off 使用 gate 外 cancel/wait 與 admission barrier，超時後只在 GPIO17 off readback 確認時以物理隔離釋放 lease，並把 CAN disable/readback 記為 unknown。該版本只提供 rate-only stage；當時的 `T_ref` candidate search 尚未接線。此切片已透過正式 control-runtime release 部署並完成服務／artifact／安全狀態讀回，沒有做硬體移動；此紀錄不應當作目前 API stage 狀態。

**歷史 Lyra 狀態（2026-10-05；main `d252fbb`）：**control runtime 當時部署 release `3d5dff4b…`，讀回 API commit `d252fbb`、86/86 artifacts match、health `ok`、GPIO17 `LOW`、CAN/motor commands `false`。combined rate→`T_ref` stage 已部署，但尚無實機移動、rate qualification 或 `T_ref` 搜尋結果。此快照保留為歷史，不代表最新狀態。

**歷史 Lyra readback（2026-10-05；runtime source `c26fd35`）：**control runtime release ID `29e78ebd669cc2b70c175935dad2e6ceeabdf61106068e4c4598c966f044db17`；fresh verify/status 回報 87/87 artifacts match、health `ok`、API active、panel active/restored、GPIO17 `LOW`、experiment idle、no CAN/motor commands。此讀回的 UTC 時刻未隨交接資料提供。TODO/01 的 typed standalone auto-return preflight-failure evidence v2 已包含在此部署；本次沒有觸發 capture 或 preflight failure，沒有做 polling／auto-return 速率 capture，也沒有馬達移動。此為發布和當次 runtime 狀態證據，不是 Encoder rate qualification、運動或 Phase 1 通過證據；TODO/01 與 Phase 1 仍未完成。

**歷史 Lyra readback（2026-10-04T21:44:23Z；runtime source `7e44f4a`）：**control runtime release ID `63bbf4bdad4468e773d3130f7b8b1dba560c338941aa235809b020a3491e42ed`；verifier 通過，source/resolved source 一致，87/87 artifacts hash 相符，API healthy/active、panel active/restored。GPIO17 實體 readback 為 LOW，兩軸 offline，experiment idle、沒有 speed leases 或 CAN/motor commands。此 release 完成 Gate 1 的 production import migration 與部署讀回；因馬達電源關閉且軸 offline，沒有執行任何馬達／Encoder 實驗。TODO/01、Phase 1 實機研究及 TODO/06 Gate 2–5 仍開啟，整體計畫沒有移入 DONE。證據：`/tmp/gimbal-gate1-release-receipt.json`、`/tmp/gimbal-gate1-verify.json`、`/tmp/gimbal-gate1-preflight.json`。

**最新 TODO/01 軟體節點（2026-10-04T22:04:37Z；source `6891699`）：**auto-return `0x01` 設定與停用寫入已納入唯一 CAN owner 的有界 TX arbitration；排程優先序是 F5 位置命令、auto-return 設定、可丟棄的 `0x35` polling，ACK 等待不佔用實體 TX slot。單一 absolute monotonic deadline 傳到 SLCAN transport，既有 ACK、quarantine 與 uncertain-cleanup 語義保留。控制 runtime release `1e56d442e9ec5372692c72c6ebe6cb1bbc9af460c1a5f22c2c3374edb108867b` verifier 通過、87/87 artifacts 相符；status readback 對上 source `6891699`，API healthy/active、panel active/restored、GPIO17 實體 LOW、experiment idle、無 leases 或 CAN/motor commands。直接 API readback 為 `ok`，兩軸因供電關閉而 offline，encoder feedback `not_started`、CAN transport `not_required`。這只驗收了軟體 TX arbitration 的部署與安全閒置讀回；沒有 polling 或 auto-return capture、Encoder rate/freshness 驗證或馬達移動。證據：`/tmp/gimbal-auto-return-arbitration-release-receipt.json`、`/tmp/gimbal-auto-return-arbitration-verify.json`、`/tmp/gimbal-auto-return-arbitration-preflight.json`。TODO/01 仍開啟。

**最新 F5 writer source/release 節點（2026-10-04T22:14:38Z；source `071c607`）：**將位置命令 generation 驗證、F5 batch 寫入及 attempt evidence 記錄抽至 `tools/position_command_writer.py`；`ApiState` 保留位置 gate、週期排程、失敗／停止協調，軌跡與 hold 寫入仍共用原有 owner-bound 路徑。主線完整 `uv run pytest -q` 為 1,543 passed（68.73s），Ruff 與 `git diff --check` 通過，獨立 review 無 P1/P2。測試程序結束時 Python threading teardown 卡住，已在測試完成後以 Ctrl-C 結束清理階段；不影響已報告的 pytest 通過結果。Lyra `gimbal-control-runtime` release `0b3892891f95ba34eb075b68c0c2ed0ae71b132ff312e340e03170615d76fb9c` 於 `2026-10-04T22:14:38Z` verifier 通過，process `629171`／instance `9aad567de74747758f2c0a8c03db8a9d`，檢查全通過、87 個 artifact hashes 相符（含 `position_command_writer.py` SHA-256 `9f41763e8fbff8aa25658839f8f4bd4a7139d1623d378baf5fab4f2474caabb7`），API active、panel active/restored。GPIO17 維持 LOW、experiment idle、沒有 CAN/motor commands，Encoder capture 未啟動。這只驗收 F5 writer 的軟體、部署和閒置 runtime 狀態；未測馬達運動、位置跟隨或 Encoder 回授品質。TODO/01、TODO/06 Gate 2–5 與整體 roadmap 仍開啟。

**最新 ControlEventJournal source/release 節點（2026-10-04T22:40:19Z；source `8edadb2`）：**將有界事件序列、歷史查詢與 JSONL 寫入抽至 `tools/control_event_journal.py`；API 保留事件語意、GPIO 狀態語意及既有回應 schema。主線 `uv run pytest -q` 為 1,548 passed（69.58s）；測試結束 thread inventory 以 exit 0 確認只剩 `MainThread`，Ruff 與 `git diff --check` 通過，獨立 review 無 P1/P2。Lyra `gimbal-control-runtime` release `00d1404c71b257752a8573a61ecf3ff95d9b67fe3101fbe4eadfe0c464d20adf` verifier 通過，89/89 artifact hashes 相符（新模組 SHA-256 `38876b7d41b5c079109e1214cd11ce904abe2549b184363cea4802dc99d66ac1`）；API PID `684333`／instance `0a71812ad00b4d43bd68b2b414a14809`，API active、panel active/restored。新部署後 capture endpoint 為 idle；GPIO17 physical LOW／未變、experiment idle、CAN `not_required`、Encoder feedback `not_started`，沒有 CAN/motor commands 或任何移動／Encoder 實驗。此節點只驗收 journal 抽離、部署與閒置 runtime 讀回；容量達 `max_bytes` 時會 compact，最多保留最近 256 rows，並非嚴格 byte 上限。Gate 3、TODO/05、TODO/06 與整體計畫仍開啟。

**MotorPowerService source/release 節點（source `cf4ebc6`）：**把 GPIO17 馬達電源切換協調抽至 `tools/motor_power_service.py`。服務沿用既有 CAN owner，以窄 ports 協調 capture reservation、手動斷電確認、Phase 1 取消／收尾、CAN 最佳努力清理、GPIO 狀態發布與上電後 auto-return 狀態 reconciliation；API 保留組裝及原有對外語意。實作 commit `0bf6e4d` 的第一次完整 pytest 有 2 項因 runtime-status helper pin 過期而失敗；follow-up `cf4ebc6` 更新 pin 後，定向測試 122 passed、完整 `uv run pytest -q` 1,554 passed（68.59s），Ruff、`git diff --check` 通過，獨立 review 最終範圍批准且無問題。正式 `gimbal-control-runtime` release `928a073d6c69d993e7464a438be7cf55dbe94dd845e30146fb3cef2133adea50` 以 source `cf4ebc6` 通過 verifier；包含新服務的 artifact SHA-256 為 `b72c0daf064dffe94a85f32df35b37299ebb2147749f9f9aee463cfe42fb3469`。API PID `745669`／instance `97207ef04eaf44038b7058fb46468610`，panel 發布前後均 active。GPIO17 發布前後 physical LOW；experiment idle、CAN `not_required`、Encoder `not_started`，沒有 CAN／馬達命令或移動。這只完成電源轉換服務的軟體抽離、測試、審查、部署與閒置讀回；沒有測試實際上／斷電轉換或馬達行為，Gate 3、TODO/05、TODO/06 和整體計畫仍開啟。

**CAN session lifecycle source/release 節點（source `52e4bf7`）：**新增 `tools/can_bus_session.py`，集中擁有唯一 persistent SLCAN bus 與 `CanOwnerRuntime` 的建立、重用、reconciliation 和關閉生命週期；`ApiState` 仍是唯一 composition root，monolith adapters 改由 current-owner accessor 取得同一 owner。外層 `io_lock`、shutdown reaper、admission 與 retry 協調仍由 API 持有。完整 `uv run pytest -q` 為 1,564 passed（67.70s），Ruff、cached diff check 通過，獨立 review approve/no issue。正式 `gimbal-control-runtime` release `d0ee42ef26dccc52a7c5bb7a40f10dcba803b54348a2d5912264f1badb838ce7`（source `52e4bf7`）verifier 通過；模組 SHA-256 `0fa0c18cc92010874939e5c0771e0755870b2be27dbac5adda3c9c39a44e66ac`。API PID `806071`／instance `1292932f036e4f53b30933bfa7761f50`，panel active。部署前後 GPIO17 physical LOW，experiment idle、CAN `not_required`、Encoder `not_started`；沒有 CAN／馬達命令、移動或 capture。這只驗收 source、測試、review、部署和 idle readback，未做 powered reconciliation 或 CAN RX/TX runtime 實驗；TODO/01、TODO/06 Gate 3 及整體計畫仍開啟。

**PositionControlService source/release/readback 節點（source `18828f3`）：**新增 `tools/position_control_service.py`，把操作員位置目標、waypoint、`T_ref` 路徑與更新率請求的 admission／協調從 API handler 抽出。`ApiState` 仍保留 lock、CAN-enabled cache、lease/event journal 與唯一 owner composition；service 透過明確 ports 呼叫現有 motion runtime，不搬動軌跡數學或 F5 發送責任。完整 `uv run pytest -q` 1,590 passed，Ruff、diff check 通過，獨立 review approve。正式 release `50ea5f59118a8f0f611ebd327af8ed7b3420358dd326e313ecc0f987935ec006` verifier 通過，Lyra 運行 source 與 commit 相符、API active/healthy、artifact 差異 0。GPIO17 physical LOW，沒有 CAN／馬達命令。此節點未做移動、capture 或回授量測；Gate 3 與整體 TODO 仍開啟。

**SpeedLeaseRegistry source/release/readback 節點（source `f2d4345`）：**新增 `tools/speed_lease_registry.py`，集中管理每軸 F6 手動速度 lease 的 generation、expiry、heartbeat 與條件式清除。F6 CAN transaction、既有 `speed_rpm` 契約及馬達協定保持不變；此模組只管理 lease state，不送 CAN。完整 `uv run pytest -q` 1,597 passed，Ruff、diff check 通過，獨立 review approved。Lyra release `383423609986c3d2f6b6e6540c1f722b732eb5107e7dd55d5585dec75a6362d1` verifier 通過，運行 source 與 commit 相符、API active/healthy、artifact 差異 0。GPIO17 physical LOW，沒有 CAN／馬達命令。沒有實際馬達或 Phase 0 實驗；此軟體節點不代表 Phase 0 完成，也不將任何 TODO 移至 DONE。

**EncoderCaptureCoordinator source/release 節點（source `359afd8`）：**新增 `tools/encoder_capture_coordinator.py`，協調 stationary polling 與 auto-return capture 共用 reservation、start/finalize/cancel、stop/shutdown 收尾和 owner-close admission。當 capture worker、archive sealing 或 auto-return disable ACK 尚未證實安全完成時，coordinator fail closed 保留既有 owner；它不擁有取樣引擎，也不建立 CAN owner。完整 `uv run pytest -q` 為 1,583 passed，獨立 review approved。Lyra `gimbal-control-runtime` release `d7f732f084ca509293de40d4a5e9c91e527db16c4613868b0b9bb3c2691ef530` verifier 通過，source commit/hash 對上 `359afd881eb5aabedd1ca9b1f2486bcc00069666`。部署期間 GPIO17 確認 LOW，沒有送 CAN／馬達命令。這只驗收 coordination lifecycle 的軟體與部署；沒有 polling/auto-return 收率、CAN sampling、capture hardware qualification 或馬達運動測試。TODO/01、TODO/06 Gate 3 和整體計畫仍開啟。

**最新 TODO/01 實機拒絕路徑 readback（release `0b389289`；source `071c607`）：**在 fresh status 證實 GPIO17 physical LOW、experiment idle、CAN `not_required`、encoder feedback `not_started`，且 capture API idle 後，經正式 API 呼叫 `POST /api/experiment/encoder-auto-return-capture`（`{"action":"start","period_ms":50}`）。API 按預期以 `motor_power_gpio17_is_off`／`auto-return-capture-preflight-failure.v2` 拒絕，並保存 refusal evidence：session `stationary-auto-return-49d30f170a5845d985beb26833a39756`，SHA-256 `230eaa06dd2c99c6f36d9e8e94fd8eeabf8cc1600f570ecdb1d34bccc8a125eb`，`evidence_error=null`。請求後 owner/release 一致、GPIO17 仍 LOW、experiment idle，capture state failed，沒有 CAN／馬達命令、Encoder capture stream 或移動。這只驗收了真實 API preflight refusal 與 evidence 保存，**不是 capture 或回傳率驗證**；TODO/01 仍開啟，polling／auto-return capture、資料率／新鮮度和動態 F5/RX 共存尚未驗收。細節見 [01 — Encoder 回授、Polling 與 Auto-return](01-encoder-feedback-and-auto-return.md)。

## 工作順序與依賴

0. **已完成：清理 worktree 與分支**：[完成紀錄](DONE/00-worktree-and-branch-cleanup.md)。清理範圍、處置及限制記錄在已完成計畫中。
0a. **先定模組邊界並拆解已知 god files**：[05 — 軟體架構與檔案責任](05-software-architecture-and-file-scope.md)。先盤點依賴及測試，再逐個抽離此次工作會碰到的職責；不在大 runtime 裡繼續加功能，也不做無關的全 repo 大重寫。
0b. **五個運動控制大型模組深度盤點與重構順序**：[06 — 五模組重構深度盤點](06-five-module-refactor-deep-dive.md)。Gate 1 的 production planner imports 已遷移、測試與 release readback 通過；Gate 2–5 仍待依賴順序拆分與驗收，整份計畫仍開啟。
1. **已完成：固定研究資料範圍並重置歷史 session**：[清理紀錄](DONE/01-research-data-reset.md)。只刪除 `experiments/research/<session-id>/` 的 39 個已終止 session；程式、方法、工具、設定、部署收據與根目錄進度檔均保留。
2. **Encoder/CAN 收發基礎設施**：保留單一 CAN owner，建立獨立接收與位置發送排程；先驗證 polling，再驗證 SERVO42D auto-return。auto-return preflight failure evidence v2、`0x01` auto-return bounded TX arbitration，以及 owner-bound F5 command writer extraction 均已通過軟體／release 節點；這些都不是回傳率或運動結果。polling／auto-return rate capture、動態 F5/RX 共存與位置跟隨仍待實測。TODO/01 仍開啟。
3. **`T_ref` 路徑尺度**：固定同一規劃曲線，以單位球 `π` 弧度路徑時間作為速度尺度；先比較 100／200／500 Hz，再固定可用更新率逐步縮小 `T_ref`。不做速度 cap 階梯或 960°/s 達標要求；現有安全與可行性邊界不變。
4. **已完成：分頁式控制面板**：[完成紀錄](DONE/03-panel-layout-and-control-modes.md)。操作與影像分頁、速度與姿態控制模式，以及後端 T_ref 契約已部署並完成運行讀回；證據與完成範圍見紀錄。
5. **Phase 1 study production stages**：rate-only 與 optional combined rate→`T_ref` stage 已接入同一個 production study lifecycle 並部署。接下來先完成操作員 clearance／torque-release canary，再用 status/start/cancel/archive 契約執行實機 qualification；目前沒有運動或速率資格結果。
6. **Phase 1 `T_ref` 實機研究**：combined search 的 production wiring 已完成，但未做實機驗證。完成 clearance 後先量通過的更新率，再固定該更新率逐步縮小 `T_ref`，以到位、停穩和重現結果找最快可用尺度。每組後解除保持力矩，遵守行程、driver／thermal、F5 座標與現有安全檢查。
7. **Phase 1 泛化與封存**：用多條路徑、起返方向及雙軸目標重跑有效設定，完成資料完整性和可重現性檢查。
8. **Phase 2/3 另立工作包**：Phase 2 直接 F5 位置串流以及 Phase 3 的追蹤／手機／搖桿輸入都必須重用同一套收發、資料時間戳與模式仲裁；不提前混入 Phase 1 的性能比較。

## 計畫文件

- [05 — 軟體架構與檔案責任](05-software-architecture-and-file-scope.md)
- [06 — 五模組重構深度盤點](06-five-module-refactor-deep-dive.md)
- [01 — Encoder 回授、Polling 與 Auto-return](01-encoder-feedback-and-auto-return.md)
- [02 — `T_ref` 姿態路徑規劃與 Phase 1 研究](02-tref-motion-planning-and-phase1.md)
- [04 — Phase 2 位置串流與 Phase 3 輸入來源](04-phase2-streaming-and-phase3-inputs.md)

計畫優先順序：06 定義五個舊大型模組的依賴拆分、研究 runner 退役和發布邊界；02 定義 `T_ref` 與 Phase 1 研究方法。實作 Phase 1 coordinator 時，必須依 06 Gate 4 同步更新 `docs/gimbal-motion-phase1-study.md` 的舊 duration-study 操作契約。

## 已完成計畫

- [完成計畫索引與驗收依據](DONE/README.md)
- [01 — 歷史研究資料重置](DONE/01-research-data-reset.md)：39 個已終止 session 已清除；範圍、數量、容量及部署資料完整性核對均有紀錄。
- [03 — 分頁式操作面板與控制模式](DONE/03-panel-layout-and-control-modes.md)：面板與控制 API 已發布至 Lyra，並完成服務、頁面、能力契約及 live DOM 讀回。這完成的是 UI/API 部署契約，不代表 Phase 1 的機械運動性能研究完成。

## 完成／回報規則

- 每個計畫分開實作、測試、部署和實機讀回；回報中不得將其中一項說成全部完成。
- 每個獨立可驗收且影響 runtime 的節點，測試通過後就依正式 release allowlist 部署，並立即讀回線上版本與健康狀態；不要累積多個 runtime 節點再一起部署。純文件、離線工具或沒有對應 service 的節點標示「部署不適用」。不得繞過 release adapter，也不得為了部署而重啟無關的 CAN owner。
- 所有程式計畫都先列出精確檔案責任、允許修改範圍、呼叫者及資料流；超出範圍先更新計畫，不藉機把責任塞進現有大檔。
- `motion_duration_study_runtime.py`、`motion_runtime.py`、`motion_speed_ladder_runtime.py` 是本專案需逐步拆解的反例：不得繼續擴大職責耦合；新增能力前先抽成可獨立測試的小元件，再讓薄的應用層組裝。
- 優先做小而可驗證的垂直切片；不得把所有控制、資料保存、面板和研究排程再塞進單一 god file。
- 保留原始量測，摘要由原始時間序列重算。命令目標、驅動器 RPM、Encoder 位置及 Encoder 推導角速度是不同資料欄位。
- 本輪聚焦高速、平順到位和可重現性；不以聲音、IMU 或震動分析作為 Phase 1 通過條件。相機只提供即時預覽，不錄影。
- 研究中每組到位後應確認靜止並解除保持力矩；下一組開始前重新讀取位置參考和控制狀態。

## 歷史軟體節點（2026-10-05）

main commit `e8521ca` 已把舊 speed-ladder archive 的安全讀取責任抽成 `MotionSpeedLadderArchiveReader`，通過獨立 review、1,614 項全套測試、Ruff 和 diff check，並部署到 Lyra control runtime。release `da8161a94845306f79935bc13a3cdbe65266e0f7a86bb0acab05509b62d10cdd` verifier 通過；2026-10-05T02:48:21Z fresh status 回報 API source/process 對齊、96/96 artifact 相符、API 與 panel healthy/active。GPIO17 LOW、兩軸離線、實驗 idle，沒有 CAN／馬達命令或運動。這只完成 archive reader 的軟體部署節點，舊 runner、執行 API 和 archive HTTP 路徑仍在；五份進行中的計畫都仍未完成。

## 最新軟體節點（2026-10-05）

Main `3fb1fb9` 將 192 行 panel CSS 從 HTML 拆成獨立 runtime artifact，通過獨立 review、170 項相關測試、1,616 項全套測試及 Ruff；部署至 Lyra 的 `tailnet-panel` release `24806c58732a39cbd24402099627ee3ed08809c6dd7c6c258431e71fdbba8e09` verifier 通過。2026-10-05T03:03:02Z fresh status 顯示 panel source/process 對齊、9/9 artifacts 相符、healthy/active；control runtime `e8521ca` 亦 healthy/active、96/96 artifacts 相符。HTML/CSS loopback routes 均回 HTTP 200。之後 main `6e76721` 加入測試防線，限定 `CanBusSessionService` 唯一建構於 `ApiState.__init__`；8 項架構測試及 Ruff 通過，這是純測試節點，無需部署。03:08:32Z status 再次確認 Lyra 兩服務健康且各自 artifact 差異 0、GPIO17 LOW、兩軸離線、無實驗。上述只驗收兩個局部節點；五份進行中的計畫仍未完成。

Main `669271d` 將面板 HTTP transport／mutation identity 與重試政策抽至 `web/gimbal_control_api_client.mjs`，HTML 留下 DOM、事件和速度控制。此節點於 Lyra `tailnet-panel` release `d93cd2366019e7775b188df29ef043c779bd251a79d8663c1609eb4543bb4505` 發布；`2026-10-05T03:48:04Z` fresh status 對照 main `3cb1b9c`，panel source/process 均為 `669271d`、release/process/record 一致、11/11 artifact hashes 相符、service active 且 health `ok`。這只驗收 API client 的面板程式與 runtime 部署，不代表研究流程或硬體運動驗收；五份進行中的計畫仍未完成。

Main `3cb1b9c` 修正 IMU observer runtime status 對 status-file schema 的健康分類，`7b98394` 再補上無效 UTF-8 status file 的錯誤處理並更新受保護 helper 的內容 pin。`2026-10-05T03:54:47Z` fresh read-only release status 成功：control runtime `e8521ca` healthy/active、0 artifact diffs；panel `669271d` healthy/active、0 diffs；IMU observer source `6195ad66` active，`sampling_52hz`、`healthy=true`、`fresh=true`，但相對當前 main 有 2 個 artifact diffs。此節點只驗收 status helper 的分類／讀取程式及即時狀態讀回，沒有重新部署 observer service；不代表 IMU observer artifacts 已更新。

Main `78395e3` 完成 telemetry data/history 職責抽離：`web/gimbal_telemetry_history.mjs` 擁有樣本正規化、儲存與保留、IndexedDB chunk/query/downsample、歷史/live merge 和收樣率／間隔追蹤；HTML 保留 DOM、SVG 與曲線呈現。模組納入 panel serving、release allowlist、runtime status 與 artifact hash closure，IndexedDB v1 schema/upgrade、chunk 排序、prune/query/downsample 等舊語義有測試覆蓋。release receipt `dcfd063d231a9b7718079eb86330be0c50627489f74ea02af2eac74491baaafb` 證實只發布並驗證 `tailnet-panel`；沒有因此發布或重啟 control runtime，也沒有馬達／硬體運動驗收。面板內部模組化仍在進行，TODO/05 保留後續待拆責任。
