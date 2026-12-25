# 文件與架構入口

這是新 agent 接手時的第二站。先讀 repo 根目錄 [`AGENTS.md`](../AGENTS.md)，確認目前 Git／忽略資料，再依任務讀下表；不要從一份舊的實機報告推定現在設備狀態。

## 子系統責任

| 子系統 | 主要程式 | 預期運行位置／資源 | 主要文件 |
|---|---|---|---|
| 操作面板 | `tools/gimbal_panel.py`、`src/gimbalctl/panel/web_assets.py`、`web/system.html`、`web/motor.html`、`web/host-cooling.html`、`web/motor-cooling.html`、`web/shell.mjs`、`web/shell.css`、`web/core/`、`web/motor/`、`web/cooling/`、`web/system/`、`web/ui/` | Lyra；Tailscale Serve HTTPS 導向 loopback 面板，Oscar 僅作本機預覽；`src/gimbalctl/panel/web_assets.py` 把 `web/` 下所有 .html／.mjs／.css 以相對路徑提供（`/` 為系統總覽）；`shell.mjs` 提供導覽；`core/` 封裝 fetch、輪詢、SSE，以及控制 owner／idempotency 與緊急停止傳輸；`motor/`、`cooling/`、`system/` 是各頁功能，`ui/` 是共用元件 | [`tailnet-panel.md`](tailnet-panel.md)、[`gimbal-panel.md`](gimbal-panel.md) |
| 馬達 API／控制 | `tools/gimbal_control_api.py`、`tools/control_runtime/state_*.py`、`tools/gimbal_control_api_facade.py`、`tools/gimbal_control_core.py`、`tools/control_runtime/speed_lease_registry.py`、`tools/gimbal_camera_host.py`、`src/gimbalctl/service/control_rpc.py`、`src/gimbalctl/service/mutation_idempotency.py` | Lyra；`ApiState` 行為經 `state_can_transport.py`、`state_motion_loop.py` 等狀態混入分層；`SpeedLeaseRegistry` 僅擁有每軸速度租約狀態，不發 CAN 命令；camera host adapter 只操作可選即時串流的 systemd service，不接觸 CAN；split 架構由控制核心獨占 CANable／GPIO，API facade 走本機 Unix socket；舊版 monolith 的 motor-control POST 與 RPC 共用 owner-bound mutation gate | [`gimbal-can.md`](gimbal-can.md)、[`software-architecture.md`](software-architecture.md)、[`gimbal-release.md`](gimbal-release.md) |
| 馬達協定與 CAN 傳輸 | `src/gimbalctl/can/bus.py`、`src/gimbalctl/can/rx_dispatcher.py`、`src/gimbalctl/can/f5_pacer.py`、`src/gimbalctl/can/f5_pacer_stream.py`、`tools/diagnostics/can_probe.py` | Lyra 的固定 CANable `/dev/serial/by-id/` 路徑；既有 CAN owner 獨占 bus，RX dispatcher 統一接收及分派；F5 定時子程序（SCHED_FIFO）繼承 tty fd，是唯一寫入者，依精確格點寫出預先規劃的 F5 | [`servo42d/00-index.md`](servo42d/00-index.md)、[`gimbal-can.md`](gimbal-can.md) |
| SERVO42D Encoder 回授 | `src/gimbalctl/can/owner_runtime.py`、`src/gimbalctl/can/rx_dispatcher.py`、`src/gimbalctl/can/tx_scheduler.py`、`src/gimbalctl/encoder/feedback.py`、`src/gimbalctl/encoder/velocity.py`、`src/gimbalctl/encoder/stationary_capture.py`、`src/gimbalctl/encoder/auto_return_capture.py`、`tools/control_runtime/encoder_poll_capture_routes.py`、`tools/control_runtime/encoder_auto_return_capture_routes.py` | 由 monolithic `ApiState.bus_session()` 組裝唯一 RX dispatcher、0x35 polling sample ring 與有界 TX port；靜止 polling/auto-return capture 共用 ring 和 Phase 1 evidence/archive，不另開 CAN owner；HTTP route adapters 僅解析 capture contract；auto-return 擷取須逐軸 ACK 啟用及停用，實機 auto-return 頻率仍待驗證 | [`gimbal-can.md`](gimbal-can.md) |
| IMU 觀測 | `tools/gimbal_imu_observer.py`、`tools/imu_observer/`、`src/gimbalctl/motion/axis_calibration.py` | Lyra；LSM6DS3 走 I²C1（`i2c_driver.py`，52 Hz 輪詢或硬體 FIFO 至 1660 Hz，`src/gimbalctl/hardware/imu_fifo.py` / `i2c_budget.py`；`stream_hz` 衍生的視窗與閘門常數在 `imu_timing.py`，圖表歷史在 `sensor_history.py`，與功率監測共用）；observer 不發馬達命令；`capture.py` 處理實驗擷取請求，`observation_support.py` 處理 API 狀態輪詢與事件記錄 | [`gimbal-panel.md`](gimbal-panel.md)、[`st7789-display.md`](st7789-display.md) |
| IMU 動作診斷 | `tools/diagnostics/imu_motion_test.py`、`tools/diagnostics/imu_motion/` | Pi 上以 LSM6DS3 驗證 Pan 軸動作（`--observe-only` 為唯讀觀測；其餘模式經控制 API 下達速度命令） | [`gimbal-motion-control-design.md`](gimbal-motion-control-design.md) |
| 共用熱管理 | `tools/gimbal_fan_api.py`、`src/gimbalctl/hardware/fan.py` | Lyra；Pi 風扇 GPIO18 依 CPU 溫度開關／PWM；兩顆 Nidec 共用 GPIO19 的 10 Hz 開集極 PWM 線、GPIO21／GPIO20 的 FG 轉速回讀（Q3 電源閘未裝配，腳位停在 GPIO26），依 INA3221 的馬達功率調速 | [`pi-board-cooling.md`](pi-board-cooling.md) |
| Camera Module | `deploy/units/pan-tilt-gimbal-camera.service`、MediaMTX 設定 | Lyra；選配硬體；只做即時串流，不錄影 | [`gimbal-panel.md`](gimbal-panel.md) |
| TFT 狀態螢幕 | `tools/gimbal_tft_display.py`、TFT/backlight units | Lyra；ST7789 經 SPI／DRM framebuffer | [`st7789-display.md`](st7789-display.md) |
| 運動規劃、Encoder feedback 與位置座標 | `src/gimbalctl/motion/value_types.py`、`src/gimbalctl/motion/axis_planner.py`、`src/gimbalctl/motion/coordinated_planner.py`、`src/gimbalctl/motion/coordinated_path_planning.py`、`src/gimbalctl/motion/runtime.py`、`src/gimbalctl/motion/position_controller.py`、`src/gimbalctl/motion/axis_position_state.py`、`src/gimbalctl/motion/axis_profiles.py`、`src/gimbalctl/motion/position_feedback.py`、`src/gimbalctl/motion/position_coordinates.py`、`src/gimbalctl/motion/snapshot.py` | 純軌跡數學與協調路徑 admission/latest-wins 規劃、Pi-local runtime facade（持有唯一 lock、軸狀態、讀回／trace 與 snapshot）、只擁有雙軸路徑生命週期的 controller、單軸位置狀態轉移、不可變軸設定、純 Encoder feedback 計算、獨立 platform-degree／F5 coordinate 數學，以及既有 motion status dict 的 V1 TypedDict 契約；F5 representability 不等同機械安全範圍 | [`gimbal-motion-control-design.md`](gimbal-motion-control-design.md) |
| 實驗／資料 | `src/gimbalctl/sweep/analysis.py`、`src/gimbalctl/sweep/runtime.py`、`src/gimbalctl/motion/studies/speed_ladder_archive.py`、`tools/reports/sweep_report.py`、`tools/reports/encoder_log_report.py`、`tools/reports/phase1_encoder_archive_report.py` | Lyra 實驗 runtime；本機 `experiments/` 保存不可覆寫原始證據；歷史 speed-ladder manifest/artifact 由唯讀 reader 提供，舊 Encoder snapshot 與 Phase 1 full-frame archive 報表皆離線唯讀，分別解析各自 schema | [`gimbal-sine-sweep-protocol.md`](gimbal-sine-sweep-protocol.md)、[`history/gimbal-low-speed-jitter-investigation.md`](history/gimbal-low-speed-jitter-investigation.md) |
| 開機安全／網路復原 | `deploy/units/pan-tilt-gimbal-gpio-safe-off.service`、`deploy/host-scripts/`、`deploy/units/*watchdog*`、`tools/gimbal_control_start_guard.py` | Lyra；各 unit 的啟用與執行狀態需現場核對 | [`gimbal-can.md`](gimbal-can.md)、[`gimbal-release.md`](gimbal-release.md) |
| 系統日誌 | `deploy/config/pan-tilt-gimbal-journald.conf` | Lyra；journald 持久化 drop-in，重開機後生效 | [`gimbal-can.md`](gimbal-can.md) |
| 發布／回復 | `deploy/deploy.py`、`deploy/units/`、`deploy/config/`、`src/gimbalctl/service/release_identity.py` | 一次把一個 commit 送上 Lyra、切換所有服務並逐一讀回；失敗時自動放回原樣；`status` 比對各服務運行的 commit | [`gimbal-release.md`](gimbal-release.md) |
| 機構 CAD | `cad/assets/`、`cad/herringbone_gear_generator/` | 與 Pi runtime 分離 | [`../cad/README.md`](../cad/README.md) |

這張表描述 repo 的程式責任與預期資源邊界，不是即時服務清單。實際服務名稱、版本、PID、CAN 擁有者及開機設定必須從主機當下讀回；新程式已存在、systemd unit 已安裝或 API 可連線，單獨都不足以證明整個版本已運行。

## 按任務找文件

- **程式相依方向與 CAN owner 建構邊界**：[`software-architecture.md`](software-architecture.md)；對應 AST guard 在 `tests/architecture/test_architecture_boundaries.py`。
- **完整外部電路圖**：[`wiring/wiring-schematic.svg`](wiring/wiring-schematic.svg)／[`wiring/wiring-schematic.png`](wiring/wiring-schematic.png)（逐端子供電、三組 MOSFET、CAN、GPIO 周邊及外部資料連接）。
- **彩色全系統總覽**：[`wiring/wiring-overview.svg`](wiring/wiring-overview.svg)／[`wiring/wiring-overview.png`](wiring/wiring-overview.png)（以顏色區分電源、控制、感測器與資料線）。
- **所有元件與線路大集合圖**：[`wiring/wiring-all-components.svg`](wiring/wiring-all-components.svg)／[`wiring/wiring-all-components.png`](wiring/wiring-all-components.png)（單頁整合完整接線、Pi 實體腳位、電源支路與外部連線）。
- 改 SVG 後在 `docs/wiring/` 重產同名 PNG：`rsvg-convert <名稱>.svg -o <名稱>.png`；腳位與量測通道以 `deploy/config/fan-pins.json`、`power-monitor.json` 為準，由 `tests/hardware/test_wiring_diagrams.py` 比對。
- **第一次接手／改專案名稱**：本頁 → [`gimbal-vocabulary.md`](gimbal-vocabulary.md) → 根目錄 [`README.md`](../README.md)。
- **滑桿、操作狀態、資料新鮮度或畫面文案**：[`gimbal-panel.md`](gimbal-panel.md)；操作意圖不能把目標命令冒充成實際回讀。
- **CAN、馬達使能、Encoder、速度或安全停止**：[`gimbal-can.md`](gimbal-can.md) → [`servo42d/00-index.md`](servo42d/00-index.md)。操作前先確認目前 CAN owner；不能在 owner 尚持有裝置時另開 probe。
- **IMU 去底座晃動／閉迴路控制**：先讀 [`gimbal-motion-control-design.md`](gimbal-motion-control-design.md) 和 [`gimbal-sine-sweep-protocol.md`](gimbal-sine-sweep-protocol.md)，區分已實作觀測、離線設計與實機驗收。
- **風扇、自動溫控或 PWM**：[`pi-board-cooling.md`](pi-board-cooling.md)。不可把 GPIO 輸出狀態當成風扇轉速或溫度保證。
- **螢幕、SPI、BL 或開機設定**：[`st7789-display.md`](st7789-display.md)；發布／回復走 [`gimbal-release.md`](gimbal-release.md)。
- **新發布、查運行版本或回復**：[`gimbal-release.md`](gimbal-release.md)。各服務自己回報的 commit 與健康才是證據；冷開機後能否起來要另外確認。
- **分析實驗**：先讀 protocol，再讀調查報告；檢查 `experiments/` 的原始 run 與雜湊，不可只依賴 SVG／CSV 摘要。`tools/reports/encoder_log_report.py` 讀取 gimbal-sweep latest-snapshot JSONL；`tools/reports/phase1_encoder_archive_report.py` 讀取 Phase 1 manifest.v1 的完整封存樣本及 gap events。兩者的頻率都描述軟體封存觀測，sequence/gap 也不是裝置計數器或 CAN 線上丟包證據。

## Runtime 真相與發布

1. 先看本機 `git status --short --branch` 及 `git status --short --ignored`，確認目前分支、使用者修改與本機證據。
2. 要判斷實機狀態時，使用該子系統當下的唯讀狀態或 `deploy/deploy.py status`，記錄觀測時間；不可引用文件中的「目前」、上次截圖、repo HEAD 或 service unit 內容當成即時讀值。
3. 程式修改後，先測試、併入 `main`，再用 `deploy/deploy.py push` 發布同一個 commit；純文件整理不觸發部署。不要手動改 Lyra 上的檔案。
4. 發布會一起重啟所有服務，包括 CAN 擁有者，所以馬達有電或仍在動作時會被拒絕。使用者已授權 agent 自主停相關服務，不要把停服務本身當成必須再次請示的阻礙。
5. 收尾回報分開寫：程式測試、套用結果、目前運行版本、服務健康、硬體讀回，以及尚未驗證的開機持久性。不要把其中一項當成全部。

## 本機資料與歷史報告

- 根 `.gitignore` 排除整個 `experiments/` 和 `cad/local-work/`。此處的 run 原始資料與模型迭代可能只在目前工作樹；新 clone／worktree 找不到時先檢查本機資料來源，不視為可刪或可重建的快取。
- [`history/repository-extraction.md`](history/repository-extraction.md) 是 2026-09-27 拆分當日的歷史紀錄；它只說明當日抽取發生什麼，不代表今天的部署或接線狀態。
- [`history/gimbal-low-speed-jitter-investigation.md`](history/gimbal-low-speed-jitter-investigation.md) 保留特定日期的受控量測；數值是歷史證據，執行中韌體與服務狀態必須另查。
- SERVO42D 手冊摘錄的唯一索引為 [`servo42d/00-index.md`](servo42d/00-index.md)；改協定解讀前從該索引找原始命令章節，不複製另一份簡化手冊。
