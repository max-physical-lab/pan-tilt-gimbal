# Phase 0 — 馬達基本能力基線

> **任務邊界（P0-HW）：**本計畫只驗收現有 F6 控制路徑的基本馬達行為，不要求新增程式。它不測 0x35 接收品質、更新率、姿態路徑跟隨或 `T_ref`；後三者由 [P1-HW](02-tref-motion-planning-and-phase1.md) 單獨驗收。程式層舊研究流程整理由 [P1-SW](DONE/07-phase1-legacy-study-retirement.md) 負責。

## 狀態

**部分有歷史證據，尚未形成雙軸 Phase 0 驗收。** 本文件是 source/history audit，不是 Lyra 即時狀態，也不代表要求重跑已經證實的項目。

## 要回答的問題

在投入 Phase 1 自動研究前，先用最小、可回復的測試確認基本 actuator path：指定低速是否讓指定軸按正確方向移動；停止命令後是否停止；驅動器保持／解除保持狀態是否有讀回且符合安全預期。此處是基本能力驗收，不是速度上限或高速性能測試。

## 已找到的歷史證據

- [`docs/gimbal-low-speed-jitter-investigation.md`](../docs/gimbal-low-speed-jitter-investigation.md) 記錄 Pan / CAN ID 1 的 F6 固定低速實測、停止後速度與 Encoder 觀察，以及 SR_vFOC／SR_CLOSE 比較。它只覆蓋 Pan 的特定設定和方向。
- [`docs/gimbal-motion-control-design.md`](../docs/gimbal-motion-control-design.md) 記錄 F5 位置控制的 Pan／Tilt pilot 和端點讀回。這證明部分位置模式行為，不能替代 F6 速度模式的正反方向驗收。
- TODO/06 與既有研究紀錄指出，後續軟體抽取／部署節點沒有執行 Phase 0 馬達驗收。這些軟體節點不得當成實機測試證據。

以上材料是不同日期、模式與測試目的的片段，沒有一份可將兩軸、正反方向、停止和保持／解除保持完整對上的 Phase 0 acceptance record。原始 capture 若仍在忽略資料夾，先讀現有檔案並保留；不可只憑摘要重建或覆寫。

## 補齊步驟

1. 先做唯讀 runtime readback，確認運行中的 API/source、唯一 CAN owner、軸在線與 driver 狀態、GPIO17、現有 experiment/capture 狀態。不要從 repo HEAD 或 systemd unit 推定 Lyra 正在跑什麼。
2. 操作者確認實際機構、線材與周圍空間有足夠淨空，標出可用短行程和可立即停止的位置。先確認配置的方向、齒輪比、F6 速度上限與軟限位；GPIO17 是供電閘，不把它的邏輯狀態當成電壓或 holding torque 量測。
3. 以現有唯一 owner、現行保守速度設定，逐軸做有界短行程的正向和反向 F6 測試。每次保存請求單位、量化後 motor RPM、CAN 寫入／回覆結果、driver 速度與狀態讀回、raw Encoder counts/timestamps、開始與停止位置。一次只測一軸，先不加雙軸或高頻負載。
4. 每次移動後執行該模式對應的停止並確認速度回讀與 Encoder 穩定；再於安全位置驗證 driver enable/disable readback 和解除保持後的機械反應。若解除保持會下墜、移動或狀態不確定，立即終止，不開始自動研究。此操作者 canary 是觀察，不冒充感測器測量。
5. 將既有證據和補測結果做成一份 append-only manifest/report，記錄 runtime/release 身分、軸設定、路徑、方向、原始檔案、SHA-256、失敗和限制。若某項歷史 evidence 已完整符合以下條件，可引用它，不必重複測試。

## 完成條件

- Pan、Tilt 各自的正向和反向命令均與實際 Encoder 方向相符；命令值、F6 整數 RPM 欄位與回讀分開記錄。
- 每次停止都有可核對的停止命令結果、零速／穩定讀回及失敗處置；不把「request 已送出」當成「機械已停止」。
- 兩軸的 driver enable/disable 狀態均有 readback；機械保持／解除保持觀察有明確結果和安全限制。沒有合適物理量測時，不宣稱實際 torque 數值。
- 有一份可追溯到實際 source/release、原始資料和 checksum 的 Phase 0 驗收紀錄；尚未通過的項目明確列出。

## 邊界

- 不恢復已被 `T_ref` 搜尋取代的速度 cap 階梯，也不要求 960°/s。
- 不做高速、長行程、雙軸同動、Encoder rate qualification 或 Phase 1 `T_ref` 搜尋；Phase 1 所有動態接收與運動驗收統一依 [P1-HW](02-tref-motion-planning-and-phase1.md)，[01](01-encoder-feedback-and-auto-return.md) 只提供歷史證據與分析背景。
- 未完成 clearance 和本次 fresh preflight 前，不執行任何馬達動作。解除保持力矩前須確保機械支持和回復方式。
