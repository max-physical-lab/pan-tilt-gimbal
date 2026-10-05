# Pan-Tilt Gimbal TODO / Roadmap

本頁是 Phase 0／Phase 1 的唯一任務索引。每個任務只對一種交付負責；支援文件可保留歷史與技術細節，但不再各自形成重複的驗收路線。

## 範圍與目前證據

- 本次 source audit 基準是 `main` HEAD `9d629c4`（2026-10-05）；本次沒有讀取 Lyra，因此不描述目前實機 runtime。
- Phase 0 尚缺可追溯的雙軸 F6 基線驗收；歷史 F5 測試和 Pan 的部分 F6 測試只能供逐項對照。
- Phase 1 的正式研究流程已整合 rate qualification → bounded `T_ref` search、取消／收尾及 archive；目前計畫沒有正式的實機 qualification 結果。
- Phase 1 reducer 同時使用運動中的 `0x35` telemetry 指標與配對的 `0x31/0x32` 位置／速度讀回。因此 TODO/01 的未完成動態 capture 已吸收到 Phase 1 唯一硬體驗收任務，不再另外開一份 Encoder/F5 實驗。
- 舊 speed-ladder 與 duration-study 硬體 runner 已於 2026-10-05 退役並發布到 Lyra（control-runtime 與 IMU observer，見 TODO/07 完成紀錄）；舊 session 仍可唯讀取得。這不是 Phase 0／Phase 1 的硬體驗收。
- 以上是 repository 計畫與 source 的狀態，不是 Lyra 當下運行版本或硬體通過證據。

## Phase 0／Phase 1 任務清單

| 任務 | 唯一負責的交付 | 不在此任務驗收 | 依賴 |
|---|---|---|---|
| **P0-HW — 馬達基本能力基線** ([00](00-phase0-motor-baseline.md)) | 以現有程式確認 Pan／Tilt 的 F6 正反向、停止讀回、enable/disable 與安全保持／解除保持行為；先引用有效歷史證據，只補缺項。 | 不新增控制程式；不驗收高更新率、`0x35` 收件品質、路徑跟隨或 `T_ref`。 | 每次動作前新鮮 runtime/owner readback、現場機構／線材淨空與可立即停止位置。 |
| **P1-SW — 舊研究動作流程退役** ([07](07-phase1-legacy-study-retirement.md)) | 移除舊 speed-ladder／duration-study 硬體執行入口；保留歷史 archive 唯讀與離線報告；更新測試、操作文件及受支援元件發布／runtime readback。 | 不做馬達動作；不宣稱 Phase 0 或 Phase 1 硬體驗收通過；不做 TODO/06 的通用 API/runtime 大拆分。 | 可獨立執行；須在 P1-HW 前完成並針對最終支援版本讀回，避免硬體研究中途改版。 |
| **P1-HW — Phase 1 整合硬體 qualification** ([02](02-tref-motion-planning-and-phase1.md)) | 單一 Phase 1 驗收涵蓋動態 `0x35` polling／auto-return 收件品質與 F5 共存、100/200/500 Hz qualification、`0x31/0x32` 路徑／停穩證據，以及通過速率後的 bounded `T_ref` 搜尋和重現性。 | 不驗收 Phase 0 基本方向基線；不退役舊程式；不把同一份 capture 再算成 TODO/01 的獨立完成結果。 | P0-HW 通過、P1-SW 發布及 readback 完成；每次移動前都要 fresh preflight 和 clearance/canary。 |

### P1-HW 內部先後

這些是同一個 Phase 1 任務的先後步驟，不是額外 TODO：

1. 對照 TODO/01 的靜止 capture 與 source 證據，不重跑已充分覆蓋的測項；選定並記錄每軸 `0x35` 來源。
2. 在相同單軸短路徑、固定保守設定下，以分開 session 逐一測 polling 與 auto-return。只看動態 `0x35` 的實收時間／來源／間隔／缺口和 F5 寫入時序是否受影響；候選路徑只是刺激，不拿這些 session 判斷 100/200/500 Hz qualification、路徑跟隨或 `T_ref` 結果。
3. 使用正式 `phase1-rate-study`，依序驗收 100、200、500 Hz；每一級依實際 F5 write 和 `0x35` rate/freshness/gap 逐次判定，並以新鮮配對 `0x31/0x32` 讀回判位置品質。不要把設定頻率當實收數據。
4. 只有通過的更新率可進入 bounded `T_ref` search；固定路徑與更新率，完成候選、停穩和重現性判定。

動態 `0x35` capture 和 Phase 1 rate study 共用 Encoder 接收指標，故前者是 Phase 1 任務內的準備步驟；不得把它列為與 Phase 1 qualification 平行、可重複計分的第二個完成項。Phase 1 使用的 `0x35` 來源與每筆原始證據仍須留在同一 session/archive 以便重算。

## 依賴關係

```mermaid
flowchart TD
    SW[P1-SW 舊研究流程退役及發布讀回] --> P1[P1-HW 整合 Phase 1 qualification]
    SAFE[當次 fresh status、機構／線材 clearance、停止預案] --> P0[P0-HW 馬達基本基線]
    P0 --> P1
    SAFE --> P1
    P1 --> OUT[Phase 1 通過後才可進入 Phase 2 production sink]
```

P1-SW 和 P0-HW 是不同交付，可分開準備；但不要在任何實機動作期間發布或重啟相關服務。P1-HW 固定使用 P1-SW 完成後的支援版本，避免一次研究跨越兩個 runtime 版本。Phase 2/3 不屬於本任務集；其後續條件只在 [04](04-phase2-streaming-and-phase3-inputs.md) 記錄。

## 非本次 Phase 0／Phase 1 任務集

- [01 — Encoder 證據與設計附錄](01-encoder-feedback-and-auto-return.md)：保留收發架構、離線分析器和歷史 captures；其未完成動態驗收已併入 P1-HW，不再單獨排程或宣告完成。
- [04 — Phase 2/3](04-phase2-streaming-and-phase3-inputs.md)：即時位置串流及相機／手機／搖桿來源，明確排除於 Phase 0／1。
- [05 — 軟體架構與檔案責任](05-software-architecture-and-file-scope.md) 和 [06 — 五模組重構深度盤點](06-five-module-refactor-deep-dive.md)：更廣的架構工作。TODO/06 Gate 2/3/5 不構成 P0-HW 或 P1-HW 的前置條件；其中舊研究 runner 退役的執行範圍只由 P1-SW 認領。
- [DONE — 已完成計畫](DONE/README.md)：原範圍已驗收且具可核對證據的工作；03 保留歷史編號。

## 完成判定

對程式任務分開記錄 `source`、`tests`、`review`、`integrated`、`released` 和 `runtime readback`；對硬體任務記錄當次 source/release、原始 capture、重算報告和具體物理讀回。程式發布或閒置狀態讀回不等同馬達移動驗收。只有該任務自己的條件和證據都齊備，才可標完成；不得用另一任務的部分證據代替。
