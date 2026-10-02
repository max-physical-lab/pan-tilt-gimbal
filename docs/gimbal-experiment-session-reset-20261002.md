# 2026-10-02 實驗 session 資料重置

依使用者要求，Oscar 主機上的忽略資料 `experiments/` 歷史 session 一次清除，從新 Phase 1 研究規程開始。清除前先從 Lyra 唯讀讀回：速度階梯 session 為 failed、沒有目前組別；Pan／Tilt 驅動器 CAN 使能均為關閉，Encoder 速度讀回均為 0。沒有為清理資料下達馬達命令或切換 GPIO。

清除範圍：根目錄的 `position-control-*` 實驗目錄、`raw-pi/`、`reports/`、`research/` 及 `motor2-360-2026-09-28.json`。共移除 1,636 個檔案、6,444,986,920 bytes（約 6.4 GB），包含未完成／partial session 和舊分析輸出。這些路徑不可從 Git 還原，符合重新開始的要求。

保留 `experiments/deployments/` 發布收據，因為它們用於識別 Lyra 目前安裝來源及安全回復，不屬於運動研究 session。其餘 session 輸出目錄已重建為空的 `experiments/research/`。新的實驗方法以 [`gimbal-motion-phase1-study.md`](gimbal-motion-phase1-study.md) 為準。
