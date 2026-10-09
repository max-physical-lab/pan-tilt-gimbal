# 2026-10-02 實驗 session 資料重置

依使用者要求，Oscar 主機上的忽略資料 `experiments/` 歷史 session 一次清除，從新 Phase 1 研究規程開始。Oscar 清理前先從 Lyra 唯讀讀回：速度階梯 session 為 failed、沒有目前組別；Pan／Tilt 驅動器 CAN 使能均為關閉，Encoder 速度讀回均為 0；Lyra 的 control service inactive，IMU capture status 為 complete。沒有為清理資料下達馬達命令或切換 GPIO。

清除範圍：根目錄的 `position-control-*` 實驗目錄、`raw-pi/`、`reports/`、`research/` 及 `motor2-360-2026-09-28.json`。共移除 1,636 個檔案、6,444,986,920 bytes（約 6.4 GB），包含未完成／partial session 和舊分析輸出。這些路徑不可從 Git 還原，符合重新開始的要求。

Lyra 的 `/var/lib/pan-tilt-gimbal-imu-observer/experiments/` 原有 230 個 session 目錄、1,506 個檔案、6,249,512,442 bytes（約 6.2 GB）；現在只剩空資料根目錄。兩邊合計清除約 12.7 GB 研究原始資料與報表。

保留 Oscar `experiments/deployments/` 發布收據及 Lyra 的 control program，因為它們用於識別已安裝來源及安全回復，不屬於運動研究 session。Oscar 的 session 輸出目錄已重建為空的 `experiments/research/`。新的實驗方法以 [`gimbal-motion-phase1-study.md`](../gimbal-motion-phase1-study.md) 為準。

移除舊 9:31 分析報告、速度 cap screening 規程與低速震動調查文件；它們依賴已刪除的非穩態 session 或已取消的研究方向，不作為新研究基線。
