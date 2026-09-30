# Pan/Tilt Gimbal Phase 1 實作與研究回報

## Phase 1 範圍

本 worktree 實作每軸獨立限制、A→B 時間規劃摘要、雙軸連續 waypoint 路徑、100／200／500Hz 命令排程量測，以及 9:31 原始資料的可重複重算工具。原有 F6 單軸速度控制保留。

工作目錄：`/Users/chenliangyu/.codex/worktrees/gimbal-phase1/pan-tilt-gimbal`
分支：`codex/gimbal-phase1`

這是程式與資料研究結果，不代表已部署到 Lyra。本次沒有切 GPIO17、下馬達命令或進行 200／500Hz 實機測試。

## 9:31 基線資料重算

來源是主工作目錄的 `experiments/position-control-20260930-attempt10-scurve-status-cache-seed-20260930/full-post-fix/`。分析前驗證 `SHA256SUMS-FINAL`，20 個檔案全部通過。重算工具：[`gimbal_position_experiment_report.py`](../tools/gimbal_position_experiment_report.py)。

測試時間為 2026-09-30 04:29:03–04:38:33（台北），共 570.6 秒。固定設定是 Pan/Tilt 速度上限各 15°/s、加速度 20°/s²、jerk 80°/s³，位置迴圈要求 100Hz。

| 測試內容 | 數量 | 各動作完成與 Encoder 到位確認時間合計 | 最大絕對端點誤差 Pan / Tilt |
|---|---:|---:|---:|
| 隨機目標往返 | 10 組、20 段 | 328.7 秒 | 0.0844° / 0.0750° |
| waypoint 路徑與返回 | 12 點加返回、13 段 | 160.9 秒 | 0.0688° / 0.0613° |

兩類動作合計 489.6 秒；與整輪相差約 81.0 秒，這段包含啟動、pilot、階段間等待及清理，不能視為單一馬達移動時間。

| 軸 | 活躍軌跡更新率 min / mean / max | 各段 p95 間隔範圍 | 最大相鄰間隔 | Trace 序號連續 |
|---|---:|---:|---:|---:|
| Pan | 98.876 / 99.768 / 100.230 Hz | 10.786–13.603 ms | 22.965 ms | 38/38 |
| Tilt | 99.053 / 99.758 / 100.109 Hz | 11.134–13.412 ms | 37.957 ms | 38/38 |

重算時沿用原 runner 的活躍門檻（速度大於 0.02°/s、加速度大於 0.05°/s² 或 jerk 大於 0.5°/s³），排除軌跡結束後約 2Hz 的端點保持命令。這一步很重要：若把保持命令一起計算，Pan 的平均會被誤算成 36Hz、最大間隔會被誤報約 550ms，無法代表規劃期間 F5 更新率。

原始資料證實這輪有良好的端點重複精度，且 Pi 在活躍軌跡期間平均接近 100Hz；它沒有證明每個週期都精準 10ms，因為仍出現 23–38ms 的間隔。當時的 12 點路徑每個 waypoint 都等 Encoder 到位才發下一點，所以不能用來證明「中間不停止」的連續路徑已通過。

IMU stream 有 30,103 筆、平均回報 52.77Hz、SSE 序號缺口為零。主機收到資料的最大間隔是 1.097 秒，但對應感測器時間戳間隔沒有拉長，代表這是串流接收停頓，不是感測器取樣中斷。整輪最大感測器時間戳間隔約 28.85ms，observer 累計一筆陀螺儀時間差估計；該估計不是硬體 FIFO 的精確遺失數。資料內沒有麥克風或高頻平台振動量測；位置 trace 是 Pi 排程並送出的 F5 目標，不是連續 Encoder 動態，因此不能據此宣稱實際機械速度／加速度完全跟上，也不能宣稱震動或噪音改善。

## Phase 1 程式變更

- Pan、Tilt 可各自設定速度、加速度、jerk 和角度包絡。設定由 `GIMBAL_PAN_*`／`GIMBAL_TILT_*` 程序環境變數讀取；速度上限最高 960°/s，預設仍是兩軸 15°/s、20°/s²、80°/s³。既有 F6 控制語意不變。
- A→B 的 rest-to-rest 控制沿用既有七段式 jerk-limited S 曲線，新增規劃時間和取樣峰值回報。短距離未達 cap 時顯示「cap 未達」，不把設定 cap 當作實際峰值。
- 新增雙軸共用時間軸的 waypoint 規劃。它在固定的點列幾何上選取一個共同時間尺度；起點和終點停穩，中間點連續通過，反向軸可在該點停一下。回傳每軸速度、加速度與 jerk 規劃峰值、總時間、cap 是否達到及雙軸同時停穩的中間點。
- 面板新增 JSON waypoint 路徑與更新率選擇器。100Hz 仍是預設；200／500Hz 是可選的量測目標，不會自動提高任何一軸的速度 cap。
- API 記錄實際 F5 成功寫入間隔、CAN 寫入耗時、排程 tick、忙碌 tick 與 missed deadline；忙碌略過的當期命令會同時計入 miss 與 command loss，避免低報。F5 trace 也保存規劃速度、加速度與 jerk；軌跡期間以 10Hz 讀 `0x32`，另存 Encoder 到位讀回。
- 新增資料報表工具：先驗證來源 manifest，再 streaming 解析 JSONL；校驗不符即中止，且不會改動來源實驗檔。
- 新增研究 session runner 和 session API。開始前檢查唯一 CAN owner、兩軸狀態、GPIO17、IMU、新鮮系統健康資料與至少 1GiB 可用空間。運動中每 0.5 秒及每次移動前重查 GPIO17、IMU、新鮮系統健康資料；互鎖失敗會停止並封存，不進入更高速級。它先量 100／200／500Hz，依時序和命令完整性門檻選通過的最高值，之後固定該頻率執行兩軸等值速度 cap 階梯與同步路徑。每組保存命令、0x32、Encoder、IMU、設定、UTC／monotonic 時間、摘要及雜湊；失敗和取消保留部分資料。環形 trace 的淘汰計數只作記錄；只有尚未收集的序號被覆蓋時才判定證據不完整。
- `GET /api/experiment/motion-speed-ladder/{status,manifest,artifact}` 提供狀態和封存資料。`tools/gimbal_motion_speed_ladder_fetch.py` 將完整 session 匯入忽略的 `experiments/research/<session-id>/`，並逐檔驗證 manifest、SHA256SUMS 與 SHA-256，不覆寫已存在的 session；遠端 manifest 不能占用保留檔案名稱，也不能建立檔案／資料夾前綴衝突。
- 發布 runtime 清單與 Lyra preflight／runtime readback 已加入新 runner；舊版 API 沒有 runner status 欄位時，允許作為無此功能的閒置版本通過 preflight。新版本 readback 則必須確認 session idle。
- 新增 profile summary 測試，確認速度 ramp 的峰值回報使用角速度／加速度／jerk，而非積分後的位置分量。

## Deviations 與未驗證項目

- 影片功能未納入。專案 `AGENTS.md` 明確規定 Pi Camera Module 僅即時監看、不錄影；因此這次沒有新增影片錄影或 sidecar。
- 更新率工具與規劃器尚未發布到 Lyra，因此沒有在硬體上比較 100／200／500Hz，也沒有開始升速階梯。主 checkout 的 release 流程要求可驗證的固定 commit；依專案規範，本任務不自行 commit。
- 分軸限制目前是程序環境變數，未由面板直接修改，避免操作者在運動前透過 UI 任意放大限制。
- 階梯測試保留相對參考點的 Pan ±60° 與 Tilt ±180° 固定抽樣範圍。Tilt 的位置控制本身仍使用當前 Encoder 可表示的完整 signed 24-bit 範圍；±180° 是研究路徑範圍，不是新的 Tilt 限位。
- 連續 waypoint 路徑只有離線規劃與 API 測試，沒有實機資料證明轉角時的機械平順度、跟隨誤差或噪音。
- Session runner 已完成程式與資料封存工具，但沒有執行任何實機測試；Phase 2 只執行研究與分析，除非實驗被程式或部署問題阻塞，否則不改底層控制程式。

## 已替使用者決定

- 保留 100Hz 作預設，因原始實機資料只驗證了這個排程值；200／500Hz 只作顯式選擇。
- 以固定路徑形狀的時間縮放作核心，不採加速度標準差最小化；時間由各軸最緊的速度、加速度或 jerk 限制決定。等值 cap 梯階讓 Phase 2 每輪只改速度 cap。
- 中間 waypoint 不強制兩軸都停，避免回到每點停穩的慢速流程；若單軸在中間點反向，只讓該軸速度歸零。
- 不把 9:31 的 F5 命令 trace 當作硬體連續運動回授，也不以 52Hz IMU 或主觀影片推論噪音／高頻震動改善。
- Tilt 保留多圈的控制座標；研究採固定 ±180° 範圍方便重現與限制每組路程，並不更改 F5 座標範圍。

## 程式驗證

- 全套離線測試：`568 passed`，包含取消停止狀態、finalizing 排他、忙碌 tick 計帳、啟動速度上限、runtime health interlock 受控停止、trace ring 已收集淘汰／未收集缺口、API 400／409／session 路由、runner 完整模擬、封存 checksum、匯入器防覆寫、保留路徑與前綴碰撞檢查、失敗 partial 保存，以及面板 inline JavaScript 語法檢查。
- `uv run ruff check .` 通過；`git diff --check` 通過；`uv run python -m compileall -q src/gimbalctl tools` 通過。
