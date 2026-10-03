# `T_ref` 姿態路徑規劃與 Phase 1 研究

程式檔案拆分和品質門檻遵守 [05 — 軟體架構與檔案責任](05-software-architecture-and-file-scope.md)。

## 目的

讓使用者用一個可跨路徑長度比較的速度尺度調整雙軸姿態移動，不直接設定每次動作的秒數。Phase 1 要找出：固定路徑下，位置命令更新率和 `T_ref` 對實際到位、平順性及可重現性的影響。

## 初步檔案範圍

- 純幾何／時間尺度：新增獨立小型 module，負責單位球路徑長度與 `T_ref` 換算；`src/gimbalctl/motion.py` 保持純數學和可重用 planner，不加 HTTP、CAN 或 archive。
- 運動執行：目前 `src/gimbalctl/motion_runtime.py` 混合 profile、位置狀態、tick、feedback、correction 和 trace。先以 contract tests 保護現有行為，再依責任抽成 profile、position state machine、feedback/settle observer、setpoint scheduler、metrics/snapshot；原入口可暫留薄 facade，逐步遷移 callers。
- 研究 workflow：目前 `src/gimbalctl/motion_duration_study_runtime.py` 一個類別包攬 session lifecycle、group 執行、準備／釋放、等待到位、取 trace 和封存。拆成 typed session config/state、study coordinator、group executor、capture、acceptance、archive/report collaborators。
- 舊速度 cap 階梯：`motion_speed_ladder_runtime.py` 停止新增功能；後端 route/facade、舊測試和 legacy artifact 相容性在確認資料清理與新 API 後分階段移除，不將原功能搬成另一個巨大 runtime。
- API、面板及研究報表只依賴公開的 use-case/schema；不將 path geometry 或統計演算法複製到 `tools/gimbal_control_api.py`、面板 JS 或研究 orchestrator。

## 目前程式進度（未部署、未做實機驗證）

- **Gate 1 純規劃器拆分已完成（僅程式碼）**：commit `fecd41ff93a13f00f19608948116ce7d502defdf` 將原 `motion.py` 拆為 `motion_types.py`、`motion_profiles.py`、`axis_planner.py`、`coordinated_planner.py`。`motion.py` 保留舊 import path 的相容 re-export；`pointing_geometry.py` 已直接依賴協調規劃器。拆分未改規劃演算法，原 11 個 domain／planner 定義的 AST 比對一致；新 domain modules 最大 384 行，且沒有 API、硬體、檔案或儲存依賴。
- **Gate 2 第一個窄切片：位置送出 trace store 拆分（僅程式碼）**：將 F5 位置寫入時間、CAN 寫入耗時、trace ring/cursor/drop 計數，以及更新間隔與分布指標抽至 `motion_trace.py`。`PlannedMotionRuntime` 仍持有鎖並提供時間，CAN 發送和控制狀態也仍留在 runtime facade；speed-readback 與 encoder-feedback trace 尚未拆分。舊 snapshot 欄位順序、位置 trace 欄位順序、ring 容量與序號語義由 contract/unit tests 固定，並把新模組加入 API identity 與 monolithic release/deployer 精確檔案閉包。這只是 Gate 2 的第一個責任切片，不代表整個 runtime 拆分完成。
- **Gate 2 第二個窄切片：速度與 encoder trace storage 拆分（僅程式碼）**：把 `0x32` 速度回讀和 `0x31` encoder 回讀的 ring、序號、丟棄計數、cursor snapshot 與 reset 放入 `motion_trace.py` 的專用 storage collaborators。時間戳、runtime lock、回讀值解讀、settle 判斷、速度推導及 endpoint correction 仍由 `PlannedMotionRuntime` 負責。保留 update-feedback 使用最後一列（即使是錯誤列）、motion encoder 速度使用最近有效成功列，以及 correction 註記原回讀列的行為；`deactivate_all` 仍只清速度列與峰值、不重設速度序號／丟棄計數，也不清 encoder trace。新增測試鎖住 8192 容量、序號／丟棄、snapshot key 順序與這些生命週期語義。此切片不改 public runtime methods、CAN/API 流程或實機行為，也不代表完整 runtime 拆分。
- **Gate 2 第二切片驗證**：位置、速度、encoder trace 的 focused runtime/store tests、release identity 與 monolithic artifact/hash closure 指定測試共 56 passed；修改範圍 Ruff 與 `git diff --check` 通過。未跑全 repo 測試，未發布、未操作實機；此切片沿用第一切片已完成的 control-runtime artifact closure。
- **Gate 2 第三個窄切片：位置座標數學拆分（僅程式碼）**：將 platform-degree／encoder-count 換算、保留 Python `round()` ties-to-even 行為、signed-24-bit F5 可表示性與對稱推導範圍抽到純 `position_coordinates.py`。`MotionAxisProfile` 只提供 encoder resolution 和軸齒輪比作 adapter；runtime 保留機械軟限位決策、waypoint/latest-wins admission、逐 tick fault、generation 與原錯誤字串。F5 command representability 與機械安全範圍分開描述；encoder signed-48-bit reference 保持完整、不截斷。API identity、local/embedded control-runtime artifact closure 和 hash pin 已同步納入新模組。
- **Gate 2 第三切片驗證**：位置轉換、motion runtime contract、trace、release identity 與 monolithic artifact/hash closure 的 focused tests 共 67 passed；修改範圍 Ruff 與 `git diff --check` 通過。未跑全 repo 測試，未發布、未操作實機。
- **Gate 2 第四個窄切片：軸 profile 與 F5 速度欄位拆分（程式碼完成）**：將不可變的 Pan/Tilt profile、明確輸入 environment mapping 的 profile builder，以及 subdivision 與 F5 整數速度欄位換算抽至 `motion_axis_profiles.py`。`motion_runtime.py` 保留 import-time `os.environ` 預設及相容匯出 wrapper；軸運動狀態、規劃、feedback、settling 與動態限制重設仍由 runtime 管理。保持 Pan/Tilt 的 0.97 panel scale、實驗 1.0 scale、速度上限 960°/s、1–256 subdivision（預設 16）、有限 `(0,1]` speed scale、`floor(value + 1e-9)` 與低於一個 F5 單位即拒絕；不新增 acceleration/jerk 上限。新模組同步加入 API identity、local/embedded release artifact closure、閉包測試及發布文件。`tests/test_motion_axis_profiles.py` 與 `tests/test_motion_runtime.py` 共 73 項通過；速度階梯、release identity 與非 camera release focused set 共 200 項通過；修改檔 Ruff 與 `git diff --check` 通過。包含 camera tests 的 broader focused run 為 201 passed、4 failed；4 項是基底既有 camera-stream engine hash pin 不符（檔案雜湊 `697a9356…`、核准值 `fc82af9b…`），本切片未改 camera release 路徑。此切片未部署或做實機驗證；根 checkout 的 runtime-status artifact 清單由整合階段另行更新。
- **Gate 2 第五個窄切片：position feedback 純計算拆分（程式碼完成）**：新 `position_feedback.py` 用 frozen inputs/results 純計算 Encoder 相對位置與目標誤差、F6 RPM→平台角速度、stationary/tracking sample counters，以及 motion Encoder 最近有效回讀列的速度與間隔；`dt <= 1e-6` 時速度維持 unavailable。runtime 保留輸入驗證、上一 trace row／最近有效 row 的選擇、lock、trace append/error 與原列修正、endpoint correction replan/generation，以及雙軸共同 settle 狀態。新增 characterization 鎖住 read-error 列緊接在有效位置列後時，settle stationary counter 仍歸零；既有 motion Encoder trace test 鎖住速度計算略過穿插的 read-error row、使用最近成功列。相關 position feedback、runtime、speed-ladder、release identity 與非 camera release tests 共 193 passed、5 deselected（以 `-k 'not camera'` 排除）；control-runtime artifact closure/hash 三項定向測試通過；修改 Python 檔 Ruff、`git diff --check` 通過。control-runtime deployer engine 雜湊已按最終 bytes 更新為 `8bf8b143…`。未部署、未操作實機；root checkout 的 runtime-status artifact 清單由整合階段另行更新。
- **驗證紀錄**：planner 相關測試 199 項通過；全 repo `uv run ruff check .` 與 `git diff --check` 通過。全 repo `uv run pytest -q` 為 909 passed、4 failed；4 項都在 `tests/test_gimbal_release.py` 的 camera-stream adapter hash pin 測試，指向基底已提交 engine 檔案雜湊 `697a9356…` 與核准雜湊 `fc82af9b…` 不符，與 planner 拆分無關。此 Gate 沒有部署或操作實機。
- `src/gimbalctl/pointing_geometry.py` 已提供並測試保留 Pan/Tilt winding 的座標路徑長度，以及 `T_ref × L / π` 換算。
- operator 路徑 API 已採用 `t_ref_seconds` 和 `update_rate_hz`；起點取自兩軸已擷取參考後的 settled software pose，兩軸以一次耦合規劃請求送出。
- API status 只在上述 request contract 可用時宣告 `capabilities.t_ref_path_scaling: true`。回應會列出路徑長度、推導的 requested duration、planner configured-limit minimum，以及 requested duration 是否低於該 minimum；這些數值描述規劃輸入與計算，不代表安全時間或實機已達成時間。
- operator request 不接受 `requested_duration_seconds`；既有研究內部的 duration 欄位仍由研究 owner 限制。相同起終點不建立零時長 planner；單位球長度為零但馬達座標改變時明確回報 scale 不受支援，不改用其他尺度。
- **仍待完成**：`motion_runtime.py` 的職責拆分；以 `T_ref` 為輸入的 Phase 1 session／執行／資料封存 workflow；Lyra 發布及運行版本讀回；實機更新率與最快可重現 `T_ref` 研究。Gate 1 只完成純 planner 模組整理，不代表上述工作已完成，也不代表已完成實機驗證。本段只記錄 repository 程式能力。

### 歷史封存與離線重算

- `tools/motion_duration_study_report.py` 是唯讀離線報表入口；manifest 存在時會驗證其涵蓋的全部檔案，再從 `groups.jsonl`、逐 move 的 `position-axis-N.jsonl` 與 `encoder-axis-N.jsonl` 重算可證明的欄位。部分 session 缺 manifest 時仍可報告，但完整性會標為不可得。範例：`uv run python tools/motion_duration_study_report.py <session-dir> --format json`。
- 報告分開標示規劃時間、F5 命令 trace 跨度／間隔分布與 CAN 寫入耗時、Encoder settle snapshot 時間、raw Encoder 終點誤差與跟隨誤差。缺少必要 trace、起點或時間戳時會輸出 `unavailable`；manifest 不符時拒絕分析。
- 舊的 duration study 若沒有記錄操作者輸入的 `T_ref`，工具只會在 path 長度與 planner duration 都可重算時提供 `derived_scale_equivalent`，不把它冒稱為原始輸入或實機到位時間。
- 2026-10-03 的研究資料重置已刪除 39 個舊 session 原始目錄。保留的歷史進度摘要仍列有那些 session ID 和彙總數值，但 raw archive 已不在；這些舊彙總不能由現存 trace 重算，不能當成此 reader 的驗證 fixture 或本次重新核實的實驗結果。清理範圍以 [完成紀錄](DONE/01-research-data-reset.md) 為準。

## `T_ref` 定義

- 姿態目標為 Pan/Tilt 共同形成的相機指向；路徑幾何先投影到單位球上的視線路徑，長度為 `L` 弧度。
- `T_ref` 定義為沿相同規劃曲線和起終點停穩規則，走完單位球上的 `π` 弧度所需的參考時間。
- 固定路徑形狀與時間參數化時，距離 `L` 的規劃時間為：`T_path = T_ref × L / π`。相應速度尺度為 `π / T_ref` rad/s。
- 若 Tilt 為視線仰角，球面微分距離為 `ds² = dTilt² + cos²(Tilt) × dPan²`。實作需先固定角度座標、軸旋轉順序及正負方向；若路徑在完整相機姿態上定義，需評估 SO(3) 姿態距離，不能把球面視線距離誤稱為完整相機姿態距離。
- 路徑長度不能單獨決定峰值速度；相同 `L` 但 waypoint 形狀不同會有不同曲率／軸分配。規劃曲線的起終點條件、waypoint 連續性和速度尺度需固定後再比較。
- 面板只暴露 `T_ref`，不再提供每次運動的直接 duration 欄位。API 可記錄由 `T_ref`、路徑長度及曲線算出的實際規劃時間，供復盤使用。

## 規劃器工作包

- **Gate 1 — 純規劃器 domain 拆分：完成**。成果、相容匯出與驗證範圍記於「目前程式進度」；本 Gate 不包含 runtime 重構、session workflow、發布或實機研究。
1. **幾何與 API 垂直切片已完成程式實作**：幾何單元測試涵蓋同 Tilt 純 Pan、純 Tilt、斜向路徑、零距離、跨 Pan wrap 和 Tilt 多圈；operator API 以 captured-reference unwrapped Pan/Tilt 座標計算 `L`，並測試 `T_ref`、更新率、zero cases 和 planner minimum diagnostics。尚須完成下列 planner/runtime、發布及實機工作。
2. 將姿態目標、路徑長度、`T_ref` 映射到現有 jerk-limited 參考曲線；沿用成熟路徑核心，不另造最小加速度標準差演算法。
3. 起點與終點停穩；多 waypoint 中間點連續經過，不預設逐點煞停。對各軸反向、Pan wrap 和 Tilt 多圈定義清楚的路徑選擇規則。
4. 將雙軸 setpoint 按同一時間尺度協調，保持視線路徑幾何；分別記錄各軸的參考角度、規劃速度、F5 目標座標與 Encoder 實際位置。
5. 允許只更新靜態目標時由規劃器平滑轉向新目標；新目標取代舊目標採 latest-wins，不排隊執行過時目標。
6. 安全範圍以真實機構、使用者確認的工作空間和 F5 座標可表示範圍作為保護條件；不把舊的速度 cap 階梯或 arbitrary acceleration/jerk cap 當成性能目標／面板旋鈕。硬體通訊、停止和驅動器本身必要限制仍須保留。

## Phase 1 研究規程

### 固定條件

- 固定軸校正、起點、路徑 waypoint、規劃曲線版本、伺服設定和 CAN owner。
- 每次 session 在兩軸擷取當下 Encoder 參考，不執行歸位或重設馬達零點。
- 操作者確認機構路徑安全；先分軸，再做雙軸耦合路徑。
- 更新率候選固定為 100、200、500 Hz；若實測傳輸能力顯示另一個頻率值得測，記錄為額外候選，不覆寫原級距。
- 檢查之前核准的一次性 session 清理範圍與清理紀錄；新 session 一律唯一 ID、禁止覆寫。

### 研究步驟

1. **量測更新率**：選一條保守 `T_ref` 的固定短路徑，依序測 100／200／500 Hz；一次只改位置發送更新率。回報實際 F5 寫入頻率、間隔分布、deadline miss、Encoder age／收到頻率、軌跡跟隨誤差和端點結果。
2. **選定可用更新率**：以實際發出的命令和有效 Encoder 回讀判斷；不能用設定值代替實測。若 500 Hz 設定實際只送出 300 Hz，就明確列 300 Hz 實測結果。
3. **壓低 `T_ref`**：固定路徑與通過的更新率，先用較大步幅降低 `T_ref` 找到可重現區間；在通過／失敗邊界細調，不以某個指定峰值角速度作通過條件。
4. **重複性**：候選設定至少連續三次相同起返，驗證 encoder 到位、實際到位時間、跟隨差和 CAN 資料品質；通過後再跑不同長度／方向路徑與雙軸同步。
5. **組間釋放**：每組結束確認靜止後解除保持力矩，減少閒置發熱；下一組重新確認目前角度、CAN 狀態、電源狀態和參考座標。

## 資料與判讀

- 原始資料至少有：程式版本／設定雜湊、軸校正、起終點與 waypoint、`L`、`T_ref`、推導規劃時間、命令設定／實際間隔、CAN 寫入時間、Encoder raw counts／接收時間、`0x32` 回讀、fault／missed deadline、端點誤差、端點首次到達時間、停穩時間與組間解除保持結果。
- 原始 trace 不可覆寫；摘要及圖表由 trace 重算，存檔列 SHA-256。失敗及取消的局部 session 也保留。
- 「命令規劃完成」、「Encoder 首次到達目標」、「encoder 停穩」、「保持解除」分開計時。不可將等待回授的時間全算成機械移動時間，也不可把規劃曲線時間說成硬體已完成時間。
- Phase 1 只研究高速、平順到位及重現性；本輪不分析噪音、IMU 或震動。Camera 僅供面板即時查看，不錄影。
- 每個歷史結論標註證據等級：規劃輸出、實際 TX、驅動器回讀、Encoder 差分、端點停穩；缺少運動中 Encoder 資料就不能宣稱量得真正峰值。

## 完成條件

- `T_ref` 的幾何與時間換算經單元測試，面板／API／報告採一致單位與語義。
- 更新率與速度尺度分開可控、分開測量；結果能從原始資料重現。
- 公布目前最高穩定更新率、最快可重現的 `T_ref`、對應路徑範圍和實際停穩時間；不外推到未測軸／路徑。
- 新版實驗工具由現有研究 API 和 CAN owner 執行；停止、取消、資料封存與組間解除保持均有可驗證讀回。
- 研究 runner 已是薄協調層；規劃、硬體動作、回授分析和 persistence 可由 fake clock/CAN/archive 分別測試，無新增 god file 或跨層 import。
