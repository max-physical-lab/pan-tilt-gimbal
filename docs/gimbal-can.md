# SERVO42D 雲台 CAN 控制

`src/gimbalctl/can/bus.py` 與 `tools/diagnostics/can_probe.py` 是 Pi 端的最小控制層，
使用 CANable 的 SLCAN 介面，不依賴 `can-utils` 或 `python-can`。

## 連線狀態與 CAN 擁有者

本文件不保存「目前在線／離線」結論；CAN、馬達電源與服務狀態會改變。日常狀態使用 Lyra
當下的唯讀 `GET /api/status`，確認資料新鮮度；若運行的是 split API，也核對 control-owner
身分。舊版單體回應未必有該欄位，須先辨識實際 API 版本。CAN 500 kbit/s、SLCAN 460800 baud
是程式設定，不證明現場目前值；驅動器工作模式也不能只靠網頁或磁碟設定宣稱已讀回。

split 架構下，`pan-tilt-gimbal-control.service` 是 CAN owner；舊版單體 API 仍可能持有
CANable。以當下程序與服務讀回為準。`tools/diagnostics/can_probe.py` 會直接開啟 SLCAN 序列埠，不能與
API／控制核心同時執行。一般狀態確認不需要另開 probe；直接診斷時先停止唯一 CAN owner，
再讓單一診斷程序取得裝置。

## 讀取狀態

日常狀態透過已運行 API 的唯讀 `GET /api/status` 取得。直接 probe 必須在 Lyra 上、使用該
部署實際採用的 Python 環境執行；不要從 Oscar 對著不存在的本機 CAN 裝置執行，也不要猜
`/dev/ttyACM0`。若是本機模擬或測試環境，按根目錄 [`AGENTS.md`](../AGENTS.md) 使用 `uv`。

## 修正兩台 CAN ID

不能在兩台同時使用相同 ID 時直接改其中一台；同一個設定命令會同時送到兩台。

安全做法：關閉馬達電源，暫時拔掉其中一台驅動器的 CAN H/L，重新上電後把仍在線
的驅動器設為 `0x02`，再斷電接回 CAN H/L。另一台保留 `0x01`。

```bash
uv run --python 3.13 python tools/diagnostics/can_probe.py \
  set-id --node-id 1 --new-node-id 2 --execute
```

重新接回後再執行 `status`；預期會得到獨立的 ID `0x001` 與 `0x002`，各只有一個
encoder responder。

ID 分離後不代表必須重設驅動器工作模式。模式設定是寫入驅動器的持久設定，不要把
`SR_vFOC` 當成預設推薦值或在每次開機時重設。2026-09-27 的 Pan 低速 A/B 測試支持
`SR_CLOSE`（mode `4`）較穩；Tilt 的低速 A/B 尚未驗證。只有明確要更改並記錄本次模式時，
才使用手冊定義的命令；SERVO42D 不提供可依賴的模式讀回時，需保留外部設定／實驗證據。

```sh
uv run --python 3.13 python tools/diagnostics/can_probe.py \
  set-mode --node-id 1 --mode 4 --execute
```

## 移動測試

只有在兩個 ID 不撞號、且雲台機械範圍已確認後才可執行：

```bash
uv run --python 3.13 python tools/diagnostics/can_probe.py \
  move --node-id 1 --degrees 1 --speed-rpm 10 --acceleration 32 --execute
```

結果會同時列出命令前後 encoder count、馬達軸角度、實際 delta 與驅動器回報的
position error。這裡的度數是
SERVO42D 馬達 encoder 軸角；若雲台有齒輪減速，還需要再套用實際傳動比，才是
相機本體角度。

## 軟體中的兩層控制分工

GPIO 與相關硬體分工見本文件下方；Pi 主機板風扇另見
[`docs/pi-board-cooling.md`](./pi-board-cooling.md)。本 repo 沒有可作為現行硬體接線依據的 LR7843 SVG；
不要使用其他專案或已淘汰的舊圖替代現場確認。

repo 定義兩種互相獨立的馬達控制：

- GPIO17 → LR7843 馬達電源開關。只有明確的人工 API／網頁操作，並帶有
  `manual_confirmation=true`，才會在先嘗試對 ID1/ID2 發送停止與 `0xF3 00` 放鬆後
  把 GPIO17 置低。自動 watchdog、CAN 逾時、讀值失敗、API 重啟與自動恢復流程都
  **不會**改變 GPIO17；它們只會嘗試 CAN 停止、清除速度租約並記錄「停止未確認」。
  恢復 GPIO17 只恢復供電，不會偷偷使能馬達。
- GPIO18（實體 Pin 12）控制的是 Raspberry Pi 主機板散熱風扇，不是馬達風扇。
  控制方式、預設 50°C 全速點、失效保護、PWM 限制與部署狀態見
  [`docs/pi-board-cooling.md`](./pi-board-cooling.md)。不讀馬達溫度、不操作 GPIO17、
  馬達電源或 CAN；兩者完全分開。
  GPIO27（實體 Pin 13）
  已接 IMU 的 INT1；目前 IMU observer 尚未使用這條中斷線，軟體不得把 GPIO27 設成輸出。
- 每顆 SERVO42D 另有 CAN `0xF3` 使能／放鬆：`0x01` 是保持力矩，`0x00`
  是放鬆。這個控制只在 GPIO17 已供電時可用。
- 運動命令回覆模式（`0x8C`）：兩軸設為不回覆（`none`）。2026-10-07 實測：此模式只停掉
  F4/F5/F6（含其停止形式）的 ACK／完成回報；讀取、`0xF3`、`0x01`、`0x82`、`0x8C` 仍回覆；
  設定寫入快閃記憶體、GPIO17 斷電重開後仍保留，因此是一次性設定，不可在每條路徑前後切換。
  原因：SERVO42D 回覆與主機命令同 CAN ID，高頻 F5 串流時兩者同時起送會在資料段碰撞、
  重傳再碰撞，錯誤計數累積到 CANable bus-off（實驗中 RX/TX 整段中斷、軸停在半途）。
  控制 runtime 不依賴運動 ACK（F5／F6 皆單向送出，以 Encoder／`0x32` 讀回驗證）；
  只有 `tools/diagnostics/can_probe.py move` 會先讀 `0x8C`，不回覆時改以前後 Encoder 讀數判定。
  換新驅動器或恢復原廠設定後需在 CAN owner 停止時重設：
  `tools/diagnostics/can_probe.py set-response --node-id <1|2> --mode none --execute`（會讀回確認）。
- 同 ID 單一發話者原則：SERVO42D 的回覆、主動回傳（`0x35` auto-return）與主機命令全用同一個 CAN ID
  （節點位址），仲裁分不出誰先，同時起送就在資料段碰撞。F5 回覆已由 `0x8C none` 關掉；剩下會與主機
  F5 搶線的是 auto-return。2026-10-12 以 F5 500 Hz ＋ auto-return 2 ms 跑路徑，路徑開始後 1.25 s
  兩軸編碼器同時停止，F5 寫入仍全數回報 `success`（只代表位元組進了 cdc-acm 緩衝，不是匯流排確認），
  runtime 要等路徑結束才發現，之後只有重開 Pi 救得回來。碰撞是最可能的機制，但 SLCAN 讀不到 TEC，
  尚無直接觀測。對應規則：
  - `POST /api/motor/encoder-auto-return` 拒絕 `period_ms` 1–3（`0` 關閉、至少 4 ms 才可啟用）；
    benchmark 在真機上同樣拒絕。刻意重現故障時，`tools/gimbal_benchmark.py soak --allow-unsafe-auto-return` 會在請求加上 `allow_unsafe_period: true`，runtime 才放行並記事件 `encoder_auto_return_unsafe_period`。
  - 軌跡運行中，已啟用 auto-return 的軸若 0.25 s 沒有任何 `0x35` 樣本，控制迴圈停止並讓兩軸 fault
    （事件 `can_rx_silent`），不再飛到路徑結束。只判斷軌跡中的軸：規劃終點後的 settle 階段，
    runtime 只在需要時追蹤樣本，列可能停頓 1–2 s。
  - 匯流排判死（連續失敗且沒有軸在線）或寫入 `OSError` 後，recycle 不再等驅動器確認關閉 auto-return
    （死匯流排上收不到，舊流程因此永遠不重開 tty），改為強制關閉並把軸的 auto-return 狀態記為 `unknown`，
    下一個 owner 會先 reconcile 再送任何輪詢；事件 `can_bus_recycle_forced`。強制 recycle 的間隔
    10 s 起每次加倍至 120 s，有軸回應後重算。強制 recycle 能否解除轉接器的 bus-off 閂鎖尚未在實機證實。
  - 開啟匯流排後送一次 `V`（版本）與 `F`（狀態旗標）；SLCAN 轉接器對無法處理的命令回單獨的 BELL
    （`\a`，不帶 CR），舊的接收端因此丟掉緊接其後的真實幀。現在 BELL 被計數並剝除，轉接器回覆的
    `V`/`F` 行記入 `gimbal.encoder_feedback.adapter`（運動中也即時更新）；BELL 變多會記錄事件
    `can_adapter_bell`（每秒最多一筆）。`F` 是否被這顆 CANable2 韌體支援尚未確認，回 BELL 即代表不支援。
  - 要讓主機成為路徑期間唯一的發話者（不靠限制 auto-return 速率），路徑啟動時帶 `encoder_poll_hz`：
    auto-return 保持關閉，由 F5 pacer 隨 F5 格點送 `0x35` 查詢，servo 只在被問時回覆。
    見下方「在 F5 格點上輪詢 Encoder」。

repo 提供 `pan-tilt-gimbal-gpio-safe-off.service`，預期在開機時把 GPIO17 設為低電位；unit
只宣告它排在 API 前，Pi 上是否已啟用、是否確實先執行，必須從當下 systemd 狀態確認。
這個馬達安全腳本不改變風扇控制。獨立 fan service 在來源設定中啟動自動散熱迴圈，停止時
嘗試全速；不重啟馬達 API、不送 CAN 命令。不要從 unit 檔存在推定服務已啟用。
這裡假設 LR7843 模組是高電位有效；若實物模組的 Gate 極性或接法不同，必須先
以萬用電表確認，不可直接把頁面上的「開啟」當成安全保證。

## 面板程式提供的雲台操作

`tools/gimbal_control_api.py` 在 Pi 上提供固定的兩軸 SERVO42D 控制 API，
`tools/gimbal_panel.py` 在 Oscar 上提供網頁並透過 Tailscale 轉送 API。
頁面包含：通常保持開啟的馬達電源（維護選項中才提供明確斷電）、Pi 主機板散熱模式（GPIO18 獨立服務）、
每軸 CAN 保持／放鬆、角速度與靜態目標位置兩種互斥操作模式、停止、目前位置設為座標零點、狀態讀取，
以及不錄影的 camera module 即時畫面開／關。目標位置模式使用 Pi 端位置規劃器；研究 session 不由面板啟動。
它不控制 Nikon Pan-Tilt Gimbal；camera module 只提供 live view。

狀態依手冊分開呈現：

- `0x30`：單圈絕對 encoder 值（0..16383）與 MCU 圈數 carry。
- `0x35`：不受 `0x92` 影響的原始累計 encoder。
- `0x31`：受 `0x92` 影響的歸零後座標。
- `0x32`：即時速度 RPM；頁面另換算成馬達軸角速度（RPM × 6°/s）。

### 單一 CAN 接收分派器與高頻 Encoder 基礎設施

`src/gimbalctl/can/rx_dispatcher.py` 提供唯一的 CAN 接收執行緒，將同一個 `SlcanBus` 的回覆分派給同步交易、非阻塞 0x31／0x32 讀回和訂閱者。`src/gimbalctl/encoder/feedback.py` 在此之上管理 0x35 原始累計 Encoder 樣本：每軸保留帶 UTC／monotonic 時戳、序號、回覆來源與相鄰取樣間隔的有限 ring，並統計讀取週期、資料年齡、逾時、錯誤、回壓和 ring 覆寫。這是未扣 0x92 零點偏移的馬達軸原始計數；它不會自行轉換成平台角度或補償齒輪比。

輪詢由控制擁有者呼叫 `EncoderFeedback.request_poll(node_id)`；它只送出一次 0x35 查詢，不等待回覆。每軸最多保留一筆尚未回覆的查詢；控制迴圈可先讀 `latest()`，再送位置命令，最後要求下一筆 Encoder 查詢。同步交易與 0x31／0x32 單向讀回若逾時、遇到格式錯誤，或寫入結果不確定，會把相同 `(CAN ID, 回覆碼)` 隔離至少 250 ms，且不允許立即重試；隔離期間到達的晚回覆會被丟棄並計入 `quarantined_frames`。清理 auto-return 時可等待隔離到期後再送停用命令。SERVO42D 回覆沒有交易序號，隔離只能涵蓋已設定的延遲範圍；超過隔離窗才到的舊回覆仍無法精確分辨，不能宣稱協定有精確交易配對。

SERVO42D 主動回傳透過 `configure_auto_return(node_id, period_ms=...)` 設定 0x01／0x35；收到成功 ACK 才把設定記為已確認。每軸 `auto_return_state` 明確區分 `unknown`、`disabled`、`enabled`、`uncertain`。新 process 一律從 `unknown` 開始；未知或不確定時拒絕 0x35 輪詢，並把任何收到的 0x35 樣本標成 `source=unknown`，不消耗 polling ticket，也不計入確認 auto-return 的實測頻率。只有 ACK 確認啟用後，0x35 才計為 `source=auto_return`；只有 ACK 確認停用後才允許 polling。停用 ACK 後另保留 500 ms drain window，避免舊串流尾端 frame 被當成新輪詢回覆。

GPIO17 讀回為低時，API 可正常啟動或關閉，不會為了 reconcile 自動供電。此時硬體不一定能回覆 0x01，因此軸狀態維持 `unknown`；這不是「已停用」的證據。GPIO17 讀回為高後，`ApiState.bus_session()` 在 `io_lock → 同一個 CAN owner → feedback config lock → RX transaction` 的鎖順序內，對未知／不確定軸送出 `period_ms=0` 並等成功 ACK，之後才恢復 polling。明確開啟 GPIO17 的 API 路徑也會啟動或重用同一 owner 並執行此 reconcile；它不會另開 CAN 讀取者。

SIGTERM 會進入與 KeyboardInterrupt 相同的收尾路徑。關閉一開始就要求 stationary Encoder capture 停止輪詢，並在背景封存；capture 收尾和 runtime／worker shutdown 並行，不會把最多約 20 秒的封存時間加到停止期限。GPIO17 高時，owner 關閉會先為所有非 `disabled` 軸送出停用命令並等 ACK；若失敗，保留 RX、bus 和 owner 參照，重試總窗口最多 2.5 秒。保守 shutdown 預算為：三個 runtime close 各最多 15 秒、planned-motion settle 最多 15 秒、worker joins 合計最多 7.5 秒、首次兩軸 disable／ACK 最多按 3 秒計、重試窗口 2.5 秒，以及最後一次在途 close 預留最多 1.9 秒並向上取整為 2 秒，合計 75 秒。CAN owner reaper 也從 shutdown 起算 75 秒；capture worker 未結束時不會拆 owner 或 bus。這為 repo unit 設定的 90 秒 `TimeoutStopSec` 保留至少 15 秒餘裕，還不含持鎖中的請求、CAN transaction 和 HTTP worker drain。

repo 內的 `pan-tilt-gimbal-api.service` 與 `pan-tilt-gimbal-control.service` 範本都設為 `TimeoutStopSec=90`，為上述 75 秒的保守明確等待留出至少 15 秒餘裕。API 範本目前啟動 facade，control 範本目前啟動 split core；支援的 monolithic release 也可能由 API service 執行同一份 `ApiState.close()`。兩份範本的設定只說明 repo 交付的停止期限，不證明 Lyra 現在安裝或運行哪個 owner／unit。這兩個 unit 檔目前不在受支援 control-runtime release 的精確 artifact closure 內，且 API component 的 apply 不受支援；本次 unit 變更只更新 repo source，不能經目前 release 流程部署。90 秒也不是硬上限：systemd 到期強制終止，或 lock、在途 CAN transaction、HTTP worker drain 超時，都不代表 clean close。GPIO17 低時則記錄並保留 `unknown` 後釋放 RX／bus，不聲稱裝置設定已確認停用。重試期限用完仍沒有 ACK，shutdown 結果是不確定。自動回傳頻率受驅動器、CAN 仲裁和其他同 ID 回覆影響，設定週期不等於實際收到週期。

現有 monolithic `ApiState.bus_session()` 會在同一個 `SlcanBus` 上組裝並管理 `CanOwnerRuntime`、單一 `CanRxDispatcher`、`EncoderFeedback` 和有界 TX 入口；沒有第二個序列埠讀取者。唯一的額外程序是 F5 定時子程序（`src/gimbalctl/can/f5_pacer.py`）：它繼承同一個 tty fd，只負責寫入；附掛期間是唯一的寫入者，`SlcanBus.send` 會把每一幀 relay 給它。非唯讀 opcode（0x00、0x01、0x30–0x3F 以外）會先 fence 該節點已排入的串流幀。子程序在 `drop()` 中先於 owner 與 bus 關閉，因為它持有 fd 的期間 flock 不會釋放，bus 無法重開。設計與失效語意見 [`gimbal-motion-control-design.md`](gimbal-motion-control-design.md)。無子程序時（`GIMBAL_F5_PACER=0` 或啟動失敗），每個位置 tick 先發最新 F5，再記錄前一筆已收 Encoder 快照，最後才盡力排下一筆 0x35 輪詢；有子程序時，F5 已提前排入，迴圈每趟只做遙測與輪詢（路徑帶 `encoder_poll_hz` 時，輪詢改由 pacer 隨 F5 寫出，迴圈不再用 timer 輪詢該路徑的軸）。timer 輪詢遇到 TX 忙碌會立即丟棄；輪詢寫入預算最多佔該 tick 週期 10%，並且不超過距下一 tick 餘裕的一半；每軸最多一筆輪詢待回覆。預算不足時不發 query。SLCAN 的 TX lock 等待和實際寫入共用 caller timeout。此快照是可追溯 telemetry，沒有回饋到 trajectory planner，不能稱作閉迴路控制。RX 執行緒持續分派 0x35，狀態與原始實驗讀值保留實收 UTC／monotonic 時間、序號、來源和 age。F5 和輪詢寫入耗時由 TX snapshot 分開統計。

RX dispatcher、Encoder feedback、TX scheduler 與 owner 的 monotonic deadline 使用同一個可注入時鐘邊界；正式運行預設仍是系統 monotonic clock。這讓 deadline、回覆隔離窗、late-response 判定及寫入時間戳能在離線測試中以可控時間重現。執行緒的 condition wait 與邏輯 deadline 分開；測試可注入推進假時鐘的 waiter，無回覆 timeout 和 quarantine 到期仍會確定結束。被隔離的 response key 不會再送交任何訂閱者，隔離到期後才恢復分派；這不增加 SERVO42D 回覆的交易序號，也不改變實機協定。

位置軸在移動期間也會把 owner ring 中新收到的 `EncoderSample` 寫入 motion encoder trace；同一 CAN owner 內依 0x35 sequence 去重，保留 CAN RX 的 `received_at_monotonic`，並另記程式觀察時間與非負 `sample_age_seconds`，不把延遲排隊的舊樣本偽裝成即時資料，也不設新鮮度拒收門檻。poll 與 auto-return 都走此接收路徑，trace 保留原始 `source` 和來源 sequence。這些 0x35 row 是另一種 telemetry：0x35 累計值不受 0x92 歸零影響，與 0x31 控制座標沒有已知偏移，因此只用相鄰 raw count 推算 Encoder 角速度，不計算位置誤差或速度跟隨誤差，也不參與 planner、到位或停穩判定。現有 0x31 讀回仍負責 endpoint correction 與 settle 確認；motion trace 的 `sample_kind` 用來區分兩種證據。

這些是軟體架構和測試契約，不代表 Lyra 上 0x35 polling 的最大實測率、CAN 頻寬餘裕或高刷新位置追蹤已通過。owner-backed `POST /api/motor/encoder-auto-return` 設定／讀回 endpoint 和靜止 raw-frame capture API 已部署在 Lyra control-runtime release `eeaf0fa…`（source `22dc9f47df27fa22871eb677d22b96d6ad19401c`）。2026-10-04 已完成一輪靜止雙軸 50 ms auto-return capture；實測資料和限制見 `TODO/01`（已在 commit d1b4545 移除，可從 git history 查詢）的 canary 記錄。此結果只驗證該次靜止設定／接收封存／停用流程，不證明 CAN 線上完整 RX、動態 F5 負載或 polling/auto-return A/B。

### Auto-return 操作 API 與實際回讀

唯一 legacy monolithic CAN owner 提供 `POST /api/motor/encoder-auto-return`：

```json
{"node_id": 1, "period_ms": 20}
```

`node_id` 僅接受軸 1 或 2；`period_ms` 是 0 或 4 到 65535 的整數（1–3 ms 會與主機 F5 在同一個 CAN ID 上碰撞，見上方「同 ID 單一發話者原則」；請求可選加 `allow_unsafe_period: true` 才放行，僅供刻意重現故障）。正值透過既有 `EncoderFeedback.configure_auto_return()` 發送 SERVO42D `0x01` 設定 `0x35` 主動回傳，`0` 表示要求停用。API 先確認沒有研究 session、規劃位置移動或速度租約，且 GPIO17 馬達供電已開；BUS 忙碌或互鎖不符合會回報 conflict/busy，不執行設定。成功回覆表示驅動器已確認設定命令，不代表已收到指定頻率的 encoder 資料。

操作結果中的 `rx_measurement` 只根據實際收到、且被分類為 `auto_return` 的 `0x35` frame 計算：

- `waiting_for_first_auto_return_sample`：設定 ACK 已確認，尚未收到主動回傳資料。
- `waiting_for_second_auto_return_sample`：已有一筆主動回傳，尚無法計算相鄰週期。
- `measured`：至少有兩筆資料，可報告實收平均週期與頻率。
- `disabled`：已確認停用設定；這不表示所有已在 CAN 上傳送的 frame 都已消失。

`measured_rate_hz`、`mean_period_seconds` 和 `latest_age_seconds` 都是由接收時間戳計算的實測值；設定的 `period_ms` 不會被當成實際頻率。完整軸別樣本與 RX 統計仍可從 `/api/status` 的 `gimbal.encoder_feedback.axes` 查看。此端點只可操作被既有 monolithic owner 管理的 bus，不會開新 CAN 讀取者或第二個控制 owner。

### 在 F5 格點上輪詢 Encoder（`encoder_poll_hz`）

目的：同 ID 單一發話者原則下，auto-return 讓 servo 自己決定何時送 `0x35`，只能靠壓低速率（至少 4 ms）減少
與主機 F5 同時起送的機會。slot polling 改由主機要資料：auto-return 保持關閉（`period_ms` 0），servo 只在被問時回覆，
匯流排上主機是路徑期間唯一主動發話者。

- API：`POST /api/motion/position/path` 的 `action: "start"` 可選帶 `encoder_poll_hz`。必須是整數、不小於 50（低於 50 Hz
  不比 20 ms timer 輪詢好）、不大於 `update_rate_hz`，且整除 `update_rate_hz`（每 `update_rate_hz / encoder_poll_hz` 個
  F5 格點輪詢一次；不合格回 400）。缺省或 `null` 表示不變：路徑期間仍由控制迴圈以 20 ms timer 輪詢。接受的回應會回
  `encoder_poll_hz`（沒帶時為 `null`），client 可據此分辨「已採用」與「舊 runtime 忽略了欄位」（benchmark 在動作前先用
  不產生位移的探測路徑確認這個回聲）。
- pacer 的 POLL 幀種類：pacer 佇列有 F5 與 POLL 兩種排程幀，同一 deadline 的幀以一次 `os.write` 寫出，串流把一個
  poll 格點排成 `[F5 n1][F5 n2][poll n1][poll n2]`，所以查詢緊跟在該格點的 F5 之後，不另外搶時序。fence 把兩種幀
  一起丟棄；TX receipt 帶幀種類，POLL 的 receipt 不會成為 F5 的 write attempt，也不會讓 F5 串流報錯。
  `can_transport.f5_pacer` 的 `frames_*` 與 emission lateness 仍然只算 F5（benchmark 以它核對 F5 筆數）；POLL 另有
  `polls_scheduled`／`polls_sent`／`polls_fenced`／`polls_failed`，以及串流端的 `slot_polls`（`planned`／`skipped`／`errors`）。
  wire 格式在排程項與 receipt 各多一個種類位元組，父子程序同版部署，測試釘住確切位元組。
- ticket 生命週期（`EncoderFeedback`）：串流在規劃格點時（最多領先 wire 50 ms）透過 port 保留一張 ticket
  （`reserve_poll`）；pacer 實際寫出後的 receipt 以真實寫入時間確認（`confirm_poll_sent`，僅在回覆尚未認領前修正請求時間），
  被 fence 則取消且不算錯誤，寫入失敗則取消並計為 request error（`cancel_poll`）。每軸可同時有多張 slot ticket
  （上限 64），依 wire 順序排列；servo 依序回覆，所以回覆歸屬於「到達時已在線上的最舊一張」。回覆到達時還有更早的
  ticket 未回覆者計入 `poll_ambiguous_replies`（遺失一個回覆會讓配對位移一格，這個計數讓它可見）。ticket 超過
  25 ms 回覆窗仍無回覆計為 `poll_timeouts`。timer 輪詢與 slot 輪詢不會同時作用在同一軸：slot 輪詢進行中 timer 讓路，
  最後一張 slot ticket 的 wire 時間後再讓 30 ms 才交還；`encoder_feedback.axes.<n>.poll_mode` 顯示 `slot` 或 `timer`。
- 互鎖只跳過輪詢，永遠不閘控 F5：auto-return 不是 `disabled`、關閉 auto-return 後的 drain 窗內、回覆隔離窗內、owner
  不在運行、保留鎖被占用超過 0.5 ms 時，該格點的查詢被略過並計入 `slot_polls.skipped`／`poll_slots_skipped`，F5 照常寫出。
  因此對仍開著 auto-return 的軸帶 `encoder_poll_hz` 不會得到 poll 樣本（benchmark 先把 `period_ms` 設 0）。
  輪詢不在排空屏障內（它們隨前面的 F5 同一次寫出）。
- 啟動與收尾：runtime 接受路徑後，在 `position_setpoint_gate` 內啟用格點輪詢；沒帶 `encoder_poll_hz` 的新路徑會清掉前一條
  的設定。串流 reset／idle／fault／fence 時停用（停用前在同一個 gate 內重新確認沒有軌跡在進行）。
- RX watchdog：原本只判 auto-return 軸，現在也判 slot 輪詢的軸。查詢已經由 pacer 寫出（receipt 確認過，沒寫出的不算）
  而該軸在軌跡進行中 0.25 s 沒有任何回覆，記事件 `can_rx_silent`、讓路徑 fault，並走和死 auto-return 串流相同的
  強制 recycle（`CanBusSessionService.drop(force=True)`）。軌跡結束後的 settle 階段不判。
- 回覆是一般的 encoder 樣本（`source: "poll"`），settle 判定、TFT、面板與 trace 都照舊使用。motion encoder trace 的 row
  另加 `poll_rtt_ms`（查詢實際寫出到 RX 收到）、`reply_to_next_f5_margin_ms`（回覆比該軸下一個 F5 deadline 早收到多久；
  負值表示回覆在下一個 F5 該寫出之後才被看到），以及僅在不只一張 ticket 待回時才有的 `poll_outstanding`。兩者都用主機
  收到的時間，包含 USB 與執行緒延遲，所以真實往返至多、真實餘裕至少是這些值。row 刻意保持輕量：F5 trace 在 500 Hz 約
  400 kB/s，會餓死輪詢，不要再往 poll row 加欄位。
- 已知與未知：2026-10-12 量到的軟體輪詢往返是 p50 約 1.4 ms、p99 約 6 ms（含主機端）；F5 500 Hz 單獨 60 s、
  F5 500 Hz ＋ auto-return 4 ms 180 s 都安全，auto-return 2 ms 搭配 F5 500 Hz 會讓匯流排死掉。**slot polling 本身
  尚未在 Lyra 上實測**：2 ms 格點上回覆可能落在下一個 F5 之後，所以 500 Hz 下建議每 2–4 格輪詢一次，benchmark 在真機上
  預設最高 250 Hz（這是依往返分布做的假設，不是量到的安全邊界）。實機 soak、`reply_to_next_f5_margin_ms` 分布與
  `polls_*`／`poll_timeouts` 計數要在第一次驗證時觀察，見 `tools/gimbal_benchmark.py`。
- benchmark：`tools/gimbal_benchmark.py run|soak --encoder-hz N|auto`（與 `--auto-return-hz` 互斥）。真機上超過 250 Hz 被拒
  （soak 的 `--allow-unsafe-auto-return` 可放行），不是 `F5/n`（n 為整數、至少 50 Hz）的值在任何動作前被拒。record 記
  `settings.encoder_poll_hz`，分析報告每軸往返與餘裕分布、`polls_*` 計數差、回覆晚於下一個 F5 的筆數；soak 在查詢未寫出
  或無回覆比例超過 2 % 時判失敗。匯流排占用模型把 poll 查詢（2 資料位元組）與回覆（8 位元組）分成兩類，舊 record 不變。

### Motor-control HTTP mutation 去重

`GET /api/status` 的 `gimbal.control_owner_instance_id` 與 `gimbal.control_owner_time_unix_ms` 提供目前 API process epoch 和毫秒時鐘。`/api/motor/*`、`/api/motion/*`、`/api/experiment/*` 以及 `/api/power/motor` 的所有 POST 都必須帶一個 `Idempotency-Key`：

```text
<control_owner_instance_id>.<base36_unix_milliseconds>.<unique_nonce>
```

缺少 header 回 `428`；key 格式錯誤或 timestamp 超出有效視窗回 400/409；舊 owner epoch 回 `409 stale_control_owner`。相同 key、路徑與 payload 會重播首個 HTTP status/body，不會再執行一次 CAN/馬達動作；相同 key 配不同路徑或 payload 回 409。重播 key 不可在 timeout 後換成新動作：先讀取 `/api/status` 核對結果，再用新 epoch 時鐘和 nonce 發起新操作。`/api/power/fan` 與 `/api/camera/power` 屬獨立服務契約，不使用 gimbal motor-owner epoch。

CLI 呼叫者要先取 status、用 owner epoch 和 status 時鐘偏移生成 key，再送一次 POST；不要重試成新 key。狀態頁由所有讀取者共用、最多 1 秒，內容（含時鐘與各種 `age_seconds`）停在建立當時；回應標頭 `X-Response-Age-Seconds` 是它送出時已過的秒數，換算時鐘或資料年齡時要加上。`tools/diagnostics/imu_motion_test.py` 已遵循此 key 格式並對控制命令產生唯一 nonce。面板與 API 共用同一 owner-bound 規則。這些欄位與 gate 必須同一版部署，避免只更新客戶端或只更新 server。

### 送出者等多久：`wait_seconds`

會讓雲台開始移動的命令（`/api/motion/position/path` 的 `start` 與 `retarget_latest`、`/api/motion/position/target`、`/api/motor/speed` 的非零速度）必須帶 `wait_seconds`：送出者等這個回應的秒數（大於 0、最多 60），通常就是 client 自己的 HTTP timeout。缺少或不合格回 400。期限由控制核心換算到自己的 monotonic clock，在途時間由 `Idempotency-Key` 的時間戳扣除；規劃完成後、裝入路徑或寫出 F6 之前才比對，過期回 409（`reason: "request_expired_before_start"`），不移動任何軸，也不影響進行中的路徑。停止、取消與零速沒有期限，遲到仍執行。

F6 單軸速度 API 的正式命令單位是帶正負號的平台角速度 `angular_velocity_rad_s`。例如
`POST /api/motor/speed` 接受 `{"node_id":1,"angular_velocity_rad_s":0.5,"wait_seconds":2.5,"operator_claim":"…"}`（見下方「每軸一位速度操作者」）；心跳使用相同速率
和 `lease_generation`。舊版 `speed_rpm` 輸入仍可用，但只作相容入口，服務會立即換算成平台
rad/s。Pan／Tilt 分別按已確認的 6:1／4:1 齒輪比轉成馬達軸 RPM。

SERVO42D F6 只能接收整數 RPM，最大欄位為 3000 RPM；目前應用命令上限仍是 1500 motor RPM。
服務只在送 F6 前量化一次，採最接近整數、半格遠離零；精確零仍是停止。非零請求若小於
半個 RPM、量化後為零會拒絕，避免微小移動意圖被誤當停止。回應分開提供請求的
`requested_angular_velocity_rad_s`、`f6_speed_field_rpm`、`speed_readback_rpm`（`0x32`）與
依讀回 RPM 和齒輪比換算的 `readback_platform_angular_velocity_rad_s`。面板控制值以 rad/s
表示；這不會提高馬達 F6 或 `0x32` 的 1 RPM 物理解析度。驅動器工作模式與機構額定速度
仍須另行確認，不能由軟體命令上限推定。
「目前位置設為 0°」使用 `0x92`，是軟體座標歸零，不會尋找限位或移動馬達。

面板另有獨立的「平滑位置規劃」模式：操作者先擷取當前 `0x31` 作為相對參考點，再在伺服器設定的軟體行程內選擇目標。Pi 本機以 jerk-limited 軌跡按目標 100 Hz 送 `0xF5` signed 24-bit 絕對座標；這條流程不使用 `0x92`、不歸位，也不把瀏覽器刷新率當成馬達更新率。F5 不等待逐筆 ACK，軌跡結束後用 `0x31` 座標與 `0x32` 速度回讀確認到位。UI 顯示實際更新率；100 Hz 是目前用來降低 CAN 壓力的排程目標，仍須以本次實機回讀與完整路徑測試驗收平順度和噪音改善。

位置模式使用的平台範圍為 Pan 與 Tilt 皆為同一套無限旋轉模型（無預設角度包絡，僅受 F5 signed 24-bit 座標限制：Pan 約 ±30719°、Tilt 約 ±46079°），均相對於擷取參考點，且允許操作者縮小；它們是軟體限制，不是實體止擋。Tilt 的 15:60 齒輪比按馬達每轉 4 圈、平台每轉 1 圈計算。Encoder 位置精度仍受齒隙與安裝影響，不能等同相機視線精度。

### 速度租約與失聯安全

Pi 端不是把瀏覽器的每一次滑桿事件直接當成永久速度命令：

- 非零速度命令在 F6 成功寫入 CANable 後取得 1.5 秒租約；0x32 是獨立的驗證證據，
  不是單次讀值遺失就可以切電的條件。
- 網頁每 0.5 秒以最新速度值續租；新的滑桿值會合併掉舊值，不堆積 HTTP／CAN 命令。
- 頁面離開或變成背景時，會對兩軸送停止 beacon。
- Pi watchdog 每 0.2 秒檢查租約；租約逾時先用不等待 ACK 的 `0xF6` 零速，並以獨立
  `0x32` 讀值確認停止。即使停止重試仍無法確認，也只保持 GPIO17、清除速度租約並
  記錄未確認事件；物理斷電永遠留給人工最後手段。
- 單次或短暫 `0x32` 讀值遺失只進入 `degraded`，保留 GPIO17 並累計每軸失敗次數；
  連續失敗達門檻後仍先嘗試驗證停止，停止也失敗時回報
  `motion_safety_stop_unconfirmed`，不自動切電。
- 狀態 watchdog 的「全軸離線」同樣必須同時滿足連續失敗、運動證據已過期，且驗證停止失敗，
  不會把一次狀態輪詢遺失直接當成斷電理由；即使全部條件成立，也只記錄未確認並保持供電。

因此直接使用 API 的程式也必須週期性重送相同的 `/api/motor/speed` 命令；只送一次非零速度
不是持續運轉的永久授權。這個設計是把 ESP32 專案的 heartbeat/failsafe 原則轉成適合
 Linux + SLCAN 的單一 bus owner：Pi 的 HTTP 執行緒不各自開 CAN；watchdog 只有 CAN 停止／
 放鬆權，沒有自動物理斷電權。物理斷電只由人工確認的 `/api/power/motor` 操作觸發。

#### 每軸一位速度操作者：`operator_claim`

非零速度必須帶 `operator_claim`：這一軸目前操作者的身分。取得方式是 `POST /api/motor/speed/claim`，內容 `{"node_id":1,"replaces":<狀態頁 gimbal.safety.axes 的 operator_claim，沒有則 null>,"wait_seconds":2.5}`，回應給出新的 `operator_claim`。

- 接手是獨立動作，且必須指名它取代誰；軸已換手時回 409（`operator_claim_changed`），所以遲到的接手搶不回來。
- 不是目前操作者的非零速度回 409（`not_axis_operator`），不寫 CAN、不動目前租約。前一位操作者的心跳在換手後回 `stale`，其運動隨租約結束。
- `/api/motor/stop`、擷取位置參考、開始雙軸路徑、關閉馬達電源都會結束該軸的 claim；之後要轉動須重新取得。操作者自己送零速不會。
- 零速與停止任何人都能送，不需要 claim。claim 只區分操作者，不是密碼：狀態頁公開目前的值。

每個速度命令都有單調遞增的 command sequence；API 回應及 `/api/status` 會顯示最後命令、
最後成功 0x32 回讀、連續失敗、延遲與 HTTP request ID。事件同時寫入 systemd journal、
記憶體 ring，以及 journal 檔（預設 `var/gimbal-events.jsonl`，由環境變數 `GIMBAL_EVENT_JOURNAL` 指定；Lyra 上由 `pan-tilt-gimbal-control.service` 指向 `/var/lib/pan-tilt-gimbal-control/gimbal-events.jsonl`，上限 4 MiB、保留最近 256 筆），因此 API 重啟後
仍可從 `/api/events` 還原最近的斷電因果鏈。解除位置參考被拒絕（軸尚未停穩）時記為
`planned_position_release_refused`，只有真的解除才記 `planned_position_reference_released`。GPIO17 HIGH 只代表控制腳電位，不代表 20V
已到達 SERVO42D；只有看到 CAN 回應才會標記 control path confirmed，實際電壓仍須萬用電表量測。

每一列都有 `process_instance_id`：寫下該列的程序身分，每次啟動都不同，`service_started` 列即宣告新的身分。一條雙軸路徑恰有兩列，以 `path_id` 相連：

- 起始列 `planned_waypoint_path_accepted`，`details.path_id` 為路徑身分。
- 結束列 `planned_path_ended`，每條路徑只寫一次，先於手動關閉馬達電源的 `motor_power_off` 列；起始列必定先於結束列。

| 結束列欄位 | 內容 |
|---|---|
| `reason` | 原因，例如 `endpoint_confirmed_by_encoder`、`stop_requested`、`superseded_by_new_path`、`released_before_endpoint_was_confirmed`、`motor_power_off`；錯誤時與同一次的 `planned_position_fault` 列相同，單軸自行進入錯誤而沒有該列時為 `axis_faulted` |
| `details.path_id`、`details.axes` | 路徑身分與它管轄的軸 |
| `details.outcome` | `reached`、`stopped`、`faulted` 或 `power_off`；對應面板 `path.state` 的 `complete`、`cancelled`、`fault`、`power_off` |
| `details.ended_by` | 要求結束者：`operator_panel`（任何 HTTP／RPC 客戶端）、`phase1_study`、`phase1_candidate`、`service_shutdown`、`api`（手動關閉馬達電源）；無人要求或不知道時為 `null` |
| `details.error` | 錯誤文字，沒有則為 `null` |
| `details.final_encoder_position_deg` | 每軸相對參考點的最後 `0x31` 角度；只列出停止後確實讀到靜止位置的軸，未知的軸不出現，不寫 0 |
| `details.elapsed_seconds` | 從受理路徑到判定結束的秒數 |

錯誤、停止與解除參考的列在 `details.path_id` 標明所屬路徑，不屬於任何路徑（例如單軸目標）時為 `null`。重啟後，起始列的 `process_instance_id` 不是目前程序、又沒有結束列的路徑，結果就是**未知**，不得當作完成；關機時未能確認停止的路徑也刻意不寫結束列。

Lyra 的 systemd journal 經 `host-journal` 發布元件改為持久化（來源 `deploy/config/pan-tilt-gimbal-journald.conf`，裝為 `/etc/systemd/journald.conf.d/50-pan-tilt-gimbal.conf`），日誌存於 `/var/log/journal/<machine-id>/`，重開機或斷電後仍在；總量上限 200 MiB、單檔 16 MiB、至少保留 4 GiB 空間、最多保留 14 天，先到的限制生效。`chenliangyu` 屬 `adm` 群組，不需 sudo 即可讀：`journalctl --list-boots` 列出各次開機，`journalctl -b -1` 看上一次開機，`journalctl -b -1 -u pan-tilt-gimbal-api.service` 限單一服務，`journalctl --disk-usage` 看占用。只有發布之後的日誌會保留；回復只刪除 drop-in 並重啟 journald，已寫入的日誌檔不會被刪。

注意：`0x30` 的 carry 與 `0x35` 的多圈值都是 SERVO42D MCU 的軟體累計，不是可跨斷電
保證保存的機械絕對角度。若系統必須在 Pi／馬達斷電後知道相機平台的真實多圈位置，還需要
限位回零、單圈上電回零，或額外的外部絕對位置基準。

Pi 上的 API 與兩個 watchdog 由 systemd 管理：NetworkManager 重新連接既有的
`YACHII_MESH`、Tailscale 健康檢查只重啟既有 daemon、API 等 Tailscale 位址出現後
再啟動。Tailscale 未登入時 watchdog 會保留失敗狀態並記錄日誌，不會自動重新登入。
