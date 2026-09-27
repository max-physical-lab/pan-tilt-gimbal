# SERVO42D 雲台 CAN 控制

`src/gimbalctl/gimbal_can.py` 與 `tools/gimbal_can_probe.py` 是 Pi 端的最小控制層，
使用 CANable 的 SLCAN 介面，不依賴 `can-utils` 或 `python-can`。

## 實機驗證狀態

- Pi 已辨識 `Openlight Labs CANable2`：`/dev/serial/by-id/...CANable2...`
- 協定層與串口設定為 CAN 500 kbit/s、SLCAN 460800 baud。
- 先前曾讀到 SERVO42D encoder 回覆；目前 GPIO17 改接 LR7843 馬達電源後，GPIO17
  置高時 ID1/ID2 目前都沒有 `0x3A` 回覆，因此尚不能宣稱馬達 CAN 鏈路已恢復。
  在這個狀態下 API 不會送旋轉命令。
- SERVO42D 若要由 CAN 執行位置命令，工作模式需要是 serial mode；本工具預設用
  `SR_vFOC`（mode `5`）。

## 讀取狀態

```bash
/usr/bin/python3 /home/chenliangyu/pan-tilt-gimbal/tools/gimbal_can_probe.py status
```

## 修正兩台 CAN ID

不能在兩台同時使用相同 ID 時直接改其中一台；同一個設定命令會同時送到兩台。

安全做法：關閉馬達電源，暫時拔掉其中一台驅動器的 CAN H/L，重新上電後把仍在線
的驅動器設為 `0x02`，再斷電接回 CAN H/L。另一台保留 `0x01`。

```bash
/usr/bin/python3 /home/chenliangyu/pan-tilt-gimbal/tools/gimbal_can_probe.py \
  set-id --node-id 1 --new-node-id 2 --execute
```

重新接回後再執行 `status`；預期會得到獨立的 ID `0x001` 與 `0x002`，各只有一個
encoder responder。

兩個 ID 分離後，逐台設定 CAN serial closed-loop vFOC：

```bash
/usr/bin/python3 /home/chenliangyu/pan-tilt-gimbal/tools/gimbal_can_probe.py \
  set-mode --node-id 1 --mode 5 --execute
/usr/bin/python3 /home/chenliangyu/pan-tilt-gimbal/tools/gimbal_can_probe.py \
  set-mode --node-id 2 --mode 5 --execute
```

## 移動測試

只有在兩個 ID 不撞號、且雲台機械範圍已確認後才可執行：

```bash
/usr/bin/python3 /home/chenliangyu/pan-tilt-gimbal/tools/gimbal_can_probe.py \
  move --node-id 1 --degrees 1 --speed-rpm 10 --acceleration 32 --execute
```

結果會同時列出命令前後 encoder count、馬達軸角度、實際 delta 與驅動器回報的
position error。這裡的度數是
SERVO42D 馬達 encoder 軸角；若雲台有齒輪減速，還需要再套用實際傳動比，才是
相機本體角度。

## 兩層硬體控制

接線圖：[`docs/lr7843-wiring.svg`](./lr7843-wiring.svg)

目前的硬體層有兩個互相獨立的開關：

- GPIO17 → LR7843 馬達電源開關。只有明確的人工 API／網頁操作，並帶有
  `manual_confirmation=true`，才會在先嘗試對 ID1/ID2 發送停止與 `0xF3 00` 放鬆後
  把 GPIO17 置低。自動 watchdog、CAN 逾時、讀值失敗、API 重啟與自動恢復流程都
  **不會**改變 GPIO17；它們只會嘗試 CAN 停止、清除速度租約並記錄「停止未確認」。
  恢復 GPIO17 只恢復供電，不會偷偷使能馬達。
- GPIO26（實體 Pin 37）控制的是 Raspberry Pi 主機板散熱風扇，不是馬達風扇。
  控制方式、預設 50°C 全速點、失效保護、PWM 限制與部署狀態見
  [`docs/pi-board-cooling.md`](./pi-board-cooling.md)。不讀馬達溫度、不操作 GPIO17、
  馬達電源或 CAN；兩者完全分開。
  GPIO27（實體 Pin 13）
  已接 IMU 的 INT1；目前 IMU observer 尚未使用這條中斷線，軟體不得把 GPIO27 設成輸出。
- 每顆 SERVO42D 另有 CAN `0xF3` 使能／放鬆：`0x01` 是保持力矩，`0x00`
  是放鬆。這個控制只在 GPIO17 已供電時可用。

Pi 開機時由 `pan-tilt-gimbal-gpio-safe-off.service` 把 GPIO17 設為低電位，避免重開機時
意外恢復馬達；這個馬達安全腳本不改變風扇控制。獨立 fan service 啟動時會進入自動
散熱迴圈，停止時嘗試全速；它不重啟馬達 API、不送 CAN 命令。馬達 API 服務依賴此
安全初始化完成後才啟動。
這裡假設 LR7843 模組是高電位有效；若實物模組的 Gate 極性或接法不同，必須先
以萬用電表確認，不可直接把頁面上的「開啟」當成安全保證。

## 極簡雲台控制網頁

`tools/gimbal_control_api.py` 在 Pi 上提供固定的兩軸 SERVO42D 控制 API，
`tools/gimbal_panel.py` 在 Oscar 上提供網頁並透過 Tailscale 轉送 API。
頁面包含：GPIO17 馬達電源、Pi 主機板散熱模式（GPIO26 獨立服務）、每軸 CAN 使能／放鬆、正負角速度滑桿、
停止、目前位置設為座標零點、狀態讀取，以及不錄影的 camera module 即時畫面開／關。
它不控制 Nikon Pan-Tilt Gimbal；camera module 只提供 live view。

狀態依手冊分開呈現：

- `0x30`：單圈絕對 encoder 值（0..16383）與 MCU 圈數 carry。
- `0x35`：不受 `0x92` 影響的原始累計 encoder。
- `0x31`：受 `0x92` 影響的歸零後座標。
- `0x32`：即時速度 RPM；頁面另換算成馬達軸角速度（RPM × 6°/s）。

滑桿使用指數曲線輸出 SERVO42D `0xF6` 速度命令值，兩軸目前設定為 SR_CLOSE，範圍為 ±1500；中心區域可微調，
端點覆蓋驅動器文件中的命令上限。實際 RPM 會受每顆驅動器的 subdivision 影響，頁面
以 `0x32` 的即時回讀為準，不把命令值直接冒充成 RPM。這個端點是驅動器命令上限，
不是雲台機構的安全額定值；在目前 Pi 欠壓／降頻警告清除前，不應做高速實機測試。
「目前位置設為 0°」使用 `0x92`，是軟體座標歸零，不會尋找限位或移動馬達。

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

每個速度命令都有單調遞增的 command sequence；API 回應及 `/api/status` 會顯示最後命令、
最後成功 0x32 回讀、連續失敗、延遲與 HTTP request ID。事件同時寫入 systemd journal、
記憶體 ring，以及 `/home/chenliangyu/pan-tilt-gimbal/var/gimbal-events.jsonl`，因此 API 重啟後
仍可從 `/api/events` 還原最近的斷電因果鏈。GPIO17 HIGH 只代表控制腳電位，不代表 20V
已到達 SERVO42D；只有看到 CAN 回應才會標記 control path confirmed，實際電壓仍須萬用電表量測。

注意：`0x30` 的 carry 與 `0x35` 的多圈值都是 SERVO42D MCU 的軟體累計，不是可跨斷電
保證保存的機械絕對角度。若系統必須在 Pi／馬達斷電後知道相機平台的真實多圈位置，還需要
限位回零、單圈上電回零，或額外的外部絕對位置基準。

Pi 上的 API 與兩個 watchdog 由 systemd 管理：NetworkManager 重新連接既有的
`YACHII_MESH`、Tailscale 健康檢查只重啟既有 daemon、API 等 Tailscale 位址出現後
再啟動。Tailscale 未登入時 watchdog 會保留失敗狀態並記錄日誌，不會自動重新登入。
