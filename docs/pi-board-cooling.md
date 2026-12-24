# 共用熱管理與風扇控制

`pan-tilt-gimbal-fan-api.service` 是 Pi 主機板散熱與 Nidec 馬達散熱共用的控制服務。兩者
共用同一個控制迴圈核心（`fan_loop.py`：模式、手動、啟動助推、保護、設定持久化），但控制訊號
不同：Pi 風扇看 CPU 溫度，Nidec 馬達風扇看馬達實測功率（`fan_power.py`）。各自有獨立的
GPIO 輸出與持久化設定。它不操作 GPIO17、馬達電源、CAN 或馬達命令。

## Pi 主機板風扇

- GPIO18（實體 Pin 12）控制三顆 3010 風扇的 Q2 開／關輸出。
- 自動模式讀 Pi CPU 溫度；沿用實機目前讀回的設定：60°C 開始、70°C 全速、回差 5°C、最低
  轉速 45%。正式發布會把這組既有設定遷移到共用服務，不會改變目前 CPU 風扇的觸發點。
- CPU 溫度失效時自動要求全速。服務停止時，systemd 的停止後保護也會要求全速。
- 設定保存在 `/var/lib/pan-tilt-gimbal-fan-api/settings.json`，模式在服務重啟後回到自動。

## Nidec 馬達散熱風扇

本機接線是兩顆 Nidec W40S12BS4A5-07：XL4015 將經總開關的 +20V 降為 +12V；兩顆風扇
共用 GPIO19（實體 Pin 35，藍線）的 10 Hz 開漏 PWM；GPIO21（實體 Pin 40，黃線）回讀風扇 A 的 FG，
GPIO20（實體 Pin 38）回讀風扇 B 的 FG。GPIO26（實體 Pin 37）控制 Q3，切斷兩顆風扇共用的低側馬達電流回路。
Q3 在紀錄中尚未裝配：裝上之前，風扇負極直接接 GND，GPIO26 的輸出切不斷風扇電源。
GPIO19 是轉速命令，GPIO26 是低側主電流切斷閘，兩者可獨立設定並分開回報。風扇的負極必須和
Pi 的 GND 共地，否則 PWM 與 FG 都沒有共同參考。Q3 關閉時，風扇
+12 V 正極及 PWM／FG 訊號線仍連接；這是中斷預期的馬達供電回流路徑，不代表四條線都
完成電氣隔離或已有零漏電流的量測證明。

- GPIO19 的 PWM 設定與 GPIO26 的 Q3 閘門是獨立控制。手動 PWM=0 不會改變 Q3；需用電源閘 API
  明確開關 Q3。自動／全速模式會按目標輸出管理 Q3，停止模式先把 PWM 歸零再關閉 Q3。
- PWM 週期是 100,000,000 ns（10 Hz）。實驗（歷史紀錄 `docs/measurements/2026-10-05-fan-pwm-ds18b20`）與
  現場實驗頁都顯示風扇的 PWM 輸入在 10 Hz 下占空比與 FG 近乎線性，約 12% 以下不轉；推挽的
  硬體 PWM 邊緣會串擾進 FG（讀到數千 Hz），所以速度命令維持開漏。底層 Linux PWM sysfs 使用
  整數奈秒，精細控制 API 接受 0–100,000,000 ns。讀回反映核心 PWM sysfs 值，不等於示波器量到的
  實際邊緣精度。FG 轉速的每轉脈衝數尚未對照規格書確認。
- GPIO19 由專用 `gimbal-nidec-pwm` Device Tree overlay 建立軟體 PWM，GPIO 描述子必須帶
  `GPIO_OPEN_DRAIN` 旗標；服務也會檢查該旗標，不接受一般推挽 PWM。控制線只下拉或釋放，
  不會由 Pi 把高電位推送進風扇訊號腳。Nidec 公開的相近 W40 型號資料採 OD/OC 控制；本機
  型號的 PWM 波形與 RPM 對應仍須用風扇 A 的 FG 及實際訊號量測確認。
- 服務啟動後回到自動。手動停止會讓 PWM 歸零並關閉 Q3；自動全速保護或服務停止保護會
  打開 Q3 並要求 100%。
- 自動控制由馬達功率驅動，不使用任何溫度探頭。訊號是 INA3221（`deploy/config/power-monitor.json`）
  `motor_1` ＋ `motor_2` 兩路實測功率的總和（`fan` 通道是風扇自身的耗電，不參與）。馬達發熱跟著電功率走，
  所以風扇依功率而非溫度調速。功率是暫存器讀回，不是溫度；軟體不量測也不推定馬達溫度。
- 平滑：功率先經一階濾波，上升快（`attack_seconds`，預設 3 s）、下降慢（`release_seconds`，預設 30 s），
  模擬熱慣性（熱量立刻產生、慢慢散去），避免風扇隨每次動作忽快忽慢。控制週期 1 s。
- 曲線（以平滑後功率 P 計）：P ≤ `start_watts` − `hysteresis_watts` 時關閉（0%）；介於該值與 `start_watts`
  之間時，已在運轉就維持最低轉速、否則維持關閉；P ≥ `start_watts` 時占空比與功率成正比：
  `max(minimum_duty_percent, round(maximum_duty_percent × P / full_scale_watts))`，P 達 `full_scale_watts`
  即封頂於 `maximum_duty_percent`。預設 `start_watts` 8 W、`full_scale_watts` 30 W、最低 15%、
  上限 45%、回差 1 W（實機參考：兩顆馬達靜止保持約 6 W，俯仰全力運動峰值約 29 W；這組數值是待實測校正的
  起始值）。15% 底線高於風扇約 12% 的失速點。
- 保護：功率讀不到（INA3221 缺失、匯流排錯誤、通道未設定、讀值超過 3 s 未更新）時進入保護，要求
  `failsafe_duty_percent`（預設 100%，可設 20–100）並導通 Q3；狀態回報 `failsafe: true`、
  `failsafe_reason: "power_unavailable"`、`power_available: false`。服務啟動時先等 INA3221 的第一筆讀值
  （最多 5 s）才決定第一個占空比，不會盲目起跳。
- 設定欄位（`POST /api/nidec-fan/settings`，可只送部分欄位）：`full_scale_watts`（2–200）、
  `start_watts`（0–100）、`hysteresis_watts`（0.1–10）、`minimum_duty_percent`（13–90）、
  `maximum_duty_percent`（20–100）、`attack_seconds`（0.2–60）、`release_seconds`（1–600）、
  `failsafe_duty_percent`（20–100）。限制：`full_scale_watts` 至少比 `start_watts` 高 1 W、
  `hysteresis_watts` 不得大於 `start_watts`、最低占空比不得高於上限。設定保存在
  `/var/lib/pan-tilt-gimbal-fan-api/nidec-power.json`；馬達散熱歷史在 `cooling-history-motor-power.jsonl`。
- 退役：溫度時代的 `nidec-settings.json` 與 `cooling-history-motor.jsonl` 在服務啟動時刪除（單位與資料
  不能沿用）。發布器會在回滾快照中保留舊的 `nidec-settings.json`，回滾到舊版時還原。GPIO16 的 1-Wire
  overlay 與 4.7 kΩ 上拉不再使用；發布器重寫 `config.txt` 的管理區塊時不再寫入 `w1-gpio` 那一行，
  舊版寫入的會在新版發布後的下一次開機移除（已載入的 overlay 要等重開機才卸載，不影響風扇控制）。

韌體讀值分開呈現要求 PWM、核心 PWM sysfs 回讀、GPIO26 Q3 狀態及風扇 A 的 FG 轉速。GPIO
與 PWM 的數位讀回只證明軟體輸出狀態；各風扇只有自己的 FG 腳（A：GPIO21、B：GPIO20）有新鮮脈衝時才顯示實測 RPM。兩顆風扇
共用供電與 PWM，但各自回讀，彼此不能代替。GPIO26
的讀回是控制線狀態，並非風扇電流或 Q3 漏電流的量測。若要求確認負載端完全無電，需在
風扇供電回路直接量測；本軟體只確認 GPIO 控制狀態、PWM 回讀與可取得的 FG 脈衝。

## 更換腳位

風扇子系統的所有 BCM GPIO 只在 `deploy/config/fan-pins.json` 宣告一次（`cpu_fan`、`nidec_pwm`、
`nidec_tach`、`nidec_tach_b`、`nidec_power_gate`）。服務（`src/gimbalctl/hardware/fan_pins.py` 驗證後匯入 `fan.py`）、
`gimbal-nidec-pwm` overlay 的 `gpio=` 參數，以及發布器的各項檢查，全都由它推導。
驗證會拒絕重複腳位，以及已被其他裝置佔用的腳位（IMU I²C／INT1、TFT SPI／DC／RES／背光、馬達電源 GPIO17）。

改法：編輯該檔、commit，走一般 `fan-control` 發布流程。

- **`nidec_tach`、`nidec_power_gate`、`cpu_fan`：**服務重啟即生效，不需重開機。
- **`nidec_pwm`：**由開機時套用的 overlay 決定。發布器會寫入新的 `config.txt` 參數與
  overlay，但即時核心上的 overlay 仍在舊腳位，所以回報 `reboot_required: true`。重開機前服務處於全速保護
  （PWM 輸出未就緒、Q3 導通），之後重新執行 `verify` 才會用嚴格檢查確認新腳位。發布器不會自行重開機。

互換 PWM 與 FG 腳位的例子：把 `nidec_pwm` 與 `nidec_tach` 對調、發布、重開機、`verify`。

## API

- `GET /api/fan/status`、`POST /api/fan/mode`、`POST /api/fan/settings`：Pi 風扇。
- `GET /api/power-monitor/status`：INA3221（I²C1 0x40，三路高側分流）的電壓／電流／功率讀回。通道名稱、分流阻值與 IN+/IN− 接反的符號補正都在 `deploy/config/power-monitor.json`；取樣在獨立執行緒（速率 2／10／50／200／800 Hz，預設 2 Hz；800 Hz 時只有馬達通道每週期讀取，匯流排電壓與風扇通道以 20 Hz 慢速更新；實測 800 Hz 約達 775–784 Hz，與 IMU 1660 Hz 並行）。`POST /api/power-monitor/settings` 調整並持久化到 `power-monitor-rate.json`，I²C 時脈不足時由服務拒絕並說明；操作者 CLI 為 `tools/diagnostics/sensor_rate.py`。`GET /api/power-monitor/history?window=&max_points=&since=&signal=amps|volts|watts` 回傳各通道的 mean／min／max 桶（三層：原速約 1 分鐘、10 Hz 10 分鐘、1 Hz 1 小時；寫入時聚合、讀取時鎖外降採樣，不拖慢取樣執行緒），並附 `source_id`、`server_monotonic` 與以時間為準的 `cursor`；瓦數是電流乘上最近一次（20 Hz）匯流排電壓，屬估計。設定變更距上次不足 2 秒回 409。網頁 `/sensors.html` 以這個端點畫曲線。晶片缺失或匯流排錯誤只回 `available:false` 與原因，不影響 Pi 風扇的溫控；馬達風扇則因讀不到功率進入全速保護。這是暫存器讀回，不是校正過的儀器。系統總覽頁的「電壓／電流／功率」卡片讀這個端點。
**以風扇自身 PWM 線調速（2026-10-06）：**藍線（GPIO19）以
10 Hz 開漏軟體 PWM（`gimbal-nidec-pwm` overlay）調速，黃線（GPIO21）回讀 FG（上升緣、內部上拉、不去彈跳），
`NIDEC_TACH_ENABLED = True`。先前「風扇 PWM 輸入無效、FG 只有雜訊」的診斷來自風扇與 Pi 沒有共地以及推挽
PWM 邊緣串擾，不是風扇本身壞了；共地並改用低頻開漏 PWM 後曲線近乎線性。
Q3（GPIO26，Pin 37）在 `pwm_wire` 下只作電源切斷閘。若風扇改為直接接穩定 12 V、不經 Q3，「停止」要靠
速度拉桿拉到約 12% 以下（風扇不轉）。服務停止時 `ExecStopPost` 的 failsafe 把 PWM 線放開（全速）並導通 Q3。

- `GET /api/nidec-fan/status`：功率（`power_w` 平滑值、`power_raw_w` 原始值、`power_available`、`power_error`、`power_source`）、曲線設定、要求／回讀 PWM、Q3 與 FG RPM 狀態。`GET /api/cooling/motor/status`（`signal: "power"`）與 `/api/cooling/host/status`（`signal: "temperature"`）是面板用的整理視圖。
- `POST /api/nidec-fan/mode`：`auto`、`full` 或 `stop`；`stop` 會把 PWM 歸零並關閉 Q3。
- `POST /api/nidec-fan/duty`：`{"duty_percent":0..100}` 相容的整數百分比手動 PWM；不更動 Q3。
- `POST /api/nidec-fan/pwm`：`{"duty_ns":0..100000000}` 直接設定 GPIO19 的 PWM 高電位脈寬，整數奈秒步進；不更動 Q3。
- `POST /api/nidec-fan/power`：`{"enabled":true|false}` 獨立切換 GPIO26/Q3；不更動 PWM。直接控制 Q3 會將風扇控制切到手動，保留當前 PWM 並避免自動模式在下一個取樣週期改回閘門狀態。
- 狀態回報 `pwm_period_ns`、`pwm_duty_cycle_ns`、`pwm_sysfs_resolution_ns` 與 `power_gate`，分開表示設定值和讀回值。
- `POST /api/nidec-fan/settings`：儲存 Nidec 功率曲線（欄位見上）。
- `GET /api/fan/release`：目前程序的 release ID 與載入檔案雜湊。

服務先啟動本機控制迴圈（Pi 看 CPU 溫度、Nidec 看馬達功率），再等待綁定 Tailnet API 位址；網路暫時不可用不會停止控制迴圈。
systemd 停止後保護要求 Pi 與 Nidec 兩組風扇全速。風扇轉速及馬達溫度是否改善仍須實機讀回，
不能由程式命令或圖紙推定。
