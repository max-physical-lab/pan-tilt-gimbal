# 共用熱管理與風扇控制

`pan-tilt-gimbal-fan-api.service` 是 Pi 主機板散熱與 Nidec 馬達散熱共用的控制服務。兩者
使用同一個溫度曲線控制核心，但各自指定溫度來源、GPIO 輸出和持久化設定。它不操作
GPIO17、馬達電源、CAN 或馬達命令。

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
GPIO19 是轉速命令，GPIO26 是低側主電流切斷閘，兩者可獨立設定並分開回報。風扇的負極必須和
Pi 的 GND 共地，否則 PWM 與 FG 都沒有共同參考。Q3 關閉時，風扇
+12 V 正極及 PWM／FG 訊號線仍連接；這是中斷預期的馬達供電回流路徑，不代表四條線都
完成電氣隔離或已有零漏電流的量測證明。

- GPIO19 的 PWM 設定與 GPIO26 的 Q3 閘門是獨立控制。手動 PWM=0 不會改變 Q3；需用電源閘 API
  明確開關 Q3。自動／全速模式會按目標輸出管理 Q3，停止模式先把 PWM 歸零再關閉 Q3。
- PWM 週期是 100,000,000 ns（10 Hz）。實驗（`docs/measurements/2026-10-05-fan-pwm-ds18b20`）與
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
- GPIO16（實體 Pin 36）共用兩支 DS18B20。兩支都必須被找到且 CRC 正確，自動控制才使用
  較高的有效讀值；任一探頭缺失、CRC 錯誤或過期，自動模式都要求全速。
- 自動溫度曲線尚未設定時同樣維持全速保護。軟體不預設或猜測馬達溫度門檻；使用者可在
  面板儲存曲線，保存在 `/var/lib/pan-tilt-gimbal-fan-api/nidec-settings.json`。
- 4.7 kΩ 的 R1 是 GPIO16 的 DS18B20 DQ 上拉；缺少它時不可預期 1-Wire 探頭能正常讀取。
  這不會阻止控制軟體啟動，卻會讓自動模式停留在全速保護。

韌體讀值分開呈現要求 PWM、核心 PWM sysfs 回讀、GPIO26 Q3 狀態及風扇 A 的 FG 轉速。GPIO
與 PWM 的數位讀回只證明軟體輸出狀態；各風扇只有自己的 FG 腳（A：GPIO21、B：GPIO20）有新鮮脈衝時才顯示實測 RPM。兩顆風扇
共用供電與 PWM，但各自回讀，彼此不能代替。GPIO26
的讀回是控制線狀態，並非風扇電流或 Q3 漏電流的量測。若要求確認負載端完全無電，需在
風扇供電回路直接量測；本軟體只確認 GPIO 控制狀態、PWM 回讀與可取得的 FG 脈衝。

## 更換腳位

風扇子系統的所有 BCM GPIO 只在 `deploy/config/fan-pins.json` 宣告一次（`cpu_fan`、`nidec_pwm`、
`nidec_tach`、`nidec_power_gate`、`nidec_probes`）。服務（`src/gimbalctl/hardware/fan_pins.py` 驗證後匯入 `fan.py`）、
`gimbal-nidec-pwm` overlay 的 `gpio=` 參數、1-Wire 的 `gpiopin=`，以及發布器的各項檢查，全都由它推導。
驗證會拒絕重複腳位，以及已被其他裝置佔用的腳位（IMU I²C／INT1、TFT SPI／DC／RES／背光、馬達電源 GPIO17）。

改法：編輯該檔、commit，走一般 `fan-control` 發布流程。

- **`nidec_tach`、`nidec_power_gate`、`cpu_fan`：**服務重啟即生效，不需重開機。
- **`nidec_pwm`、`nidec_probes`：**兩者由開機時套用的 overlay 決定。發布器會寫入新的 `config.txt` 參數與
  overlay，但即時核心上的 overlay 仍在舊腳位，所以回報 `reboot_required: true`。重開機前服務處於全速保護
  （PWM 輸出未就緒、Q3 導通），之後重新執行 `verify` 才會用嚴格檢查確認新腳位。發布器不會自行重開機。

互換 PWM 與 FG 腳位的例子：把 `nidec_pwm` 與 `nidec_tach` 對調、發布、重開機、`verify`。

## API

- `GET /api/fan/status`、`POST /api/fan/mode`、`POST /api/fan/settings`：Pi 風扇。
- `GET /api/power-monitor/status`：INA3221（I²C1 0x40，三路高側分流）的電壓／電流／功率讀回。通道名稱、分流阻值與 IN+/IN− 接反的符號補正都在 `deploy/config/power-monitor.json`；取樣在獨立執行緒，晶片缺失或匯流排錯誤只回 `available:false` 與原因，不影響溫控。這是暫存器讀回，不是校正過的儀器。系統總覽頁的「電壓／電流／功率」卡片讀這個端點。
**以風扇自身 PWM 線調速（2026-10-06）：**藍線（GPIO19）以
10 Hz 開漏軟體 PWM（`gimbal-nidec-pwm` overlay）調速，黃線（GPIO21）回讀 FG（上升緣、內部上拉、不去彈跳），
`NIDEC_TACH_ENABLED = True`。先前「風扇 PWM 輸入無效、FG 只有雜訊」的診斷來自風扇與 Pi 沒有共地以及推挽
PWM 邊緣串擾，不是風扇本身壞了；共地並改用低頻開漏 PWM 後曲線近乎線性。
Q3（GPIO26，Pin 37）在 `pwm_wire` 下只作電源切斷閘。若風扇改為直接接穩定 12 V、不經 Q3，「停止」要靠
速度拉桿拉到約 12% 以下（風扇不轉）。服務停止時 `ExecStopPost` 的 failsafe 把 PWM 線放開（全速）並導通 Q3。

- `GET /api/nidec-fan/status`：溫度探頭、曲線、要求／回讀 PWM、Q3 與 FG RPM 狀態。
- `POST /api/nidec-fan/mode`：`auto`、`full` 或 `stop`；`stop` 會把 PWM 歸零並關閉 Q3。
- `POST /api/nidec-fan/duty`：`{"duty_percent":0..100}` 相容的整數百分比手動 PWM；不更動 Q3。
- `POST /api/nidec-fan/pwm`：`{"duty_ns":0..100000000}` 直接設定 GPIO19 的 PWM 高電位脈寬，整數奈秒步進；不更動 Q3。
- `POST /api/nidec-fan/power`：`{"enabled":true|false}` 獨立切換 GPIO26/Q3；不更動 PWM。直接控制 Q3 會將風扇控制切到手動，保留當前 PWM 並避免自動模式在下一個取樣週期改回閘門狀態。
- 狀態回報 `pwm_period_ns`、`pwm_duty_cycle_ns`、`pwm_sysfs_resolution_ns` 與 `power_gate`，分開表示設定值和讀回值。
- `POST /api/nidec-fan/settings`：儲存 Nidec 自動曲線。
- `GET /api/fan/release`：目前程序的 release ID 與載入檔案雜湊。

服務先啟動本機溫度控制，再等待綁定 Tailnet API 位址；網路暫時不可用不會停止控制迴圈。
systemd 停止後保護要求 Pi 與 Nidec 兩組風扇全速。風扇轉速及溫度是否改善仍須實機讀回，
不能由程式命令或圖紙推定。
