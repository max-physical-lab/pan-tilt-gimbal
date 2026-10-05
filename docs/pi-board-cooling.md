# 共用熱管理與風扇控制

`pan-tilt-gimbal-fan-api.service` 是 Pi 主機板散熱與 Nidec 馬達散熱共用的控制服務。兩者
使用同一個溫度曲線控制核心，但各自指定溫度來源、GPIO 輸出和持久化設定。它不操作
GPIO17、馬達電源、CAN 或馬達命令。

## Pi 主機板風扇

- GPIO26（實體 Pin 37）控制三顆 3010 風扇的 Q2 開／關輸出。
- 自動模式讀 Pi CPU 溫度；沿用實機目前讀回的設定：60°C 開始、70°C 全速、回差 5°C、最低
  轉速 45%。正式發布會把這組既有設定遷移到共用服務，不會改變目前 CPU 風扇的觸發點。
- CPU 溫度失效時自動要求全速。服務停止時，systemd 的停止後保護也會要求全速。
- 設定保存在 `/var/lib/pan-tilt-gimbal-fan-api/settings.json`，模式在服務重啟後回到自動。

## Nidec 馬達散熱風扇

本機接線是兩顆 Nidec W40S12BS4A5-07：XL4015 將經總開關的 +20V 降為 +12V；兩顆風扇
共用 GPIO18（實體 Pin 12）的 25 kHz 開漏 PWM；GPIO23（實體 Pin 16）只回讀風扇 A 的 FG；
風扇 B 的 FG 不接。GPIO21（實體 Pin 40）控制 Q3，切斷兩顆風扇共用的低側馬達電流回路。
GPIO18 是轉速命令，GPIO21 是低側主電流切斷閘，兩者可獨立設定並分開回報。Q3 關閉時，風扇
+12 V 正極及 PWM／FG 訊號線仍連接；這是中斷預期的馬達供電回流路徑，不代表四條線都
完成電氣隔離或已有零漏電流的量測證明。

- GPIO18 的 PWM 設定與 GPIO21 的 Q3 閘門是獨立控制。手動 PWM=0 不會改變 Q3；需用電源閘 API
  明確開關 Q3。自動／全速模式會按目標輸出管理 Q3，停止模式先把 PWM 歸零再關閉 Q3。
- PWM 週期是 40,000 ns（25 kHz）。底層 Linux PWM sysfs 使用整數奈秒，精細控制 API 接受
  0–40,000 ns、每步 1 ns；理論輸入步進為 0.0025 個百分點。讀回反映核心 PWM sysfs 值，
  不等於示波器量到的實際邊緣精度；GPIO 軟體 PWM 的實際抖動／最小可重複脈寬仍需量測。
- GPIO18 由專用 `gimbal-nidec-pwm` Device Tree overlay 建立軟體 PWM，GPIO 描述子必須帶
  `GPIO_OPEN_DRAIN` 旗標；服務也會檢查該旗標，不接受一般推挽 PWM。控制線只下拉或釋放，
  不會由 Pi 把高電位推送進風扇訊號腳。Nidec 公開的相近 W40 型號資料採 OD/OC 控制；本機
  型號的 PWM 波形與 RPM 對應仍須用風扇 A 的 FG 及實際訊號量測確認。
- 服務啟動後回到自動。手動停止會讓 PWM 歸零並關閉 Q3；自動全速保護或服務停止保護會
  打開 Q3 並要求 100%。
- GPIO12（實體 Pin 32）共用兩支 DS18B20。兩支都必須被找到且 CRC 正確，自動控制才使用
  較高的有效讀值；任一探頭缺失、CRC 錯誤或過期，自動模式都要求全速。
- 自動溫度曲線尚未設定時同樣維持全速保護。軟體不預設或猜測馬達溫度門檻；使用者可在
  面板儲存曲線，保存在 `/var/lib/pan-tilt-gimbal-fan-api/nidec-settings.json`。
- 4.7 kΩ 的 R1 是 GPIO12 的 DS18B20 DQ 上拉；缺少它時不可預期 1-Wire 探頭能正常讀取。
  這不會阻止控制軟體啟動，卻會讓自動模式停留在全速保護。

韌體讀值分開呈現要求 PWM、核心 PWM sysfs 回讀、GPIO21 Q3 狀態及風扇 A 的 FG 轉速。GPIO
與 PWM 的數位讀回只證明軟體輸出狀態；只有 GPIO23 有新鮮脈衝時才顯示實測 RPM。兩顆風扇
共用供電與 PWM，但只有風扇 A 接 FG，因此不能把單一 RPM 當成兩顆各自的轉速證明。GPIO21
的讀回是控制線狀態，並非風扇電流或 Q3 漏電流的量測。若要求確認負載端完全無電，需在
風扇供電回路直接量測；本軟體只確認 GPIO 控制狀態、PWM 回讀與可取得的 FG 脈衝。

## 更換腳位

風扇子系統的所有 BCM GPIO 只在 `deploy/fan-pins.json` 宣告一次（`cpu_fan`、`nidec_pwm`、
`nidec_tach`、`nidec_power_gate`、`nidec_probes`）。服務（`src/gimbalctl/fan_pins.py` 驗證後匯入 `fan.py`）、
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
**目前以 Q3 閘極硬體 PWM 調速（2026-10-05）：**實測風扇只要 Q3 導通就全速，風扇 PWM 輸入無效（GPIO23 的接腳無法被拉低），
FG 只有不規則雜訊。因此 `fan.py` 的 `NIDEC_SPEED_CONTROL = "gate_pwm"`：Q3（LR7843）的 IN 線接 Pin 33（GPIO13），
由 Pi 4 的 PWM0 硬體 PWM 切斷風扇低側供電；CPU 風扇接 Pin 35（GPIO19），同樣走硬體 PWM。
GPIO13 與 GPIO19 同屬 PWM0 通道 1：同一通道上的腳位波形相同，因此共用通道時取兩邊要求的較大值；任一邊要求為 0 時，
該腳位以 `pinctrl` 強制拉低，仍能獨立停轉。要完全獨立調速，需把其中一條線改到通道 0 的 GPIO12／GPIO18。
頻率為全域選單（500／1000／2000／5000／10000／20000／25000 Hz，`NIDEC_GATE_PWM_HZ_CHOICES`），預設 20000 Hz，可由面板下拉選單或
`POST /api/nidec-fan/gate-frequency {"hz":…}` 即時切換，重啟後回到預設。狀態的 `power_gate.pwm` 回報由 sysfs 與 `pinctrl` 實際讀回的
週期、占空比、啟用狀態與腳位功能（`PWM0_1`）。服務關閉時兩個腳位以 `pinctrl` 驅動為高（全速），`ExecStopPost` 的 failsafe 也是如此。
`/pwm` 的 `duty_ns` 在此模式下代表 Q3 導通比例（0..40000 的正規化刻度），風扇自身的 PWM 輸入維持釋放。轉速回讀停用（`NIDEC_TACH_ENABLED = False`），
面板顯示「未測量」。`"pwm_wire"` 與 `"on_off"` 仍可選；閘極腳位沒有硬體 PWM 時自動退回 `on_off`。
開機 overlay 由 deployer 管理：`dtoverlay=pwm-2chan,pin=13,func=4,pin2=19,func2=2`（只有一個硬體腳位時用 `pwm`）。

- `GET /api/nidec-fan/status`：溫度探頭、曲線、要求／回讀 PWM、Q3 與 FG RPM 狀態。
- `POST /api/nidec-fan/mode`：`auto`、`full` 或 `stop`；`stop` 會把 PWM 歸零並關閉 Q3。
- `POST /api/nidec-fan/duty`：`{"duty_percent":0..100}` 相容的整數百分比手動 PWM；不更動 Q3。
- `POST /api/nidec-fan/pwm`：`{"duty_ns":0..40000}` 直接設定 GPIO18 的 PWM 高電位脈寬，整數奈秒步進；不更動 Q3。
- `POST /api/nidec-fan/power`：`{"enabled":true|false}` 獨立切換 GPIO21/Q3；不更動 PWM。直接控制 Q3 會將風扇控制切到手動，保留當前 PWM 並避免自動模式在下一個取樣週期改回閘門狀態。
- 狀態回報 `pwm_period_ns`、`pwm_duty_cycle_ns`、`pwm_sysfs_resolution_ns` 與 `power_gate`，分開表示設定值和讀回值。
- `POST /api/nidec-fan/settings`：儲存 Nidec 自動曲線。
- `GET /api/fan/release`：目前程序的 release ID 與載入檔案雜湊。

服務先啟動本機溫度控制，再等待綁定 Tailnet API 位址；網路暫時不可用不會停止控制迴圈。
systemd 停止後保護要求 Pi 與 Nidec 兩組風扇全速。風扇轉速及溫度是否改善仍須實機讀回，
不能由程式命令或圖紙推定。
