# Pi 主機板散熱風扇

GPIO26（實體 Pin 37）控制的是 Raspberry Pi 主機板／SoC 風扇，與雲台馬達完全分開。
自動控制只讀 Pi CPU 溫度，不讀馬達溫度、不操作 GPIO17、馬達電源或 CAN。

## 控制方式

- **自動**：預設 CPU 到 42°C 開始散熱；風扇已開時，降到 40°C 才關，避免臨界點反覆切換。
- **全速**：GPIO26 維持開啟。
- **關閉**：手動關閉；服務或 Pi 重啟後回到自動，避免手動關閉被永久保留。
- CPU 溫度讀不到時，自動模式會要求風扇開啟；輸出錯誤會顯示在面板。
- 自動設定保存在 `/var/lib/pan-tilt-gimbal-fan-api/settings.json`；模式不持久化。

目前已知接法只支援數位開／關，不會讓 MOSFET 在 45% 等設定下變成低速；輸出回報是
GPIO 命令讀回，不是轉速或風量量測。自動曲線的 50°C 預設是高溫警戒點，不是硬體溫度
上限，也不保證 CPU 一定低於 50°C。PWM 模式下，預設曲線則由 42°C 起加速，到 50°C
輸出 100%。

## PWM 與硬體相容性

Pi 4B 的 GPIO26 不提供一般硬體 PWM。本專案備有 Linux 核心 `pwm-gpio` 軟體 PWM 輸出，
週期 40,000 ns（25 kHz），經 `/sys/class/pwm` 控制；Python 不以迴圈 bit-bang。此 PWM
目前預設關閉，只能在確認風扇型號、供電拓樸、MOSFET 極性與額定電壓後，明確指定
`GIMBAL_FAN_OUTPUT=pwm_sysfs` 部署。

不可由 GPIO 靜態高低電位推論風扇可接受供電端 PWM。不同廠牌限制不同；例如 Noctua
要求使用指定的 PWM 控制腳，並警告不要在供電線上施加 PWM。若風扇有獨立 PWM 控制線，
不可把供電端當成 PWM 訊號端切換。部署程序會檢查核心 PWM 裝置的 Device Tree `gpios`
是否確實映射到 BCM GPIO26；只看到 `pwm-gpio` 名稱不足以啟動。

## API 與服務

- `GET /api/fan/status`：模式、Pi CPU 溫度、新鮮度、輸出狀態、設定與錯誤。
- `POST /api/fan/mode`：`{"mode":"auto"|"on"|"off"}`。
- `POST /api/fan/settings`：開始溫度、50°C警戒／全速點、回差；只有 PWM 模式可調最低輸出。
- `pan-tilt-gimbal-fan-api.service` 在本機檢查與控制溫度，不等待網路或 Tailscale；網頁 API 另行重試。
  服務停止時會嘗試將風扇打開。它不控制 GPIO17、馬達電源或 CAN。

## 驗收界線

GPIO 輸出設定成功只證明控制命令已送達，沒有 tachometer 就不能宣稱風扇真的旋轉或散熱
有效。PWM 上線後仍須觀察 Pi 溫度、CPU 負載及實際風扇行為；50°C 是控制目標／警戒點，
不是保證不超過的溫度上限。
