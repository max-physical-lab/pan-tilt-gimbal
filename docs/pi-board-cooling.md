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
GPIO18 是轉速命令，GPIO21 是低側主電流切斷閘，兩者的狀態分開回報。Q3 關閉時，風扇
+12 V 正極及 PWM／FG 訊號線仍連接；這是中斷預期的馬達供電回流路徑，不代表四條線都
完成電氣隔離或已有零漏電流的量測證明。

- 要求 0% 時先把 PWM 設為 0，再讓 GPIO21 關閉 Q3；要求非零時先維持 PWM 0，打開 Q3，
  再送出目標 PWM。Q3 中斷主電流回流，GPIO18 負責調速。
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

## API

- `GET /api/fan/status`、`POST /api/fan/mode`、`POST /api/fan/settings`：Pi 風扇。
- `GET /api/nidec-fan/status`：溫度探頭、曲線、要求／回讀 PWM、Q3 與 FG RPM 狀態。
- `POST /api/nidec-fan/mode`：`auto`、`full` 或 `stop`。
- `POST /api/nidec-fan/duty`：`{"duty_percent":0..100}` 手動輸出；0 會關閉 Q3。
- `POST /api/nidec-fan/settings`：儲存 Nidec 自動曲線。
- `GET /api/fan/release`：目前程序的 release ID 與載入檔案雜湊。

服務先啟動本機溫度控制，再等待綁定 Tailnet API 位址；網路暫時不可用不會停止控制迴圈。
systemd 停止後保護要求 Pi 與 Nidec 兩組風扇全速。風扇轉速及溫度是否改善仍須實機讀回，
不能由程式命令或圖紙推定。
