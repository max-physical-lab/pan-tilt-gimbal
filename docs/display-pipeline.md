# TFT 顯示與網頁預覽

本文件是 TFT renderer、螢幕資料來源與網頁預覽的交接說明。新功能應沿用資料來源與繪圖邊界，不另開硬體讀取者或讓網頁直接碰螢幕裝置。

## 第一性原理與證據邊界

系統只有一個畫面模型：Pi 上的 renderer 把唯讀遙測排版成 240×320 RGB 畫布；同一份畫布一方面交給 framebuffer writer 顯示在 TFT，另一方面以 PNG 提供給網站。TFT writer 會轉成面板 framebuffer 的原生像素格式，瀏覽器則使用 RGB PNG；文字、位置與狀態內容保持同步，顏色可能因面板位元深度的量化有些微差異。網站不另畫一套相似介面，因此兩邊共享同一個應用程式輸出。

目前 Lyra 的螢幕由 `panel-mipi-dbi-spi` 驅動，使用 240×320 framebuffer；Device Tree 將面板設為 `write-only`，GPIO9 作背光且不提供 MISO 面板回讀。因此 renderer-output 預覽適配這個模組，而且不依賴 SPI 速度、MISO 或特定 framebuffer 像素打包。換成同尺寸螢幕時，網頁 API 不必知道底層驅動；解析度或方向改變時，renderer 和預覽尺寸則必須一起更新。

**網頁顯示的是「顯示程式輸出預覽」，不是 LCD 實際畫素回讀。** 它能回答「Pi 的顯示程式準備送出哪一張畫面」，不能回答「SPI 傳輸已完成、背光已亮或 LCD 玻璃上每個像素都正確」。目前面板唯寫，無法從面板取回實際顯示像素；要驗證實體畫面仍需目視或外部相機。Linux framebuffer 的擷取仍可作為人工診斷工具，但不拿它當網站預覽的真相來源。

**寫入 framebuffer 成功 ≠ 面板在掃描。** 若 DRM CRTC 被關閉（`/sys/class/graphics/fb0/blank` 為 `4`、`/sys/class/drm/card0-SPI-1/enabled` 為 `disabled`），renderer 仍正常寫入、網頁預覽也有畫面，但實體 TFT 全黑。renderer 在開啟 framebuffer 時以 `FBIOBLANK` ioctl 主動 unblank，之後約每 5 秒檢查 `blank`，非 `0` 就再 unblank、強制整幀重畫並記錄 warning；次數在 status 的 `unblank_count`。用 ioctl 而非寫 sysfs，因為服務啟用 `ProtectKernelTunables`。實體不亮時先 `cat /sys/class/graphics/fb0/blank`。

單一 renderer 是應用程式層的唯一畫面作者。所有本專案 renderer 入口共用 `/run/lock/pan-tilt-gimbal-tft-display-framebuffer.lock`，不依賴監控服務先啟動或其 RuntimeDirectory 尚存在；因此單次診斷繪圖也能使用同一把鎖。鎖檔位於 volatile `/run`，主機重開後自然消失，不寫入 SD 卡。服務的 status／PNG 仍放在自己的 RuntimeDirectory，僅在 systemd restart 期間保留。這是合作式 advisory lock，不會阻止不遵守協議的其他程式直接開啟 framebuffer；因此部署仍須檢查當下可寫程序，並解除 framebuffer console 綁定。若其他程式可能覆蓋畫面，應修正裝置權限／服務擁有權，而不是額外輪詢 `/dev/fb*` 假裝讀到了 LCD 實際輸出。

發布前會確認 framebuffer console 已解除綁定，並掃描 `/proc/*/fd`，要求當下唯一以可寫模式開啟面板 framebuffer 的程序就是 TFT renderer；這是發布時點的檢查，不是核心層永久獨佔保證。`fbcon=map:1` 只在 `/proc/fb` 證明 ST7789 是唯一的 `fb0` 時才安全；否則發布拒絕，避免核心把 console 導向另一個 framebuffer 或 TFT。部署會安全備份並原子加入此參數，讓下次開機不把唯一的 `fb0` 交給 framebuffer console；這不會令目前這次開機即時改變，也不會自動重開機。收據分開標示目前 console 綁定、開機參數是否已保存，以及是否仍待重開驗證。若出現另一個 framebuffer writer、console 綁定或設定衝突，部署會拒絕套用。

網頁用途是遠端快速看同一套狀態畫面，不是影片。畫面中變動最快的姿態區約每秒更新 9 次，因此預覽上限設為 10Hz，避免鏡像頻率明顯落後於實際顯示；靜止時仍以 1Hz 心跳維持新鮮度，ETag 讓未變畫面不重傳。這是狀態畫面鏡像，不是 52Hz IMU 資料串流；沒有證據顯示 WebSocket／WebRTC 或 52Hz 畫面推送能改善操作判斷，因此不引入額外常駐連線、播放器或新服務。

## 元件與唯一責任

| 元件 | 責任 | 不可做的事 |
| --- | --- | --- |
| `tools/gimbal_tft_display.py` | 程序入口、唯讀資料收集、IMU SSE 訂閱、唯一 framebuffer writer、renderer-output 預覽 | 不直接讀 CAN 或 I²C、不控制 GPIO／馬達／風扇 |
| `src/gimbalctl/display/model.py` | 遙測欄位、單位、新鮮度與可信度型別 | 不讀硬體或網路 |
| `src/gimbalctl/display/sources.py` | IMU 串流解析、Pan encoder 速度追蹤 | 不建立第二個 I²C 擁有者 |
| `src/gimbalctl/display/attitude.py` | 相對 Roll／Pitch 估計與明確降級 | 不輸出絕對航向；不把未驗證 Pan 方向當成校正 |
| `src/gimbalctl/display/history.py` | 有界、記憶體內歷史與缺樣標記 | 不持續寫 SD 卡 |
| `src/gimbalctl/display/layout.py`, `canvas.py`, `widgets.py`, `scaling.py` | 240×320 幾何、純函式穩健縮放、像素繪圖與畫面區塊 | 不讀來源或做硬體控制 |
| `src/gimbalctl/display/runtime.py` | 分區更新排程、共用畫布與重畫區診斷 | 不擁有外部設備 |
| `tools/gimbal_panel.py`, `src/gimbalctl/panel/web_assets.py`, `web/system/display-mirror.mjs`, `web/system.html` 及其他頁面 | 面板驗證 renderer-output PNG、同源 HTTP；web_assets 由 gimbal_panel 啟動時載入；瀏覽器模組 (display-mirror.mjs, display-card.mjs) 管理預覽資源 | 不開 framebuffer／SPI，不回寫 Pi 顯示器 |

一般變更要同步維護對應模組、測試與本文件；部署時 TFT release 必須包含 renderer 直接匯入的完整 `src/gimbalctl/display/` 模組集合，並由執行程序回報模組來源與整體雜湊。

## TFT 畫面資訊層級

240×320 畫面按「先判斷設備能不能動，再看姿態，最後看主機趨勢」排列：

1. **頁首：時間、馬達使能、CAN**。時間只顯示到分鐘；`MOT EN ON/OFF/?` 是馬達使能輸出狀態，不是馬達端電壓量測；`CAN OK/--/ERR/?` 是 CAN 回報。
2. **兩軸：Encoder 累計角度與保持狀態**。角度來自既有馬達 encoder 累計值；`HLD` 表示驅動器回報保持，`FREE` 表示放鬆，`--` 表示目前不可用。大字只強調數值，不改變資料精度或控制方式。
3. **BASE TILT：相對 Roll／Pitch**。數字和小型水平儀同源於既有姿態估計器，不是絕對航向，也不是相機畫面或馬達角度。`LIVE`、`DEG`、`STALE`、`CAL`、`N/A` 說明資料品質；`52HZ` 是 IMU 樣本率，不是螢幕刷新率。
4. **風扇：模式與輸出**。顯示 AUTO、ON 或 OFF；只有確認為 PWM 驅動且取得輸出讀值時才顯示 `PWM xx%`。GPIO 數位開關不會被假裝成可調速 PWM；百分比是輸出讀值，不是轉速回授。`!` 表示 failsafe。
5. **HOST / 120S：主機指標與趨勢**。底部用四宮格固定排列 CPU、CPU 溫度、記憶體、1 分鐘 load average；每格分成三條互不重疊的橫帶：第一行左側名稱、右側 L/H 極值；第二行放大的目前值；第三行最近 120 秒小趨勢。L/H 放不下時先省略小數，再只保留 H；單位分別是 `%`、`°C`、`%`、load。`scaling.py` 對每格目前可見資料獨立使用穩健分位範圍，低振幅變化不會被固定全域刻度壓扁；真實極值以 L/H 數值和邊界標記保留。這只改變圖形比例，不改寫量測值。歷史缺樣保留斷點，不連成虛構曲線。

底部只在有 undervoltage、風扇故障／failsafe 或 IMU 品質異常時列警告；正常時留白，不用泛稱「OK」掩蓋其他區塊的狀態。畫面秒數雖由來源提供，但不可見的秒數變化不觸發重畫；可見的分鐘、電源或 CAN 狀態變更仍會更新頁首。

## 資料來源與更新節奏

- 馬達、encoder、保持狀態、供電控制腳狀態：讀既有 gimbal API。
- 風扇模式與輸出命令：讀既有風扇 API；沒有 RPM 回授就不顯示實際 RPM。
- IMU：讀既有 observer 的本機 SSE 串流（預設 52Hz；observer 的 `stream_hz` 可調至 104/208/416 Hz，TFT 不需改動，姿態時間常數以時間計）；不另開 I²C。估計器消化新樣本，但畫布採最新狀態，不排隊重播舊畫格。
- CPU、溫度、記憶體與 load：從 Pi 本機 `/proc`／thermal sysfs 取樣，約 1Hz。
- 主程序以 100ms 週期處理狀態；IMU SSE 樣本照來源速率持續送入估計器，但姿態區最多約 10Hz 檢查並且只在畫面可見資料改變時重畫。馬達／風扇與頁首只在畫面資料改變時重畫；系統歷史圖約 1Hz 更新。
- renderer 會回報每區最後更新時間與單調時鐘年齡。framebuffer writer 只比較 renderer 標記的畫布損傷區域，再提交有變化的像素；`pixels_compared` 是使用者空間實際比較量，`changed_pixels`／`framebuffer_bytes_written` 是使用者空間寫入統計，都不是 SPI trace 或 LCD 實際傳輸量。沒有畫布損傷時不掃描畫面。

姿態只報相對靜止基準的 Roll／Pitch：陀螺儀負責短期變化，加速度計在接近 1g 且時間對齊時修正漂移。Pan 速度接近零時不需方向補償；Pan 移動且方向未經實機驗證時必須標成降級。只有明確配置 `GIMBAL_PAN_DIRECTION_SIGN`（`1` 或 `-1`）並同時設定 `GIMBAL_PAN_DIRECTION_VERIFIED=1` 才允許補償。不可只因 encoder 有數字就自行猜正負。LSM6DS3 沒有磁力計，不能提供無漂移絕對 yaw；線性加速度也可能污染重力傾角。

## 網頁預覽協定

1. framebuffer writer 完成該輪畫布寫入後，顯示程序以**同一份 `composition.rgb` 畫布**發布網站 PNG；兩者不會各自排版。RGB565 面板與 RGB PNG 的顏色量化可能略有不同，但尺寸、文字、位置和資料一致。畫布改變時最多每 100ms 發布一次 PNG，約 10Hz，與實測約 9Hz 的姿態區更新節奏相符。這仍是狀態畫面鏡像，不是逐個 TFT 更新週期同步的影片，也不把 52Hz IMU 樣本速率當成畫面更新率。
2. `rendered_at` 與 `heartbeat_at` 是供人理解的日曆時間；是否新鮮改用同一部 Pi 的 `heartbeat_monotonic_ns`，避免 NTP 校時讓有效預覽被誤判。畫面靜止時每秒只刷新心跳中繼資料，不重複壓縮或寫入相同 PNG。
3. PNG 與狀態檔位於 `/run/pan-tilt-gimbal-tft-display/`，各自原子替換並帶序號、單調心跳與 SHA-256；消費端讀完 PNG 後再次讀狀態，確認序號與雜湊仍一致，以處理兩個檔案更新間的競態。不寫入 SD 卡。
4. `GET /api/display/frame` 只讀取顯示程序已產生的 PNG，檢查來源標記、尺寸、雜湊、狀態與 renderer 單調心跳新鮮度，再回應 PNG。帶相同 `If-None-Match` 時回 304；過期／不一致時回 503，不把舊圖冒充即時。回應同時帶畫面生成時間和服務心跳時間，兩者僅供閱讀，不拿來計算存活時間。
5. 瀏覽器前景每 100ms 條件檢查，最多約 10 次／秒；未變時回應 304，不下載或重新解碼圖片。背景分頁或被隱藏的頁籤降到每秒檢查；中斷時保留最後畫面並標示狀態。連續失敗時重試間隔由 100ms 逐步退到 1 秒（本機預覽沒有 `/run` 畫面檔時不會以 10Hz 打 503）；失敗回應帶 `reason`（`stale` 渲染程式停止、`syncing` 畫面與狀態短暫不同步、`invalid` 資料格式不符、`not_ready` 檔案尚未出現），讓網頁區分「過期」與「錯誤」。過期畫面不會回 304。以目前約 2.9KB 的 PNG 計算，即使每次都變動，影像負載上限約 29KB/s；實際通常更低，因為未變畫面不傳 PNG。

預覽只經面板既有的同源服務提供；面板不取得 `/dev/fb*` 權限、不開第二個 listener，也不直接暴露 Lyra 本機服務到 LAN 或公網。

發布依賴順序是先部署並驗證 TFT renderer，再部署網站面板。面板預檢要求 Lyra 上已有新鮮、雜湊一致的 renderer-output；面板部署後再以實際 HTTP endpoint 驗證 PNG。任一階段不通過，就不宣告網站鏡像完成。

## 修改與驗收

- 純邏輯測試：`uv run pytest -q tests/display/test_display_attitude.py tests/display/test_tft_display.py tests/display/test_tft_web_mirror.py`。
- 全專案品質檢查：`uv run pytest -q`、`uv run ruff check .`、`git diff --check`。
- 預覽測試要涵蓋：只接受 renderer-output 來源、PNG 雜湊／尺寸、原子一致性、ETag 304、新畫面合併節流、靜止畫面的 1 秒心跳不重寫 PNG、過期拒絕、瀏覽器前景／背景輪詢。人工 framebuffer 擷取另行測試，不作為網站預覽來源。
- 實機發布另確認正在跑的 renderer 入口與所有 display module 雜湊、framebuffer 仍屬於 `spi0.0` 且為 240×320、renderer-output 的 frame sequence 持續前進、靜止時 `pixels_compared` 接近零且姿態更新時僅比較姿態損傷區、其他服務與 GPIO 狀態不變。
- 程序健康、framebuffer 擷取、預覽 PNG 都不能單獨證明 LCD 實際發光；實體畫面仍要另外目視確認。若現場結果與預覽不同，先比對 framebuffer 擷取，再檢查核心／SPI／面板／背光路徑，不要把網頁預覽標成「硬體回讀」。
