# TFT 顯示與網頁預覽

本文件是 TFT renderer、螢幕資料來源與網頁預覽的交接說明。新功能應沿用資料來源與繪圖邊界，不另開硬體讀取者或讓網頁直接碰螢幕裝置。

## 第一性原理與證據邊界

系統只有一個畫面模型：Pi 上的 renderer 把唯讀遙測排版成 240×320 RGB 畫布，再將它寫入 Linux framebuffer。網頁分享這份畫布；它不重新畫一套相似 UI，也不讀 SPI／framebuffer 裝置。

這個設計適用於目前的 ST7789 與 `panel-mipi-dbi` framebuffer 路徑，也避免網頁服務取得 `/dev/fb*` 或 SPI 權限。底層改成同尺寸、同方向的 framebuffer 驅動時，預覽 API 不需改動；若面板解析度、旋轉方向、色彩格式或 renderer layout 改變，就必須同步更新 framebuffer 驗證、renderer 和預覽規格。

**網頁顯示的是「程式輸出預覽」，不是 LCD 實際像素回讀。** RGB 畫布通過 framebuffer 寫入呼叫，代表軟體已提交內容，不代表核心已完成 SPI 傳輸、面板沒有被別的 writer 覆蓋、背光已亮，或 LCD 玻璃實際顯示正確。這個界線也適用於 PPM framebuffer 擷取；要證明實體發光仍需現場目視或相機拍攝。

網頁用途是遠端快速看同一套狀態畫面，不是影片。4Hz 條件輪詢足以看狀態與低頻曲線；沒有證據顯示 WebSocket／WebRTC 或 52Hz 畫面推送能改善操作判斷，因此不引入額外常駐連線、播放器或新服務。

## 元件與唯一責任

| 元件 | 責任 | 不可做的事 |
| --- | --- | --- |
| `tools/gimbal_tft_display.py` | 程序入口、唯讀資料收集、IMU SSE 訂閱、framebuffer writer、狀態／預覽快照 | 不直接讀 CAN 或 I²C、不控制 GPIO／馬達／風扇 |
| `src/gimbalctl/display/model.py` | 遙測欄位、單位、新鮮度與可信度型別 | 不讀硬體或網路 |
| `src/gimbalctl/display/sources.py` | IMU 串流解析、Pan encoder 速度追蹤 | 不建立第二個 I²C 擁有者 |
| `src/gimbalctl/display/attitude.py` | 相對 Roll／Pitch 估計與明確降級 | 不輸出絕對航向；不把未驗證 Pan 方向當成校正 |
| `src/gimbalctl/display/history.py` | 有界、記憶體內歷史與缺樣標記 | 不持續寫 SD 卡 |
| `src/gimbalctl/display/layout.py`, `canvas.py`, `widgets.py` | 240×320 幾何、像素繪圖與畫面區塊 | 不讀來源或做硬體控制 |
| `src/gimbalctl/display/runtime.py` | 分區更新排程、共用畫布與重畫區診斷 | 不擁有外部設備 |
| `tools/gimbal_panel.py` + `web/gimbal_panel.html` | 驗證預覽快照、同源 HTTP 與瀏覽器呈現 | 不開 framebuffer／SPI，不回寫 Pi 顯示器 |

一般變更要同步維護對應模組、測試與本文件；部署時 TFT release 必須包含 renderer 直接匯入的完整 `src/gimbalctl/display/` 模組集合，並由執行程序回報模組來源與整體雜湊。

## 資料來源與更新節奏

- 馬達、encoder、保持狀態、供電控制腳狀態：讀既有 gimbal API。
- 風扇模式與輸出命令：讀既有風扇 API；沒有 RPM 回授就不顯示實際 RPM。
- IMU：讀既有 observer 的本機 SSE 串流（52Hz），不另開 I²C。估計器消化新樣本，但畫布採最新狀態，不排隊重播舊畫格。
- CPU、溫度、記憶體與 load：從 Pi 本機 `/proc`／thermal sysfs 取樣，約 1Hz。
- 主程序以 100ms 週期處理狀態；馬達／風扇與頁首最多約 10Hz，姿態圖最多約 10Hz，系統歷史區約 1Hz。
- TFT framebuffer 寫入只提交改變像素的區域。狀態中的「changed pixels／framebuffer bytes」是使用者空間寫入統計，不是 SPI trace 或 LCD 實際傳輸量。

姿態只報相對靜止基準的 Roll／Pitch：陀螺儀負責短期變化，加速度計在接近 1g 且時間對齊時修正漂移。Pan 速度接近零時不需方向補償；Pan 移動且方向未經實機驗證時必須標成降級。只有明確配置 `GIMBAL_PAN_DIRECTION_SIGN`（`1` 或 `-1`）並同時設定 `GIMBAL_PAN_DIRECTION_VERIFIED=1` 才允許補償。不可只因 encoder 有數字就自行猜正負。LSM6DS3 沒有磁力計，不能提供無漂移絕對 yaw；線性加速度也可能污染重力傾角。

## 網頁預覽協定

1. renderer 完成一次 RGB 畫布提交後，只在有尚未鏡像的變化且距上次發布至少 250ms 時產生 PNG；連續多個 100ms 畫格合併為最新一張。畫面靜止時每秒更新一次心跳。
2. PNG 與狀態檔位於 `/run/pan-tilt-gimbal-tft-display/`，以原子替換、序號、時間戳與 SHA-256 避免讀到半張或不匹配資料；不寫入 SD 卡。
3. `GET /api/display/frame` 只讀取畫面，檢查尺寸、雜湊、狀態與新鮮度，再回應 PNG。帶相同 `If-None-Match` 時回 304；過期／不一致時回 503，不把舊圖冒充即時。
4. 瀏覽器前景每 250ms 條件檢查，最多約 4 次／秒下載；未變的回應不重新解碼圖片。背景分頁降到每秒檢查；中斷時保留最後畫面並標示狀態。

預覽只經面板既有的同源服務提供；面板不取得 `/dev/fb*` 權限、不開第二個 listener，也不直接暴露 Lyra 本機服務到 LAN 或公網。

## 修改與驗收

- 純邏輯測試：`uv run pytest -q tests/test_display_attitude.py tests/test_tft_display.py tests/test_tft_web_mirror.py`。
- 全專案品質檢查：`uv run pytest -q`、`uv run ruff check .`、`git diff --check`。
- 預覽測試要涵蓋：PNG 雜湊／尺寸、原子一致性、ETag 304、新畫面合併節流、1 秒靜態心跳、過期拒絕、瀏覽器前景／背景輪詢。
- 實機發布另確認正在跑的 renderer 入口與所有 display module 雜湊、framebuffer 仍屬於 `spi0.0` 且為 240×320、frame sequence 持續前進、其他服務與 GPIO 狀態不變。
- 程序健康、framebuffer 擷取、預覽 PNG 都不能單獨證明 LCD 實際發光；實體畫面仍要另外目視確認。若現場結果與預覽不同，先比對 framebuffer 擷取，再檢查核心／SPI／面板／背光路徑，不要把網頁預覽標成「硬體回讀」。
