# Raspberry Pi 4B ST7789 螢幕

## 接線（以 Raspberry Pi 實體排針編號）

| TFT 腳位 | Pi 實體 Pin | Pi 訊號 | 用途 |
|---|---:|---|---|
| GND | 25 | GND | 共地 |
| VCC | 1 | 3.3 V | 螢幕供電 |
| SCL | 23 | GPIO11 / SPI0 SCLK | SPI 時鐘 |
| SDA | 19 | GPIO10 / SPI0 MOSI | SPI 顯示資料 |
| RES | 22 | GPIO25 | 面板重置 |
| DC | 18 | GPIO24 | 命令／像素資料選擇 |
| CS | 24 | GPIO8 / SPI0 CE0 | SPI 晶片選擇 |
| BL | 21 | GPIO9 / SPI0 MISO | 背光控制；螢幕不使用 MISO 回讀 |

注意：實體 Pin 25 是 GND；BCM GPIO25 是另一腳、實體 Pin 22。GPIO9 是
BCM 編號，實體 Pin 21。不要把 BCM 編號當成實體排針編號。

IMU 使用另一條匯流排：SDA=實體 Pin 3 / GPIO2、SCL=Pin 5 / GPIO3、INT1=Pin 13 /
GPIO27、供電 3.3 V=Pin 17、GND=Pin 20。GPIO27 的中斷目前沒有接入 observer，
但已被硬體接線使用，不能拿來控制螢幕或馬達。

## 軟體路徑

Pi 4B 使用核心 DRM `panel-mipi-dbi` 驅動 ST7789，而不是只把背光腳拉高，也不靠
持續執行的使用者空間 SPI 迴圈。DRM 驅動負責面板重置、初始化、背光與畫面傳輸；
`tools/gimbal_tft_display.py` 產生核心所需的初始化韌體，並透過該 SPI 裝置自己的
Linux framebuffer 寫入簡單的 `active` 狀態畫面。面板的 reset、初始化與像素傳輸
交給核心 DRM；既有的背光服務只負責讓 GPIO9 維持高電位。

SPI 必須標明面板唯寫、釋放 GPIO9 的 MISO 功能；否則同一隻腳同時被 SPI pinmux
當作 MISO、又被面板當作背光，會互相搶用。部署設定使用 `spi0-2cs,no_miso` 與
`mipi-dbi-spi,spi0-0,write-only`。GPIO9 仍由既有的
`pan-tilt-gimbal-tft-backlight.service` 拉高；顯示服務依賴它先完成，因此不會和 SPI MISO 或
面板驅動重複控制背光。
這會讓 SPI0 上的其他裝置也無法使用 GPIO9 做 MISO 回讀；目前螢幕是 SPI0 唯一裝置，
IMU 則走獨立 I²C1，不受影響。若未來新增需要回讀的 SPI0 裝置，必須重新分配背光腳位。

Device Tree 將 `gimbal-st7789` 設為第一個相容名稱，因此核心會載入
`/lib/firmware/gimbal-st7789.bin`；韌體檔名必須和該名稱完全一致。第二個相容名稱
`panel-mipi-dbi-spi` 才是綁定核心通用面板驅動的名稱。

這是專用狀態螢幕，Linux framebuffer console 不應同時把 `tty1` 文字寫到 TFT；只加
`vt.global_cursor_default=0` 只會隱藏游標，不會停掉主控台文字。當 `/proc/fb` 只有 `fb0`
時，只有在 ST7789 是唯一註冊的 framebuffer（`/proc/fb` 僅有 `fb0`）時，核心參數 `fbcon=map:1` 才可讓 framebuffer console 不接管 `fb0`。設定需備份並安全修改
`cmdline.txt`，並確認目前 framebuffer `vtconsole` 已解除綁定、唯一可寫開啟 `fb0` 的程序是
TFT renderer。正式遷移與一般 TFT 發布會備份並原子寫入此參數，不會自動重開機。下次重開機後
才確認 `/proc/cmdline` 含有該參數、`con2fbmap 1` 不再指向 `fb0` 且 framebuffer `vtconsole`
仍未綁定；在此之前只能標記「目前運行已驗證／下次開機待驗證」，不能只靠游標消失當作完成。

面板型號、240×320 解析度與四線 SPI 依照螢幕 PCB 標示，不依照賣場圖片。初始化
採 ST7789 通用命令序列；若日後換面板或出現顏色順序／方向不同，應調整初始化或
面板旋轉設定，不要手摸 BL、短接 GPIO 或把 MISO 當資料線。

## 從舊 P900 螢幕服務遷移

`deploy/installers/migrate-legacy-tft.sh` 是一次性的舊服務遷移器，不是一般畫面更新工具。
正式執行應透過 `deploy/release-gimbal.sh` 的 `plan` → `verify --preflight` → `apply`
→ `verify` 流程，讓來源 commit、五個部署檔及產生的面板初始化韌體都被固定與核對；
直接呼叫底層遷移器只用於受控維護／除錯，不代表完成正式發布。

遷移前會確認 Lyra、Pi 4B、舊顯示與背光服務、核心目前實際綁定的 SPI 面板、開機設定、
TFT API／IMU 服務及 GPIO17 狀態，並再次於目標鎖內核對可變條件。`dtoverlay -l` 只列出
執行期動態載入的 overlay；Pi 開機時載入的面板要以 SPI 裝置的 device-tree `uevent`
與實際 driver 核對，不能因為 overlay 清單為空就誤判面板不存在。

這次遷移只停用舊 TFT 顯示／背光服務，設定新版開機 overlay、韌體、顯示與背光服務；
因面板由開機 device tree 建立，遷移不會嘗試即時卸載／重載 SPI 面板，避免裝置消失、
核心仍持有舊面板或重複建立 `panel@0`。新版 renderer 使用目前已綁定的 240×320 framebuffer；
執行期的 panel compatible 可能仍顯示舊 `p900-st7789`，直到下一次授權重開機。此時能驗證
的是正在執行的畫面服務與下次開機設定已準備好，不能宣稱新 overlay 已在本次開機生效。
遷移不重啟 API、IMU、風扇或 CAN 控制核心，不改 GPIO17、不送馬達命令，也不重開機。
GPIO17 無論原本為 HIGH 或 LOW 都會原樣保留；TFT 更新不要求馬達上電。
切換失敗時會嘗試恢復舊服務與開機設定，不觸碰執行期面板；並且只在
確認回復完成時輸出 `TFT_MIGRATION_ROLLED_BACK`；否則明確輸出
`TFT_MIGRATION_RECOVERY_INCOMPLETE`，不能把它當作成功。

成功發布也有明確的人工回復入口：
`bash deploy/release-gimbal.sh rollback --receipt <發布收據.json>`。它只接受本次成功發布
的收據，並重新確認 Lyra 上的檔案雜湊、服務、目前面板 driver、GPIO17 與備份後，依序停止新版
renderer／背光、還原舊 `config.txt` 和 `cmdline.txt`，再啟動舊 renderer。回復不會在線上
改動 device tree；目前綁定的 ST7789 面板保持不變。只有舊 renderer 寫出新的有效畫面、舊開機設定正確、新服務已停用，且 GPIO17
未變，才會把遠端與本機收據標為已回復。若回復中途失敗，程序會嘗試復原至新版螢幕；
不確定時會明確回報，保留兩版檔案和備份，不重開 Pi。成功回復後重跑命令可核對既有
回復結果並完成本機收據同步，不會重做切換。

成功收據會保存檔案雜湊、服務 PID、GPIO17 前後狀態、韌體／開機 overlay、framebuffer 擷取
路徑與雜湊、原始及更新後的開機設定雜湊，並標示 `runtime_verified=true`。framebuffer PPM 可證明核心 framebuffer
中已有畫面像素，但不等於光學量測；實體亮屏仍須由現場照片／目視確認。開機設定
切換後尚未重開機時只算「目前運行已驗證／開機持久性待驗證」，不得宣稱冷開機也已驗證。
舊程式、unit、overlay 與原開機設定保存在 `/var/backups/pan-tilt-gimbal-tft-migrations/`，
供明確回復程序使用。

## 驗證方式

1. `uv run pytest -q tests/display/test_tft_display.py` 驗證初始化韌體格式、ST7789 基本命令、
   文字畫面與 RGB565／XRGB 像素轉換。
2. 部署後確認 SPI 面板綁到 `panel-mipi-dbi`，核心沒有 firmware／probe 錯誤，
   背光由面板驅動控制，並找到屬於 `spi0.0` 的 240×320 framebuffer。
3. Pi 開機設定只在下一次開機讀取。部署不會自動重開 Pi；重開前須先安排好
   GPIO17 馬達電源會由既有開機安全服務關閉這件事。

## 即時狀態畫面

`pan-tilt-gimbal-tft-display.service` 是常駐顯示服務，約每 100ms 合成一次控制區、最多
每 100ms 更新姿態區、每秒重畫系統歷史區。它只讀取現有服務與 Pi 主機指標，只寫入
與 `spi0.0` 綁定的 240×320 framebuffer；不開 CAN、不直接讀 I²C，也不操作 GPIO。
資料來源、姿態算法、刷新節奏與畫面鏡像界線見 [`display-pipeline.md`](./display-pipeline.md)。
畫面資料分別讀取：

- 馬達電源、CAN 傳輸、兩軸多圈 encoder 角度、單圈絕對 encoder 值與圈數，以及
  驅動器回報的 hold/free：從既有 gimbal API 讀取。角度是馬達 encoder 座標，不保證
  等於鏡頭實際朝向；畫面 G17 是 GPIO17 輸出狀態，不是馬達端實際電壓或保持力矩量測。
- Pi 主機板散熱：從獨立 fan API 讀取自動／全速／關閉模式及 PWM 輸出百分比；
  Pi CPU 溫度按 thermal zone 的 `type` 名稱尋找，不假設編號固定為 `thermal_zone0`。
  畫面顯示的是輸出設定，不代表量到風扇轉速或實際氣流；此功能不控制馬達。`FAN ERR`
  表示 PWM 輸出無法讀回，`FAN AUTO !100%` 表示 CPU 溫度感測失效、控制器要求全速保護。
- IMU：只讀取唯一 I²C observer 寫出的 `/run/pan-tilt-gimbal-imu-observer/status.json`，不會
  再開啟 I²C。observer 建立靜止參考前，要求 Pan、Tilt 都在線、近乎靜止且沒有
  速度租約。
- Pi CPU 使用率以 `/proc/stat` 前後差值計算；溫度、RAM、load average 和 uptime
  取自 Pi 本機。load average 是系統平均負載，與 CPU 使用百分比分開呈現。

畫面姿態是相對靜止參考的 Roll／Pitch，不是絕對航向或完整底座運動估計。陀螺儀追蹤
短期變化，加速度計在重力大小與時間品質合格時修正長期漂移。只有提供經實機驗證的
Pan 方向設定後，才會扣除 Pan 旋轉分量；預設不假定方向，Pan 正在移動但補償未驗證時
明確降級。Pan 靜止時不需要方向補償。LSM6DS3 沒有磁力計，且加速度計無法單靠自身
分辨重力與線性加速度，因此劇烈加速期間姿態可信度會降低。

gimbal 快照超過 2.5 秒、IMU 狀態或樣本超過 2.5 秒、fan 狀態超過 3 秒時，對應值
會顯示為不可用，不沿用舊數字。Pi 健康 API 超過 10 秒不會顯示為目前健康狀態。
IMU 新鮮度用同次原子狀態檔中的 monotonic 時戳計算，不依賴可能校時跳動的系統時鐘。
每次渲染結果另以原子方式寫到 `/run/pan-tilt-gimbal-tft-display/status.json`，供 systemd、
部署程序與測試確認來源新鮮度及實際更新次數。

狀態檔的 `runtime_release` 會回報程序啟動時讀到的 `release_id`、實際載入入口檔
`artifact_sha256`、服務啟動時間 `process_started_at`，以及若有設定時的
`expected_artifact_sha256`。systemd 可用 `GIMBAL_RELEASE_ID` 與
`GIMBAL_RELEASE_ARTIFACT_SHA256` 固定並驗證版本；雜湊不符時顯示服務拒絕啟動，不能只看
磁碟上的版本標籤就宣稱執行中版本正確。

`tools/gimbal_tft_display.py capture --device-hint spi0.0 --output <檔案.ppm>` 以唯讀方式
擷取該 SPI framebuffer。為取得完整單一畫格，遷移器會先等 renderer 正常停止，再讀取
framebuffer，最後重新啟動 renderer 並確認它繼續更新。PPM 仍只代表 framebuffer 內容，
不是對 LCD 實際發光狀態的光學量測。

一般更新使用正式發布 CLI：先執行 `bash deploy/release-gimbal.sh plan --base <目前已部署的基準提交>`，
再依序保存並執行 `verify --preflight`、`apply`、`verify`；若需復原，使用成功發布收據執行
`rollback --receipt <收據檔>`。此發布只更新 TFT renderer，確認新的 240×320 畫面持續產生後才算完成；
只重啟 `pan-tilt-gimbal-tft-display.service`，不改 overlay、不重開機，也不重啟馬達、IMU、風扇或網頁服務。

renderer 產生 RGB 畫布後，會將同一份畫布寫入 framebuffer 並原子更新為
`/run/pan-tilt-gimbal-tft-display/frame.png`，在 `status.json` 登記序號、時間、來源與 SHA-256。
網站顯示的是顯示程式輸出預覽，不是 LCD 光學回讀或 SPI 完成回報；它不增加 SD 卡寫入，
也不由網頁自行重畫或開啟第二個硬體讀取者。這符合目前唯寫的 `panel-mipi-dbi-spi` 模組；
LCD 像素不能透過 GPIO9/MISO 回讀。Lyra 面板以 `GET /api/display/frame` 讀取通過雜湊與
新鮮度檢查的畫格；`rendered_at` 表示畫面生成時間，`heartbeat_at` 是閱讀用時間，renderer 存活則用同機的單調時鐘 `heartbeat_monotonic_ns` 判斷，避免系統校時造成假離線。
畫面變更時最多每 100ms 發布一次（約 10Hz），靜止時每秒只刷新心跳中繼資料，
不重複壓縮 PNG。此預覽代表 renderer 的 UI 輸出，不保證實體 LCD 已正確發光。
若顯示服務停止更新，服務端拒絕提供過期畫格，面板保留最後一張並標示中斷。網頁服務
不開啟 `/dev/fb0`，也不取得 TFT 裝置權限。
