# 雲台順暢度與加速噪音的客觀量測方法論（四層分離）

日期：2026-10-09。範圍：Pan/Tilt SERVO42D 以 F5 串流驅動，現象為「加速段吵、等速段安靜」。
標記：**[V-repo]** 已由本 repo 檔案核實；**[V-web]** 已由網路來源核實（含「僅搜尋摘要、未讀全文」註記）；**[V-meas]** 本次對 `4bf60e14…/scratchpad/raw_*.json` 實測資料重算；**[REC]** 建議／推論，尚未實證。
同資料夾腳本（皆已自測，皆用 `uv run --with numpy --with scipy python …`，勿用裸 python）：
`audio_analyze.py`（噪音）、`drive_metrics.py`（驅動端位置域指標）、`ab_stats.py`（A/B 統計、排程、功效模擬）。

四層與各層「看得到／看不到」：

| 層 | 量什麼 | 主要儀器 | 解析上限 | 看不到 |
|---|---|---|---|---|
| L1 線上命令時序 | F5 實際寫出間隔 | pacer TX receipt（`write_started`） | µs 級（宿主時鐘） | 驅動器是否收到、怎麼反應 |
| L2 驅動響應 | 編碼器位置 vs 計畫 | 0x35 auto-return 5 ms（或 2 ms） | 奈奎斯特 100 Hz（5 ms）；位置量化 3.66 mdeg（Pan 平台端） | 負載端真實運動、聲音 |
| L3 負載端振動 | Pan 平台／Tilt 負載加速度與角速度 | LSM6DS3（現況 52 Hz）→ 升級 | 現況 26 Hz；升級後 ≥400 Hz | 聲學路徑 |
| L4 可聽噪音 | dB(A)、頻譜線、分段 | 手機／Mac 麥克風 | 20 Hz–8 kHz（內建麥克風） | 因果（需與 L1–L3 對時） |

---

## Q1. 可聽噪音：如何用手機／Mac 麥克風客觀錄製與分析（含 F5 影格率線與加減速對等速的 SPL 差）

### Takeaway
內建麥克風的絕對 dB(A) 誤差約 ±2 dB（iOS）且 Android 更差，但**固定位置、固定增益的 A/B 差值**可信；關鍵是背景需比訊號低 ≥10 dB、關閉 AGC／降噪、以煞車前後分段（加速／等速／減速）算 LAeq 與頻譜線。`audio_analyze.py` 已實作並通過合成訊號自測。

### Cited Findings
- NIOSH 評估 130+ 個 iOS 聲級計 App，僅 10 個符合篩選條件、4 個在 Type 1 儀器 ±2 dB 內；外接校準麥克風可改善到 ±1 dB，並去除內建麥克風的變異 — [CDC/NIOSH](https://www.cdc.gov/niosh/bulletin/2014/sound-app.html)；[Canadian Audiologist 摘要](https://canadianaudiologist.ca/feature-4/)
- 同一系列研究指出 iOS App 在功能與表現上優於 Android — [Canadian Audiologist](https://canadianaudiologist.ca/feature-4/)
- A 加權為 IEC 61672 的解析式：`R_A(f)=12194²f⁴/((f²+20.6²)√((f²+107.7²)(f²+737.9²))(f²+12194²))`，1 kHz 歸一化約 +2.0 dB — [Wikipedia A-weighting](https://en.wikipedia.org/wiki/A-weighting)；[python-acoustics iec_61672_1_2013.py](https://github.com/python-acoustics/python-acoustics/blob/master/acoustics/standards/iec_61672_1_2013.py)
- ISO 3744 背景噪音修正：訊號（含背景）與背景單獨量測差 ≥10 dB 幾乎不需修正；3–10 dB 需修正；<6 dB 該標準判定無效；K1 約 0.46 dB（差 10 dB）、1.26 dB（差 6 dB）。（僅搜尋摘要，未讀全文）— [ISO 3744:2010 樣本](https://cdn.standards.iteh.ai/samples/52055/dc2f473b243a423683f769c42dbba984/ISO-3744-2010.pdf)；[Svantek 背景噪音](https://svantek.com/academy/background-noise/)
- Android `UNPROCESSED` 音源規範：除固定增益外不得有 AGC／高通／回音消除；100 Hz–7 kHz 須 ±10 dB 平坦、1 kHz@90 dB SPL THD <1% — [Android CDD 5.11](https://android.googlesource.com/platform/compatibility/cdd/+/refs/tags/android-wear-p-preview-2/5_multimedia/5_11_unprocessed-audio.md)；但有使用者回報部分機型並未真正未處理、訊號偏低，而 `VOICE_RECOGNITION` 被 CDD 要求關閉 OEM AGC — [audiotool 討論串](https://groups.google.com/g/audiotool-discussion-group/c/oJfrnBWwK2w)
- iPhone「語音備忘錄」預設壓縮，可在設定→語音備忘錄→音訊品質切到「無損」（ALAC） — [wccftech](https://wccftech.com/how-to-record-voice-memos-in-lossless-audio-quality-on-iphone-and-ipad/)
- Sensor Logger App 可選無損音訊、並用 NTP 對時使時戳達毫秒級（相對 UTC） — [Sensor Logger Help](https://www.tszheichoi.com/sensorloggerhelp)
- SERVO42D 迴路：力矩環 20 kHz、速度環／位置環 10 kHz；馬達步距 1.8° — [02-specs-and-modes.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/02-specs-and-modes.md)；[12-errors-recovery.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/servo42d/12-errors-recovery.md)  **[V-repo]**
- Pi 散熱風扇有 API：`POST /api/nidec-fan/mode`（auto/full/stop）與手動 `duty` — [pi-board-cooling.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/pi-board-cooling.md) **[V-repo]**
- `audio_analyze.py --selftest`（合成訊號：背景＋加速／等速／減速三段已知雜訊與 100/200/500 Hz 純音，44.1 k 立體 int32 另測）**[V-meas]**：
  - 校準偏移（94 dB@1 kHz）預期 123.03 / 實得 123.03；A 加權曲線 100/1k/4k/8k Hz 與 IEC 表差 ≤0.05 dB
  - 動作起訖偵測誤差 0 ms（合成為陡峭階躍；真實漸進起動誤差會更大，見 Gaps）
  - LAeq 三段誤差：accel −0.05、cruise −0.01、decel −0.13 dB；線位準誤差 ≤0.31 dB（100/200/500 Hz）；無線處的 prominence 全 <2 dB（−0.8…+0.7）；accel−cruise 差 13.91 vs 真值 13.96 dB。全數 PASS
  - 首次自測曾發現邊界滲漏：envelope 窗中心化使起點提早 10 ms，使安靜的等速段多吃 10 ms 加速噪音而高估 0.7 dB；已修正（邊緣回推 win/2＋每段兩端 `--guard-s` 預設 10 ms 裁切）
  - 極端案例（等速段與背景同位準、前後各一個 0.2 s 爆發，44.1 kHz 立體 int32）：中間靜默不影響首末偵測（起訖 2.0／3.7 s 正確），等速段正確標記 margin 0.0 dB、「<3 dB：無法量測」

### Inferences
**[REC] 錄音 setup（固定不變量，每次 session 先記錄）**
- 麥克風距離 0.5 m、與雲台負載同高、軸向固定；用治具／膠帶在桌面標位；麥克風架與雲台底座**不得共用同一張桌面剛性路徑**（墊泡棉），雲台以同一方式固定在同一重塊上（結構傳聲會隨安裝改變 dB(A)，A/B 之間絕不改安裝）。
- 本機器特有噪音源（容易被忽略的 blind spot）：Pi 散熱風扇（Nidec，auto 模式隨溫度變速）會改變背景並製造寬頻噪音。聲學 session 內以 `POST /api/nidec-fan/mode stop`（溫度允許時）或固定 `duty` 鎖死，並記錄；背景錄音與運動錄音必須同風扇狀態。另關閉電腦風扇負載（Mac 勿同時編譯）、冷氣、冰箱。
- 錄 48 kHz／24-bit（或 float）WAV：Mac 用 QuickTime 以外的直通工具（`sox -d`、`ffmpeg -f avfoundation`、Audacity），**關閉**「語音隔離／寬頻譜」等麥克風模式；iPhone 用語音備忘錄「無損」或 Sensor Logger 無損；Android 選 `UNPROCESSED`／`VOICE_RECOGNITION` 並以下列線性度預檢確認沒有 AGC。
- **預檢（每台錄音裝置一次）**：(1) 線性度——揚聲器以固定音調播放 3 階音量（相差 6 dB），錄音位準差應為 6±0.5 dB，否則有 AGC／限幅；(2) 底噪——蓋住麥克風／空房間錄 30 s，記 LAeq 作該裝置底噪；(3) 若有 94 dB／1 kHz 校準器（約數百元級）錄 10 s 用 `--cal-wav` 得絕對 dB(A)；沒有則只報 dBFS(A) 並只做相對比較。
- 每段 session 開頭錄 ≥3 s 純背景、結尾 ≥3 s；每條 path 前後各留 ≥0.5 s 靜止；連續錄一整個 session，不要每條 path 重啟錄音（避免啟動瞬態與增益重估）。
- 不依賴 Mac–Pi 時鐘對時：用 `--auto-onset`（A 加權 10 ms envelope，高於基線 6 dB 持續 ≥30 ms）抓每條 path 起點，再用規劃器時間軸（T_ref 與段落）定相對時間 `--phases accel=0:0.12,cruise=0.12:0.40,decel=0.40:0.52`。另一次性驗證：API 受理時間到偵測起點的差，σ 應 <20 ms。

**[REC] 分析方法（`audio_analyze.py` 已實作）**
- 級別：整段 A 加權（頻域零相位解析曲線，無雙線性畸變）→ 各階段 LAeq、LAmax(125 ms)；倍頻帶 63–8 kHz 的 A 加權級；背景用錄音前後段，margin <6 dB 直接警告「不可靠」，3–10 dB 給能量扣除值、<3 dB 判無法量測。
- 頻譜線：Welch（Hann，nperseg≈0.2 s 取 2 的冪）；100/200/500 Hz 及 1…N 次諧波（`--harmonics`），線功率＝±max(3 Hz, 2.5 bin) 內功率減兩側平坦帶均值，報 A 加權線級與「高於局部底噪的 prominence dB」。短階段（0.1–0.3 s）頻率解析 5–10 Hz，足以分辨 100/200/500 Hz。
- **區分「命令時序線」與「馬達階次線」（重要 [REC]）**：F5 影格率線（100/200/500 Hz 及諧波）頻率與馬達速度無關，在頻譜圖上是**水平線**；轉子階次線（200 step/rev ⇒ 馬達軸 rpm/60×{100,200}…，由 1.8° 推得，**未實證**）隨速度掃頻，加速段呈**斜脊**，等速時固定。用 `--shaft-rpm 300 --orders 1,6,100,200` 在等速段驗證階次位置；加速段吵而等速安靜若是掃頻斜脊→機電/電流紋波；若是水平線隨影格率變→命令時序（可用 100↔200↔500 Hz 更新率 A/B 立證）。`--png` 輸出含階段邊界與線頻的頻譜圖（需 `--with matplotlib`）。
- 效應門檻：人耳對 <1 dB 差不敏感，≥3 dB 為明確可感（一般聲學常識，未在本次研究查證來源）。建議把 **ΔLAeq(accel−cruise)** 與 **ΔLAeq(B−A，同階段)** 作為主指標，≥2 dB 且 bootstrap CI 不含 0 才算有效；機器級驗收目標待取得基線後再定（目前 repo 無任何噪音量測，見 Gaps）。

### Gaps
- 沒有任何本機噪音基線數據；dB(A) 驗收絕對值暫無法定。
- 真實漸進起動下 `--auto-onset` 的起點偏差尚未以實錄驗證（自測僅合成階躍）；建議首批實錄後以人工標註比對。
- Mac 內建麥克風是否對 `sox`/`ffmpeg` 直通做任何降噪、其 100 Hz 以下低頻滾降未查證到權威來源——以預檢（線性度＋底噪＋掃頻）自行確認；100 Hz 線在手機／筆電麥克風上可能被滾降，位準不可信，僅看 prominence 與 A/B 趨勢。
- SERVO42D 的 PWM 載波／電流環噪音頻率官方未明示（力矩環 20 kHz 屬推測載波）；階次公式依 1.8° 步距推算，未對該馬達實測。
- 並未查到房間聲學處理（低頻駐波）對 100–500 Hz 線影響的來源；近場 0.5 m 與 ISO 3744 的量測面幾何不同，故此協議是「比較測量」而非聲功率測量。

---

## Q2. 負載端振動：LSM6DS3（Pan）、手機 IMU（Tilt）、相機、外加高速 IMU 各能解析什麼

### Takeaway
現行 LSM6DS3 設定（52 Hz ODR、±245 dps、±2 g、輪詢）看不到 10–40 Hz 漣波且會混疊，並且對 Pan 路徑（約 400°/s 規劃峰值）會滿量程飽和；最便宜的升級是同一顆 LSM6DS3 改用 FIFO＋833 Hz～1.66 kHz ODR＋±1000 dps，無需新硬體。要量 Tilt 負載需另一顆跟隨 Tilt 的感測器（外加 ADXL355／ICM-42688 或手機）。

### Cited Findings
- 現況設定：`CTRL1_XL=0x30`（52 Hz、±2 g）、`CTRL2_G=0x30`（52 Hz、±245 dps）、`CTRL3_C=0x44`；host 以 `1/(2×ODR)` ≈9.6 ms 輪詢狀態暫存器 — [tools/gimbal_imu_observer.py:72-80](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/tools/gimbal_imu_observer.py) **[V-repo]**
- 換算：陀螺儀 0.00875 dps/LSB、加速度 0.061 mg/LSB、`IMU_ODR_HZ=52` — [src/gimbalctl/imu.py:15-19](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/imu.py) **[V-repo]**；16-bit×0.00875 ⇒ 滿量程約 ±286 dps（算術）
- LSM6DS3 固定在 Pan 平台、不隨 Tilt 負載運動；INT1(GPIO27) 未接入取樣；52 Hz 無法辨認 >26 Hz — [gimbal-motion-control-design.md §IMU](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-motion-control-design.md) **[V-repo]**
- 低速調查時實測 IMU 約 42 Hz，主要頻率 16.7 Hz 已近取樣上限 — [gimbal-low-speed-jitter-investigation.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-low-speed-jitter-investigation.md) **[V-repo]**
- LSM6DS3 資料表（DocID026899 Rev 7）：ODR 13 Hz…6.66 kHz；加速度類比抗混疊頻寬——ODR 104–13 Hz 為 50 Hz、208 Hz→100 Hz、416→200 Hz、833–1.66 kHz→400 Hz（高效能模式）；加速度噪音密度 90 µg/√Hz（±2 g、104 Hz）、陀螺儀 7 mdps/√Hz；陀螺儀滿量程 ±125/245/500/1000/2000 dps；I²C 快速模式 400 kHz；FIFO 至 8 kB — [LSM6DS3 datasheet（Seeed 轉載）](https://files.seeedstudio.com/wiki/Grove-6-Axis_AccelerometerAndGyroscope/res/LSM6DS3TR.pdf)
- ADXL355：噪音密度 25 µg/√Hz（±2 g）、靈敏度 256,000 LSB/g（±2 g）、ODR 至 4 kHz（LPF 角頻 ODR/4）、SPI 100 kHz–10 MHz、FIFO 96 筆、I²C 至 3.4 MHz — [ADXL354/355 datasheet](https://strawberry-linux.com/pub/ADXL354_355.pdf)；官方頁 [Analog Devices](https://www.analog.com/media/en/technical-documentation/data-sheets/adxl354_adxl355.pdf)
- ICM-42688-P：陀螺儀噪音 2.8 mdps/√Hz、加速度 70 µg/√Hz、ODR 至 32 kHz、24 MHz SPI、2 kB FIFO、I²C/I3C（搜尋摘要；TDK 資料表 403 無法讀全文）— [TDK 資料表](https://product.tdk.com/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/ds-000347-icm-42688-p-v1.6.pdf)
- 手機：CoreMotion `CMMotionManager` 最高 100 Hz；`CMBatchedSensorManager` 800 Hz 加速度／200 Hz device motion，僅 Apple Watch Series 8／Ultra，批次每秒一次 — [WWDC23 What's new in Core Motion](https://developer.apple.com/videos/play/wwdc2023/10179/)
- Android 12+ 每個感測器預設上限 200 Hz，超過需 `HIGH_SAMPLING_RATE_SENSORS`（一般權限，免使用者同意）；部分廠商不遵守上限 — [Expo Sensors 文件](https://docs.expo.dev/versions/latest/sdk/sensors/)
- Sensor Logger：iOS/Android 可調取樣但「實際取樣率取決於 OS 與硬體，無直接控制」，須檢視輸出自行確認；CSV 時間欄為 Unix epoch 奈秒 — [Sensor Logger Help](https://www.tszheichoi.com/sensorloggerhelp)
- Pi + ADXL355/ADXL345 SPI 驅動與以 DATA_RDY 腳取樣之現成實作：[PiADXL355](https://github.com/kamerozdmr/PiADXL355)、[adxl345spi（至 3200 Hz）](https://github.com/nagimov/adxl345spi)
- 相機為 IMX708 Wide（Pi Camera Module 3 廣角）live stream — [camera-stream.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/camera-stream.md) **[V-repo]**
- 本次實測：prodcheck 類 Pan 40° 路徑，由 F5 指令位置微分得規劃峰值速度約 396–405 dps（`peak_dps`）— `drive_metrics.py` 對 `raw_NOPOLL2.json` **[V-meas]**；即超過 ±245 dps 設定與 ±286 dps 位元上限

### Inferences
**[REC] 各選項能／不能解析**

| 方案 | 取樣 | 能看 | 不能看／風險 |
|---|---|---|---|
| 現行 LSM6DS3 | 52 Hz（有效 ~42 Hz）、±245 dps | 慢速追蹤、<15 Hz 週期性 | >26 Hz 全不可見；類比 AA 頻寬 50 Hz 但奈奎斯特僅 26 Hz⇒26–50 Hz 能量**混疊**進 0–26 Hz（由資料表 Table 48 推得）；輪詢時戳抖動 ±9.6 ms≈½ 取樣週期；路徑中 Pan 角速度 >286 dps 飽和 |
| LSM6DS3 重設定（FIFO、833 Hz、BW_XL 200–400 Hz、gyro ±1000 dps） | 833 Hz→可靠至 ~300 Hz；1.66 kHz 更保險 | Pan 平台 10–300 Hz 振動、可畫真譜；與 L2 的 40 Hz 內帶直接比 | 仍在 Pan 平台；I²C 400 kHz 下 833 Hz×12 B 約占匯流排 <35%（估算）但需 FIFO 批讀以免時戳抖動；噪音地板 ≈90 µg/√Hz×√40 Hz=0.57 mg RMS（40 Hz 帶，算術） |
| 手機貼 Tilt 負載 | iOS 100 Hz／Android ≤200 Hz | Tilt 負載 <40–90 Hz 的角速度與加速度，用 Sensor Logger 匯 CSV | 手機重量改變負載動態（先稱重比較）；取樣率非保證、需檢查輸出；內部濾波未知；含 Pan 旋轉耦合 |
| 外加 ADXL355（SPI→Pi 或 MCU） | 1–4 kHz | 低噪（0.16 mg RMS@40 Hz 帶）、可看 ≥500 Hz 結構共振、貼負載 | 需 SPI 排線（≤30 cm、≤2 MHz 較穩）與時序；Pi 輪詢仍有時戳抖動，建議用 DATA_RDY＋FIFO；只有三軸加速度，無陀螺儀 |
| 外加 ICM-42688-P | 到 32 kHz，實務 1–8 kHz | 加速度＋陀螺儀同步、低噪（陀螺 2.8 mdps/√Hz⇒18 mdps@40 Hz 帶） | 需自備驅動；成本與接線最高 |
| 相機抖動（IMX708 看固定靶） | 影格率（30/60/120 fps；規格值未在本次查證）⇒ 奈奎斯特 15/30/60 Hz | 對準誤差的**最終用戶可見效果**（像素→角度），與 IMU 不同源，可獨立交叉驗證 | rolling shutter 造成畫面內剪切；曝光模糊；高於 ½ fps 的抖動混疊；需靶標與光照固定 |

- **跨裝置對時（零接線）[REC]**：Pan 旋轉同時被 Pan 板上 IMU 與 Tilt 負載上的感測器看到，用兩者的 Pan 軸角速度互相關求偏移，毋須共用時鐘；起始動作加一次「敲擊」或 Pan 小階躍當對時標記。
- **建議順序**：(1) 先把現有 LSM6DS3 改 FIFO＋833 Hz＋±1000 dps（需動 IMU observer，屬 repo 修改，另案）；(2) 手機貼 Tilt 負載取得 Tilt 側可見性；(3) 若 10–40 Hz 殘差與結構共振仍難分，再加 ADXL355 貼負載。低成本檢驗：同條路徑的 L2 位置域 HP 殘差與 L3 Pan 軸加速度 RMS 的**秩相關**（20–30 條 path）：高相關⇒驅動端即負載端問題。
- L3 目前**不設絕對驗收**，只用 A/B 差值與「負載/驅動端傳遞比」(L3 band RMS ÷ L2 hp8)；待有基線再定。

### Gaps
- LSM6DS3 在 52 Hz ODR 下陀螺儀的實際頻寬（LPF1 設定）未在本次讀取資料表對應表；混疊程度需實測（以已知 30–45 Hz 正弦激勵 Pan 台驗證）。
- IMX708 各模式實際幀率、手機在 ~100 Hz 下的真實取樣抖動、手機質量對本機負載的影響皆未量測。
- ICM-42688-P 全文資料表無法讀取（403），數值僅來自搜尋摘要。
- 雲台負載是否有已知機構共振（頻率）未知——是外加高速 IMU 才能回答的問題。

---

## Q3. 驅動端噪音穩健指標：位置域誤差、10–40 Hz 漣波、jerk、近停頓與已知陷阱

### Takeaway
以「編碼器位置對齊指令位置後的殘差」在位置域取高頻（≥8 Hz）RMS（`hp8_rms`）為主指標，優於速度微分與 jerk（量化噪音在 jerk 被放大到超過路徑本身）。已在 96 條實測路徑上驗證與既有 `ripple_10_40_pct` 秩相關 0.88，且 F5 寫出大間隙（≥10 ms）的路徑中位數殘差高約 50%。0x35 時基需逐路徑做閘門（Tilt 約 25% 路徑時基可疑）。

### Cited Findings
- `prodcheck.py` 現行指標：0x35 auto-return（`AR_MS` 預設 5 ms）以**索引線性時基** `dt=AR_MS` 對位置差分得速度；10–40 Hz 帶 RMS 除以路徑峰值速度（≤5 Hz 平滑後）為 `ripple_10_40_pct`；近停頓＝|v|<0.25×平滑速度且 |平滑速度|>0.3×峰值；F5 間隔取自 trace 的 `write_started_monotonic_seconds`；`on_grid_pct` 為 |gap−period|≤0.25 ms 比例 — [prodcheck.py](/private/tmp/claude-501/-Users-chenliangyu-project-pan-tilt-gimbal/4bf60e14-be66-4aa3-8f5e-e11340499e09/scratchpad/prodcheck.py) **[V-repo/scratch]**
- 0x35 靜止 auto-return 梯度：5 ms 設定→200.49/201.01 Hz（Pan/Tilt），間隔 P95 6.9 ms、max 17.9 ms；2 ms→501/503 Hz，P95 5.4 ms、max 21.7 ms；1 ms→1003 Hz，相鄰中位數 0.20 ms 但 P95 4.95 ms、max 18.6 ms（突發）；時間戳為宿主 monotonic，非硬體時戳 — [auto-return-period-ladder-20261004.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/experiments/research/auto-return-period-ladder-20261004.md) **[V-repo]**
- `sequence` 為軟體接收序號，缺號不等於 CAN 遺失；且 0x35 回覆無交易序號 — [phase1_study_encoder_metrics.py](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/phase1_study_encoder_metrics.py)；[gimbal-can.md §Encoder](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-can.md) **[V-repo]**
- 0x35 於 F5 動態負載下的實際收樣率與 CAN 頻寬「尚未驗證」；0x35 不受 0x92 影響，與 0x31 無已知偏移，故只可用於相鄰計數斜率，不計位置誤差或判停穩 — [gimbal-can.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-can.md) **[V-repo]**
- F5 前饋設計：acc=0、前置取 max(2 週期, 30 ms)；未規律的幀間隔造成驅動器掉速；以 API 實際間隔（p90 3.4 ms、max 8.9 ms）重播，10 ms 前置 10–40 Hz 頓挫 2.9%、20 ms 前置 0.27%；pacer 子程序在 FIFO 下 2 ms deadline 最大延遲 19 µs — [gimbal-motion-control-design.md §F5](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-motion-control-design.md) **[V-repo]**
- Phase-1 時序門檻：實際平均頻率 ≥90% 目標、成功寫入間隔 p95 ≤1.5×週期、late 比例 ≤1%；Encoder 收樣率 ≥80% 目標、age p95 ≤2 週期、無 >3 週期連續缺口；動態最大跟隨誤差 ≤max(0.35°, 10% 最大偏移) — [gimbal-motion-phase1-study.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-motion-phase1-study.md) **[V-repo]**
- **[V-meas]**（`drive_metrics.py` 對 `raw_{POLL,NOPOLL,POLL2,NOPOLL2}.json`，Pan 40°／Tilt 180° T_ref 0.5 s 路徑，各 12 條×2 軸，宿主 2026-10-09 09:46–09:56；當時部署版本未記錄於檔案）：
  - 5 ms 時基：recv 時間跨度與 `(n−1)×5 ms` 的差，Pan 幾乎都 <6 ms（時基可用，flagged 僅 1/48），Tilt 為 −5…+32 ms，**12/48 條被標 `timebase_suspect`（>12.5 ms）**，而軟體序號全程連續——證實序號連續不能證明沒掉幀（Tilt 缺 2–6 個 5 ms 幀）
  - 單條路徑 `dt_max` 8–22 ms；5 ms 流的 bunch 比例（Pan，dt<1 ms）0–4%
  - 位置對齊：最小二乘 `編碼器 = g·cmd(t−lag)+o`，g=1.000–1.024，lag 在 −44…+3 ms（編碼器看似**領先**指令時戳 8–25 ms，符號與「驅動器跟隨指令」的預期相反；可能源自 `write_started`／pacer deadline／20 ms 規劃前置的時戳定義，**未證實**，絕對 lag 暫無物理意義），單 run 內 lag σ 3–11 ms ⇒ **指令時戳與 0x35 recv 時戳之間有未知偏移，須逐路徑估計，不可設零**
  - `hp8_rms`（Pan，占路徑跨度%）：POLL median 0.231 / p90 0.414；NOPOLL 0.166 / 0.306；POLL2 0.161 / 0.287；NOPOLL2 0.143 / 0.233；最佳無洞路徑底限約 49–58 mdeg；編碼器量化底限 1.06 mdeg（Pan）
  - 與舊 `ripple_10_40_pct` 秩相關 0.88（96 條，兩軸）；F5 `gap_max` 分組：≤4.5 ms（n=20）中位數 hp8 0.135%span／舊 2.04%；>10 ms（n=64）0.204%／3.79%（跨 run 混合，Spearman(hp8, holes)=0.50、(hp8, gap_max)=0.44）
  - 近停頓：以 15 ms 平滑的有限差分定義，96 條全為 0；舊定義（5 ms 差分）只在 0–3.5% 路徑出現 1–4 個樣本，且未對齊→較可能是量化／時戳噪音
  - 原始 F5 間隔 `gap_max` ≥10 ms 的路徑占比：POLL 10/12、NOPOLL 9/12、POLL2 6/12、NOPOLL2 7/12（Pan 與 Tilt 同值，因 F5 同時寫兩軸）

### Inferences
**[REC] L1 線上時序指標（逐路徑）**：以 pacer TX receipt 的 `write_started` 算 gap 的 p50/p90/max、`on_grid%`、**holes＝gap ≥1.5×週期的數量**。建議路徑級通過：holes ≤1 且 gap_max ≤4 ms（500 Hz）；批次級採 Phase-1 的 p95≤1.5×週期、late≤1%。目前實測 gap_max ≥10 ms 占 50–83% 路徑，故 L1 是第一個要壓的變因（此數字與「約 1/4 路徑 20 ms 停頓」的描述不同，可能反映不同部署版本，須用同一版本重算）。

**[REC] L2 主指標與次指標（`drive_metrics.py`）**
1. `hp8_rms_mdeg`（殘差 ≥8 Hz RMS）與 `band10_40_rms_mdeg`，另報 % 路徑跨度。主要 A/B 指標；每條路徑一個值。
2. `track_rms_mdeg`、`align_lag_ms`、`gain`：追蹤誤差與時基健康（lag σ 大代表時戳不可信）。
3. `resid_jerk_rms`（殘差 8–60 Hz 的三階導 RMS，經頻域帶通微分）：僅作輔助。**原始位置三階差分的量化噪音底限：Pan 5 ms 為 3.8×10⁴ deg/s³（2 ms 為 5.9×10⁵）——已數值模擬核實，且高於 40° / 0.5 s 最小 jerk 路徑自身峰值 1.9×10⁴ deg/s³**；故不要對原始計數直接做 jerk，只做帶限殘差 jerk，並同時報底限。
4. `stall_frac`：以 15 ms 平滑有限差分，避免頻域微分對非週期斜坡產生 Gibbs 振鈴（開發時實測：FFT 微分使 14–20% 假停頓，改用有限差分後為 0）。
5. 時基閘門：`|span_err| > 2.5×dt` 的路徑標 `timebase_suspect`，預設**排除並報告排除率**（Tilt 現約 25%，須先解決或降低 Tilt 為 10 ms 流再比較）；不要改用 recv 時基硬算（突發到達會造成頻譜污染）。進階可用「recv 差四捨五入為週期整數倍」重建遺失幀位置後內插到均勻網格（尚未驗證）。
6. 用 2 ms 或 5 ms：2 ms 流突發更嚴重（P95 5.4 ms 對週期 2 ms；max 21.7 ms）且量化 jerk 底限 15 倍，**位置域分析下 5 ms（奈奎斯特 100 Hz）已足以涵蓋 10–40 Hz**；除非要看 >100 Hz 否則用 5 ms。
7. 路徑長度與頻率解析：現行窗只有約 120 樣本（0.6 s，解析 1.7 Hz），≥8 Hz 殘差樣本少；若要頻譜判讀，增加路徑長度（T_ref 1–2 s）或連續往返串接。

### Gaps
- 當時 raw 資料對應的部署版本／pacer 是否啟用未記錄，故 gap_max 比例不能代表目前版本。
- 指令時戳與 0x35 接收時戳間的固定偏移來源（pacer deadline、規劃前置、USB 延遲）未拆解；若要把 lag 當作延遲指標，需以 pacer receipt 與 CAN 分析儀交叉。
- 2 ms auto-return 在動態負載下「8–14 ms 間隔後突發」的完整分布（使用者報告）在 repo 靜止資料中對應 max 17–22 ms；動態資料未見封存。
- 缺獨立的馬達軸量測，位置域殘差到底是驅動器內部抖動還是編碼器回報誤差，現有資料不能區分（低速調查文件已同樣指出）。

---

## Q4. 統計設計：每條件幾條路徑、交錯、非參數檢定、效應門檻、漂移控制

### Takeaway
單位是「路徑」而非編碼器樣本；用隨機化 AB/BA 區塊交錯、報告 median/p90/max 與離群率、以 Hodges–Lehmann 位移＋bootstrap CI＋Mann–Whitney（或配對 Wilcoxon）判定。以本機實測分布做功效模擬：偵測整體 −20% 需每條件約 20 條（功效 0.88），−40% 約 10–15 條；**離群率（尾部）比較需 >40 條**，故尾部改用連續的 L1 指標（holes）評估。每條路徑只要數秒，所以 30 條／條件很便宜。

### Cited Findings
- Wilcoxon 符號秩檢定用於配對（相依）樣本，Mann–Whitney 用於獨立樣本；Hodges–Lehmann 為成對差之中位數，對離群與重複值穩健，其 CI 為建議搭配之效應量 — [Geyer 5102 notes](https://www.stat.umn.edu/geyer/s06/5102/notes/rank.pdf)；[CAMIS 非參數點估計](https://psiaims.github.io/CAMIS/R/nparestimate.html)
- SciPy 提供 `scipy.stats.bootstrap` 求統計量雙邊 bootstrap CI — [SciPy bootstrap](https://docs.scipy.org/doc/scipy/reference/generated/scipy.stats.bootstrap.html)
- Sine-sweep 規格已採用「固定種子隨機排列」以降低溫度／負載／時序偏誤，且 2 次重複僅屬探索性、不宣稱顯著 — [gimbal-sine-sweep-protocol.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-sine-sweep-protocol.md) **[V-repo]**
- Phase-1 流程：每組移動結束後 settle、釋放並讀回 `enabled=false`，下一組重新 enable 並擷取新 reference — [gimbal-motion-phase1-study.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-motion-phase1-study.md) **[V-repo]**
- **[V-meas]** 母體（Pan，10-08/10-09 的 NOPOLL2/POLL2/diag/paced20 之 `ripple_10_40_pct`，n=46）：median 2.20、p75 2.66、p90 4.30、max 8.17、>4% 占 13%；Tilt n=46：median 2.25、p75 4.25、p90 4.88、>4% 占 28%；偶／奇路徑（往／返；另含 POLL/NOPOLL 共 5 個 run，n=30/30）中位數差不顯著（Pan 2.49 vs 2.54，p=0.80；Tilt 2.21 vs 3.38，p=0.58）
- **[V-meas]** `ab_stats.py power`（以該經驗分布重抽樣，α=0.05 雙尾，各 1500 次）功效（Mann–Whitney；Fisher 為離群率檢定）：

| 情境 | n=6 | 10 | 15 | 20 | 30 | 40 |
|---|---|---|---|---|---|---|
| Pan 整體分布 −20% (MWU) | 0.34 | 0.57 | 0.75 | 0.88 | 0.97 | 0.99 |
| Pan 整體 −40% (MWU) | 0.62 | 0.85 | 0.97 | 0.99 | 1.00 | 1.00 |
| Pan 離群率 13%→3% (Fisher) | 0.00 | 0.01 | 0.02 | 0.08 | 0.09 | 0.19 |
| Tilt 整體 −20% (MWU) | 0.12 | 0.22 | 0.33 | 0.43 | 0.61 | 0.74 |
| Tilt 整體 −40% (MWU) | 0.31 | 0.56 | 0.76 | 0.87 | 0.97 | 0.99 |
| Tilt 離群率 28%→3% (Fisher) | 0.01 | 0.10 | 0.29 | 0.52 | 0.66 | 0.87 |

### Inferences
**[REC] 設計**
- **單位**：一條路徑＝一個資料點（每路徑每指標一個值；其樣本不獨立，不可把 120 個編碼器樣本當 n）。
- **數量**：預設每條件 **30 條**（探索期 ≥15）。Tilt 分布更重尾（28% >4%），同效應需更多路徑：Tilt −20% 要 ≥40–60 條。路徑 1.6 s＋0.3 s 間隔＋停穩，60 條≈3–4 分鐘，成本低，直接加量。
- **離群率不當主要檢定**（1/4 路徑被 20 ms 停頓命中⇒需要上百條才能偵測離群率減半）。尾部用：(a) L1 `holes`／`gap_max` 每條路徑連續值，(b) L2 p90 與 max，(c) 以路徑為單位報告超門檻比例＋Clopper–Pearson CI，不做顯著性宣稱。
- **交錯**：隨機化 AB/BA 區塊（`ab_stats.py schedule --conds A,B --blocks 15 --seed N`）；每區塊內順序隨機；種子與排程存檔。往／返方向交替屬已知混淆（本資料不顯著，但仍把方向當區塊或分方向分析）。三條件以上用 Latin-square 區塊。
- **檢定**：區塊配對（同區塊 A、B 兩路徑）→ 配對 Wilcoxon＋配對 HL；否則 Mann–Whitney。報告 median、p90、max、離群數、HL 位移及 95% bootstrap CI、相對變化 %、Cliff's delta。不做 t 檢定／不取平均。
- **效應門檻**：L2 `hp8`：HL 位移的 95% CI 全在 0 以下**且**中位數改善 ≥10% 才算「變順」；非劣性（換更簡單方案）以 +10% 為界。L4：ΔLAeq ≥2 dB 且 CI 不含 0。L1：p95、holes 的 CI 不含 0 即可（連續指標、變異小）。多指標用「主指標＋守門指標」（主＝hp8 與 LAeq(accel)，守門＝停穩、追蹤 RMS、L1），避免多重比較膨脹；探索性次要指標標示為探索。
- **漂移與狀態**：(1) 驅動器 enable 時會自行移動（任務簡報的觀察，本次未重驗）⇒enable 後等 5 s 再抓 reference（Phase-1 規格另要求每組結束 settle→解除→重 enable）；(2) 每 session 開頭丟棄 8–10 條暖機路徑；(3) 兩條件共用同一次 enable 週期內的區塊，不要「先跑完 A 再跑 B」；(4) 記錄每條路徑 Pi 溫度、供電電壓、風扇狀態、環境溫度、軟體版本（A/B 之間不得升版）；(5) 溫度單調漂移用區塊內差值抵消；若 A/B 的中位數隨區塊序號有單調趨勢（Spearman |ρ|>0.5）則該 session 作廢重跑；(6) 每個 session 的 A/B 次序多次重複（≥2 個 session、不同日）以估計 session 間變異，結論須跨 session 一致。
- **預先登錄**：實驗前寫下主指標、n、種子、剔除規則（`timebase_suspect`、被標記的寫入錯誤）；剔除率一併報告，不可事後挑路徑。

### Gaps
- 功效模擬以單日經驗分布（跨 run 變異會讓真實 n 需求更高），且假設路徑獨立；未模擬區塊內時間相關與溫度漂移。
- Tilt 的 28% 尾部是否為 0x35 時基問題（假性）還是真實驅動器漣波，尚未分辨（見 Q3 Tilt 時基可疑 25%）。
- 未建立「session 間變異」基線；需至少兩個不同日的重複 session 才能量化。

---

## Q5. 既有工具盤點：可重用與缺口

### Takeaway
repo 已有嚴謹的歸檔、完整性（SHA-256）、Phase-1 時序／回讀驗收與 sine 矩陣規格，但**完全沒有麥克風量測、高頻振動量測、位置域殘差與 A/B 統計**；L1/L2 的原始資料與雜湊歸檔可直接重用，音訊與 L3 需新增並以 session ID 對齊。

### Cited Findings
- `gimbal-sine-sweep-protocol.md`：Pan 固定頻率正弦矩陣（A∈{5,15,30}°、ω∈{0.5,1,2,4} rad/s、更新率 50/100/200/500 Hz，96 run 隨機排列）；軟體限位、停止門檻、`commands.jsonl`／`imu.jsonl`／`encoder.jsonl`／`summary.json`／`SHA256SUMS` 證據包；結果語意：「要求 500 Hz≠實際 500 Hz」、「IMU 訊號變小不單獨證明更順」；IMU 約 52 Hz 對 0.5–4 rad/s 基波足夠但看不到 Nyquist 以上機構振動 — [gimbal-sine-sweep-protocol.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-sine-sweep-protocol.md) **[V-repo]**
- `gimbal-low-speed-jitter-investigation.md`：`SR_vFOC`→`SR_CLOSE` 在 5 RPM 固定速度下 Encoder 速度波動由 22.8% 降至 5.4%／2.6%，IMU RMS 5.3→1.9/1.7°/s；同時指出獨立馬達軸量測尚缺 — [gimbal-low-speed-jitter-investigation.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-low-speed-jitter-investigation.md) **[V-repo]**
- `gimbal-motion-phase1-study.md`＋`src/gimbalctl/phase1_study_*`（encoder_metrics／rate_qualification／archive／sealing 等 28 個模組，另有 2 個 phase1_candidate_*）：rate 資格（100/200/500 Hz）與 `T_ref` 搜尋、append-only 歸檔、SHA256 封存、輸出純函式的間隔／序號缺口／計數斜率／poll 往返延遲 — [phase1_study_encoder_metrics.py](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/src/gimbalctl/phase1_study_encoder_metrics.py)；[phase1 研究規程](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-motion-phase1-study.md) **[V-repo]**
- `tools/gimbal_position_experiment_report.py`：驗證 manifest 後輸出報告，其 `evidence_limits` 明文「此來源不含麥克風或高頻振動量測」，且「position trace 為 Pi 規劃的 F5 setpoint，非編碼器運動樣本」 — [gimbal_position_experiment_report.py](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/tools/gimbal_position_experiment_report.py) **[V-repo]**
- 既有 ad-hoc 量測 `prodcheck.py`：走 operator path API（`POST /api/motion/position/path`，`t_ref_seconds`、`update_rate_hz`），抓 F5 trace 與 `encoder-trace`（`raw_encoder_0x35_telemetry`）並寫出 `raw_*.json` — [prodcheck.py](/private/tmp/claude-501/-Users-chenliangyu-project-pan-tilt-gimbal/4bf60e14-be66-4aa3-8f5e-e11340499e09/scratchpad/prodcheck.py) **[V-repo/scratch]**
- 0x35 輪詢預算：輪詢寫入最多占 tick 週期 10%、auto-return 與輪詢互斥（ACK 啟用後才計 auto_return）— [gimbal-can.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-can.md) **[V-repo]**

### Inferences
**[REC] 重用／新增對照**
- 直接重用：operator path API＋trace 抓取（`prodcheck.py` 的 `call/fetch`）、`phase1_study_encoder_metrics.axis_report` 的序號缺口與間隔統計（可作 L2 時基閘門的第二來源）、SHA-256 歸檔慣例（音訊 WAV 與 raw JSON 一併列入 `SHA256SUMS`）。
- 新增：(1) `drive_metrics.py`（位置域殘差，本資料夾）；(2) `audio_analyze.py`；(3) `ab_stats.py`；(4) 一個把「path_id／開始時間／條件／風扇狀態／溫度」寫成 `session.jsonl` 的小腳本，讓音訊分析用 `--start/--phases` 精確切段；(5) IMU 高速取樣（Q2）。
- 建議把 `hp8_rms` 納入後續 Phase-1 的 motion acceptance 作為「漣波」守門指標，而非只看終點與追蹤誤差（Phase-1 現無平滑度指標）。
- 避免重造語義：F5 影格率線的「實際率」一律用 TX receipt，不用設定值（沿用 sine 規格的結果語意）。

### Gaps
- 未檢視 `phase1_study_*` 其餘 27 個模組（rate_qualification 等）的實作細節，只讀了 encoder_metrics 與規程文件；`tools/gimbal_sweep_report.py`、`phase1_encoder_archive_report.py` 存在但未讀。
- 無任何既有 A/B 統計檢定程式，包括配對與 bootstrap。

---

## Q6. 整合協議：一次 session 怎麼跑、各層門檻與判定

### Takeaway
一次 session ＝ 同步錄 L4 音訊＋L3 IMU＋L2 0x35＋L1 F5 trace，以隨機 AB/BA 區塊交錯 30 條路徑／條件，路徑切成 accel／cruise／decel 三段；先過 L1 閘門再解讀 L2，再看 L4 與 L3；最終以「主指標 CI 不含 0 且改善 ≥ 門檻」宣告有效。以下門檻都是由本次實測基線導出的**建議值**，待首批 baseline session 後鎖定。

### Cited Findings
- 現有 sine 規格已明定「不執行歸零、停止要以速度與穩定 Encoder 確認、GPIO17 供電不由實驗改變」等安全前提；任何新實驗沿用 — [gimbal-sine-sweep-protocol.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-sine-sweep-protocol.md) **[V-repo]**
- 自動研究前需操作者監督的 torque-release canary；機構／線材淨空需新檢查 — [gimbal-motion-phase1-study.md](/Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/docs/gimbal-motion-phase1-study.md) **[V-repo]**
- 其餘事實見 Q1–Q5。

### Inferences
**[REC] 一次 session 的步驟**
0. 前置：硬體條件固定（Pi 風扇鎖定、供電、負載、安裝、版本）；`xstat`/Lyra 狀態讀取；canary（若動到 Phase-1 流程）；enable 後等 5 s。
1. 預檢（每新裝置／每日）：麥克風線性度＋底噪；IMU 靜止 30 s 底噪與偏壓；0x35 靜止 10 s 時基檢查（`dt` 分布）。
2. 錄音開始（Mac 連續錄）：3 s 背景。
3. 暖機 10 條（丟棄）。
4. 主體：`ab_stats.py schedule` 產生 15 區塊×(A,B) 隨機序；每條路徑用同一 path API，條件僅切換被測變因（更新率、前置、acc、驅動模式…）。每條路徑記錄 `session.jsonl`（path_id、條件、區塊、起訖 monotonic、風扇／溫度）。
5. 結尾：3 s 背景、IMU 靜止、`drive_metrics`／`audio_analyze` 批次跑，輸出 CSV，`ab_stats.py compare`。
6. 資料封存：WAV、IMU CSV、raw JSON、`session.jsonl`、腳本版本寫入 `SHA256SUMS`。

**[REC] 驗收門檻（建議，先以 NOPOLL2 基線為準）**

| 層 | 指標 | 單位 | 目前實測基線（Pan） | 建議通過門檻 | 備註 |
|---|---|---|---|---|---|
| L1 | F5 gap holes／路徑（≥1.5×週期） | 次 | median 2（POLL2/NOPOLL2）–5.5（POLL/NOPOLL） | ≤1（路徑級），≥90% 路徑達標 | 來自 TX receipt |
| L1 | gap_max | ms | ≥10 ms 占 50–83% 路徑 | ≤4 ms（500 Hz） | 版本未知，重測 |
| L1 | late 比例、p95 gap | — | 未算 | ≤1%、≤1.5×週期（沿用 Phase-1） | |
| L2 | hp8_rms | % 跨度 | median 0.143（NOPOLL2）–0.231；p90 0.23–0.41 | median ≤0.15%、p90 ≤0.30%、max ≤0.5% | 相當舊 ripple median ≈2.2%、p90 ≈4.3% |
| L2 | 追蹤 RMS／最大追蹤誤差 | mdeg／deg | track_rms 250–400 mdeg | ≤max(0.35°, 10% 偏移)（Phase-1 動態門檻） | |
| L2 | 時基閘門 | — | Pan 1/48、Tilt 12/48 可疑 | 排除率 ≤10%（超過先修 0x35 時基） | |
| L3 | Pan 軸加速度 band RMS（10–300 Hz，升級後） | mg | 無 | 以 A/B 差與傳遞比，暫無絕對值 | |
| L4 | ΔLAeq(accel−cruise) | dB | 無 | 目標 ≤6 dB（待基線） | 主觀噪音抱怨指標 |
| L4 | LAeq(accel) 的 B−A | dB | 無 | ≤−2 dB 且 CI<0 | 同裝置固定增益 |
| L4 | 100/200/500 Hz 線 prominence（accel） | dB | 無 | 較基線 −6 dB 或 <3 dB | 影格率線 |
| 全 | 背景 margin | dB | — | ≥10 dB（≥6 dB 勉強） | 沿用 ISO 3744 門檻 |

**[REC] 因果判讀矩陣（把四層串起來）**
- L1 有 holes 且 L2 殘差高且 L4 水平線隨更新率改變 → 命令時序造成；先壓 L1。
- L1 乾淨，L2 殘差仍高，L4 為隨速度掃頻的斜脊 → 驅動器電流／FOC 控制（嘗試 `SR_CLOSE` vs `SR_vFOC`、acc、微分、細分、電流）。
- L1、L2 均乾淨但 L4 吵、L3 高頻（>100 Hz）能量高 → 機構共振／齒輪／結構傳聲（改安裝、墊片、潤滑、負載配重）。
- L2 變順但 L4 無改善 → 噪音不在位置域（電流環／PWM／風扇／結構傳聲），只能靠 L3/L4 追查。

### Gaps
- 以上所有「建議通過門檻」尚無一個由真實聲學或負載端基線實證；首批 baseline session 後才能鎖定。
- 未驗證 Mac／手機錄音與雲台動作的時間對齊誤差的長期穩定性（單點 σ<20 ms 須現場確認）。
- 未涵蓋 Tilt 軸的完整協議（Tilt 時基問題與負載 IMU 缺口）；Tilt 的 L2 結論應暫列「待時基修正」。
