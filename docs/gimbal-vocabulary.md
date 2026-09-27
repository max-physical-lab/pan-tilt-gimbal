# 專案名詞與量測語意

## 名詞

| 名詞 | 本專案中的精確意思 | 不應混稱為 |
| --- | --- | --- |
| Nikon COOLPIX P900 | Nikon 的相機機身；協定與韌體研究在 sibling repo `../nikon-p900-re` | Pi Camera Module、雲台 |
| Pi Camera Module | 接在 Raspberry Pi CSI 接口的相機模組；本專案只提供即時畫面，不錄影 | Nikon P900、雲台 |
| Pan-tilt gimbal（雲台） | 承載相機或其他負載、可水平與垂直轉動的機構 | 相機本身 |
| Pan / Motor 1 | 水平旋轉軸；目前機構減速比為馬達轉 6 圈、平台轉 1 圈 | Tilt / Motor 2 |
| Tilt / Motor 2 | 垂直旋轉軸；不可未經量測就沿用 Pan 的減速比、方向或軟限位 | Pan / Motor 1 |
| 平台角度 `θ` | 雲台機構輸出端角度，單位度；振盪幅度 `A` 以此為準 | 馬達軸角度、Encoder 原始計數 |
| `ω` | 角度參考波形的角頻率，單位 rad/s；週期 `T=2π/ω` | Hz、馬達 RPM |
| 速度命令更新率 | Pi 本地控制迴圈嘗試寫入 SERVO42D 速度命令的頻率 | IMU 取樣率、瀏覽器刷新率、馬達內部 FOC 頻率 |
| 實際更新率 | 由單調時鐘量得的成功 CAN 寫入間隔計算出的頻率 | 設定／要求的更新率 |
| IMU 陀螺儀 | LSM6DS3 三軸角速度，單位度／秒；需以靜止基線及 Pan 軸投影分析 | 無漂移的絕對角度、Encoder |
| Encoder | SERVO42D 回報的馬達側計數／角度；需依各軸減速比換算平台端 | IMU 輸出 |

## 控制與量測

正弦實驗的目標軌跡為平台位置 `θ_ref(t)=A sin(ωt)`。程式對其微分後送速度命令
`v_ref(t)=dθ_ref/dt`，而不是把正弦角度直接當成速度；馬達側速度另按該軸的減速比換算。

實驗中的 50、100、200、500 Hz 是「控制端要求更新速度命令的頻率」。每次要求、成功
CAN 寫入與逾期狀況分開記錄。IMU 約 52 Hz 的取樣率不會因控制迴圈設成 500 Hz 而提高；
SERVO42D 內部速度／FOC 迴路也不是這些頻率。

既有速度控制使用 SERVO42D `0xF6` 命令。本實驗以同一命令介面追蹤正弦速度，不代表
使用 PID，也不把「命令成功送出」誤認為「平台已達目標」。

## 專案邊界

- 本 repo `pan-tilt-gimbal` 維護 Pi 上的兩軸馬達控制、Encoder／IMU 觀測、操作面板、
  Pi Camera Module 即時串流與雲台機構 CAD。
- Nikon P900 機身的 USB/PTP、Wi-Fi 與韌體研究只在 sibling repo `../nikon-p900-re`；
  本專案不控制 P900，也不依賴該 repo 的 runtime。
- Web 儲存鍵中的 `gimbal-re` 是沿用的瀏覽器本機歷史資料命名空間，為保留既有健康曲線
  而刻意相容；它不是目前 repository 名稱或硬體名稱。
