# Pan/Tilt 速度與姿態到位研究

## 目的

研究「給定 A、B 姿態後，雲台能以多快且平順的軌跡到位」，並把規劃值和硬體讀回分開記錄。單軸路徑仍使用既有七段 jerk-limited S 曲線；速度 cap、加速度、jerk 與安全角度範圍決定 A→B 的時間尺度。加速度／jerk 是限制條件，不以加速度平均化作為目標函數。

速度 cap 是要實際到達的目標。cap 30°/s 的正式 move 只有在規劃峰值到達 30°/s，且 Encoder 量到的峰值位於 29–31°/s 時才算通過；canary、名義設定值、0x32 RPM 粗粒度讀值或同組其他 move 的峰值不能代替正式 move 證據。低於目標但安全的結果要如實標成未達，不能當成功。

## 感測器與單位

- Pan 軸的 LSM6DS3 固定在 Pan 平台，跟隨 Pan 旋轉；它不會隨 Tilt 負載相對 Pan 的運動。因此 IMU 只可與 Pan 動作交叉比對，Tilt 一律用 Tilt Encoder／位置回讀，不用 Pan IMU 判定。
- 控制規劃與報告保留連續的 °/s 和 rad/s。SERVO42D 的 F5 欄位與 0x32 讀值仍是整數 motor RPM，代表它們有量化限制；運動期間另以 0x31 Encoder 位移除以時間計算平台端連續角速度。
- Encoder 位置經齒輪比換算仍是馬達回報位置，不是獨立的輸出平台真值。Pan IMU 與 Encoder 曾呈現不一致；沒有外部角度基準時不宣稱已校正 Pan 實際輸出角。

## 單組 cap screening

同一 session API 可選擇一軸、一個 cap、一條往返路徑、重複次數與更新率，不需要先跑完整梯階。screening 只負責研究，不新增面板控制；研究畫面和實驗操作 UI 不在本功能範圍。

```json
{
  "action": "start",
  "screening": {
    "axis": 1,
    "velocity_cap_dps": 30,
    "start_degrees": -58,
    "end_degrees": 58,
    "repetitions": 2,
    "update_rate_hz": 200,
    "minimum_plateau_seconds": 0.5,
    "f5_speed_command_scale": 0.966667
  }
}
```

啟動前會依該軸目前的加速度 A、jerk J 計算到達 cap 的最低單程距離：`D_min = v × (v/A + A/J)`（若沒有加速度平台則使用相應三角 jerk 曲線）。另外預留至少 0.5 秒 cap 平台，檢查 Pan ±60°研究範圍或 Tilt 的目前軟限位、馬達 Encoder 座標和煞停餘裕。行程不夠時在送出目標前拒絕此 cap，並要求用更長安全路徑或把該級記為目前限制下不可達。

Screening 僅允許 100、200、500 Hz。每個 session 先用 15°/s 到起點，再切換到選定 cap；每個往返 move 都停穩後保存獨立結果。運動期間由原有 monolithic CAN owner 序列化 F5 寫入及非阻塞 0x31／0x32 回讀，沒有第二個 CAN 擁有者。每個樣本保存 UTC、Pi monotonic、規劃位置與速度、Encoder 位置、差分角速度（°/s、rad/s）、規劃與實測速度差及 0x32 馬達 RPM。完成後用 Encoder 端點讀回確認位置。

`f5_speed_command_policy` 預設為 `nominal`，用 cap 換算後的名義整數 F5 速度欄位；`conservative` 保留歷史校正。需要測試不同整數 F5 欄位時可改用 `f5_speed_command_scale`，例如 Pan 30°/s 使用 `0.966667` 會把 F5 上限量化到 29 RPM。數值比例與 policy 不可同時指定，比例限定為 `(0, 1]`。所有方法都保留相同的 planner cap、Encoder cap±1°/s 驗收與即時超速停止；較低實際速度不得標成通過。所選比例、實際整數欄位和實測結果均寫入 session manifest／group 摘要。

每組完成且確認兩軸停穩後，先釋放位置參考，再讓兩顆馬達解除保持力矩並確認 ACK；下一組開始前重新擷取參考。完整 session 收尾也會解除保持力矩；若停穩、讀回或放鬆確認失敗，停止後續組別並保留控制擁有者，避免默默把不安全狀態交還一般命令。

## 判讀和研究順序

1. 先用 Pan、Tilt 各自 30°/s 的長往返確認新 Encoder 連續速度量測、 cap±1°/s、端點誤差及更新時序。
2. 同一路徑逐一比較 100、200、500 Hz；速度 cap 與加速度／jerk 固定。依 F5 寫入間隔、p95/p99、deadline miss、錯誤率和 Encoder 跟隨誤差決定通過級，不把目標 Hz 當成實際 Hz。
3. 若 30°/s 通過，再按可達距離逐軸往上。以 A=20°/s²、J=80°/s³ 為例，Pan ±60°路徑可測 30°/s，但 60°/s 至少需 195°，超出 Pan 120°範圍；Tilt 60°/s 同樣需至少 195°單程，120°/s 需至少 750°。不得用一個遠高於可達值的 cap 名稱包裝低速結果。
4. 單組 screening 通過後才執行固定 seed 的 10 組停穩往返、12 點不停 waypoint 與雙軸路徑；每個正式單點結果各自判定 cap 和到位精度。
5. 每組保存 session manifest、命令序列、Encoder／驅動器速度回讀、Pan IMU 資料、摘要和 SHA-256。取消或失敗的有效資料仍封存，不覆寫舊 session。

本研究遵守相機僅即時監看、不錄影的專案邊界。現有 IMU 約 52.8 Hz、沒有麥克風或馬達外殼溫度感測器，故資料可以分析位置、速度、慢速 Pan 角速度趨勢及命令時序，不能宣稱已量到高頻震動、噪音或馬達溫度改善。Pi CPU 溫度不得當成馬達溫度。
