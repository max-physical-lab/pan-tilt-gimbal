# Pan-Tilt Gimbal project rules

- 對使用者以繁體中文、非專科主管可理解的方式溝通；結論必須分清「程式檢查」與「實機驗證」。
- Python 版本與依賴使用 `uv` 管理；不要直接呼叫 `python` 或 `python3`。
- 此專案負責 Pi 上的 Pan/Tilt 雲台、SERVO42D CAN、IMU、操作面板、Pi Camera Module 即時畫面、散熱與 TFT 支援。
- 「camera module」是 Raspberry Pi Camera Module；「相機」是 Nikon P900。P900 USB/PTP 逆向工程不屬於此 repo。
- Pi Camera Module 僅提供即時監看，不提供錄影、錄影保存、檔案下載或清理功能。
- 軟體測試不得連接實機。只有當前任務明確要求實機操作時，才可發馬達命令或改 GPIO；部署、GPIO 電源與馬達操作必須分別遵守當次授權。
- GPIO17 是馬達電源閘；任何自動恢復流程都不得切斷它。GPIO 狀態不是電壓量測。
- CANable 必須以固定 by-id 裝置路徑或明確設定識別；禁止退回泛用 `/dev/ttyACM0`。
- 實驗資料是不可覆寫證據：失敗與無效結果也要封存；報表不得把軟體生成圖冒充實機測量。
- `cad/local-work/` 是遷移保留的本機 Pan/Tilt STEP／STL 迭代檔；除非使用者明確要求，否則保留不刪。
- 專案分界／命名或 runtime contract 改動時，同步維護 README、部署文件、狀態／錯誤文案與測試。
- TFT 顯示資料流、唯一 framebuffer writer、網頁輸出預覽與姿態可信度邊界，以 `docs/display-pipeline.md` 為交接正本；新顯示功能應接在既有 renderer，不新增平行硬體讀取者。

## 驗證

```sh
uv sync --python 3.13
uv run pytest -q
uv run ruff check .
git diff --check
```
