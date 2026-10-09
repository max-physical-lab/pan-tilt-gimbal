# Pan-Tilt Gimbal agent guide

## 專案邊界

本 repo 維護 Raspberry Pi 兩軸雲台：SERVO42D/CAN、Encoder、LSM6DS3 IMU、Lyra 上供 tailnet 使用的網頁面板（Oscar 可本機預覽）、Pi 主機板風扇、TFT 狀態螢幕、可選的 Pi Camera Module 即時串流，以及 CAD。Camera Module 只做即時監看，不錄影；Nikon P900 機身的 USB/PTP、Wi-Fi 與韌體研究屬於 sibling repo `../nikon-p900-re`。

## 接手任務先做

1. `git status --short --branch` 與 `git status --short --ignored`：保留既有修改、未追蹤檔及忽略資料；不可用 `git clean`、reset 或 checkout 丟棄工作。
2. 讀 [`README.md`](README.md) 與 [`docs/README.md`](docs/README.md)，再按任務讀子系統文件。
3. 把「程式碼設計／測試通過」與「主機目前正在跑什麼」分開。若答案涉及實機，讀取當下狀態及程序版本；文件、service unit、磁碟上的程式都不是運行中版本的證明。
4. 修改前追到實際服務擁有者與發布路徑；不要因為新 unit 或新 API 已在 repo，就假設已安裝在 Lyra。

## 決策與操作授權

使用者已授權 agent 自行判斷並執行本專案有實際必要的操作，包括停止／啟動相關服務、重新開機、切換 GPIO17 馬達電源，以及下達馬達命令；不必為一般必要操作再次請示。授權是決策權，不是要求每次都動硬體：文件整理或可由唯讀檢查回答時不做無關實機操作。動馬達前先確認控制擁有者、可用的機械空間、方向／行程與停止讀回；電源或重開機前確認受影響服務及恢復方式。操作後讀回結果，清楚區分命令已送出、控制器已回應與實際機械／電氣效果。

GPIO17 是馬達電源閘，GPIO18（實體 Pin 12）是 Pi 主機板風扇（GPIO26 / Pin 37 是未裝配的 Nidec Q3 電源閘停放腳；腳位以 `deploy/config/fan-pins.json` 為準）；GPIO27（實體 Pin 13）接 IMU INT1，不可拿來當輸出。GPIO 狀態不是電壓、風扇轉速或馬達保持力矩的量測。CANable 使用設定中的固定 `/dev/serial/by-id/` 裝置，不用猜測 `/dev/ttyACM0`。直接開 CANable 的探測程式不得與當下 CAN owner 搶用序列埠。

## 來源、測試與發布

- `src/gimbalctl/` 按領域分子套件（`can/`、`encoder/`、`motion/`、`phase1/`、`hardware/` …）；`tools/` 頂層只放 systemd 直接啟動的服務入口，其協作者、發布工具、報表與診斷在 `control_runtime/`、`imu_observer/`、`phase1_api/`、`release/`、`reports/`、`diagnostics/`；`web/` 放面板；`deploy/` 以 `units/`、`installers/`、`host-scripts/`、`config/` 分類，入口是 `release-gimbal.sh`；`tests/` 子目錄鏡像上述領域。完整責任表在 [`docs/README.md`](docs/README.md)。移動或刪除檔案時，舊路徑須登記到 `tools/release/retired_paths.py`，否則舊 base 的發布計畫會以「Unmapped changed path」fail closed。
- Python 版本與依賴一律使用 `uv`（Python 3.13）；不用裸 `python`／`python3`。
- 任務完成不是「改好檔案」：完成實作和測試後，同一任務內發布受影響元件並做運行讀回，前提是有通過測試、範圍明確且支援的發布路徑。不要每存一次檔就部署。若發布入口拒絕該元件，補足安全、可回復的發布路徑；若仍有客觀阻礙，說明是「已測試但未部署」，不可稱作已完成。
- [`deploy/release-gimbal.sh`](deploy/release-gimbal.sh) 是發布清單入口；目前只接受它明確列為支援的元件。先讀 [`docs/gimbal-release.md`](docs/gimbal-release.md)，不可拿舊 deploy helper 繞過拒絕條件。核心/CAN owner 交接與一般網頁更新是不同風險等級，需按該文件選正確流程。
- TFT 顯示資料流、唯一 framebuffer writer、網頁輸出預覽與姿態可信度邊界，以 [`docs/display-pipeline.md`](docs/display-pipeline.md) 為交接正本；新顯示功能接在既有 renderer，不新增平行硬體讀取者。
- 實驗原始資料是不可覆寫證據。`experiments/` 與 `cad/local-work/` 是忽略的本機資料，不一定存在於新 clone/worktree；先確認本機資料再判斷缺件，保留原檔，不混入合成或推測資料。
- 除非使用者要求，不自行 commit、push、刪除或重排有意義的資料。變更專案名稱、GPIO/API 契約或狀態文案時，同步更新相關文件與測試。

## 驗證

```sh
uv sync --python 3.13
uv run pytest -q
uv run ruff check .
git diff --check
```

本機測試不代表 Pi 實機通過；回報時分開列出程式測試、發布收據、運行版本及硬體讀回。
