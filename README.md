# Pan-Tilt Gimbal

Raspberry Pi 雲台專案：兩軸 SERVO42D 控制、即時狀態、IMU 觀測、Pi 主機板與 Nidec 馬達散熱、TFT 狀態畫面，以及可選的 Raspberry Pi Camera Module 即時畫面。相機模組不錄影。

這不是 Nikon P900 機身控制專案。P900 的 USB/PTP、Wi-Fi 與韌體研究在 [`../nikon-p900-re`](../nikon-p900-re)。

## 系統一覽

下圖是 repo 所描述的軟體責任，不保證 Lyra 當下已安裝相同版本。實機狀態必須用新鮮讀回（`deploy/deploy.py status`）確認，不能從原始碼或文件推定。

```text
瀏覽器（tailnet）
    │
Tailscale Serve（HTTPS）
    │
Lyra / Raspberry Pi
    ├─ operator panel：127.0.0.1:8787 ──┬─ 控制程序的 HTTP API
    │                                    ├─ Pi fan API
    │                                    └─ camera service ── Pi Camera Module（裝有模組時）
    ├─ 控制程序（HTTP API，唯一的 CAN 擁有者）── CANable ── SERVO42D ID 1 / ID 2
    ├─ IMU observer ── I²C1 / LSM6DS3；感測器可選 52 Hz 輪詢或至 1.66 kHz 硬體 FIFO 取樣，下游一律收 52 Hz 降採樣樣本經 SSE 直送面板，健康摘要另每秒更新
    ├─ 共用熱管理 API ── GPIO18 / Pi 風扇；GPIO19、20、21 / 兩顆 Nidec（依 INA3221 馬達功率調速）
    └─ TFT renderer ── SPI / 本機狀態畫面
```

控制程序 `tools/gimbal_control_api.py` 持有 CAN 並直接提供 HTTP API；其他服務都不打開 CAN 序列埠。
`docs/display-pipeline.md`：TFT 資料來源、刷新、網頁輸出預覽與實機驗證界線。

`src/gimbalctl/` 放 CAN、GPIO、運動規劃和研究流程；`tools/` 放服務入口與其協作者、報表、診斷；`web/` 放面板；`deploy/` 放 systemd units 與發布工具；`docs/servo42d/` 放 SERVO42D 參考；`cad/` 放機構與齒輪產生器。

Phase 1 姿態到位研究流程見 [`docs/gimbal-motion-phase1-study.md`](docs/gimbal-motion-phase1-study.md)：固定路徑先比較更新率，再固定更新率縮短 `T_ref`。目前 repository 的 operator path API 已提供 `T_ref` 換算與更新率 request contract；這只代表程式實作，不代表已發布或實機驗證。本階段不分析聲音、IMU 或震動，研究流程不增加面板入口。

## Repo 導覽

| 路徑 | 用途 |
|---|---|
| [`AGENTS.md`](AGENTS.md) | 新 agent 的接手順序、操作授權、資料保留與完成標準 |
| [`docs/README.md`](docs/README.md) | 架構責任圖、子系統文件入口、實機狀態判讀方式 |
| `src/gimbalctl/` | 領域邏輯，依子套件分層：`can/`、`encoder/`、`motion/`、`phase1/`、`position_stream/`、`sweep/`、`hardware/`、`service/`、`panel/`、`display/`、`telemetry/` |
| `tools/` | systemd 直接啟動的服務入口（`gimbal_*.py`）與其子套件：`control_runtime/`、`imu_observer/`、`phase1_api/`（API 協作者）、`reports/`（離線報表）、`diagnostics/`（硬體診斷） |
| `web/` | Lyra tailnet 面板與 Oscar 本機預覽共用的頁面 |
| `deploy/` | `deploy.py` 發布工具；`units/`（systemd）、`host-scripts/`、`config/` |
| `tests/` | 硬體隔離的單元、協定、API 與發布工具測試；子目錄鏡像 `src/gimbalctl/` 與 `tools/` 的領域 |
| `docs/servo42d/` | SERVO42D 手冊索引與協定參考 |
| `docs/wiring/` | 接線圖（SVG／PNG） |
| `docs/history/` | 特定日期的歷史紀錄；數值與狀態不代表現況 |
| `cad/` | 雲台機構 STEP 資產與獨立的直齒／人字齒輪產生器 |
| `experiments/` | 本機保存的 Pi 實驗原始資料與衍生報表；目前被 Git 忽略，見下方資料保留說明 |

## 開發與驗證

需要時先建立 Python 3.13 環境，再執行：

```sh
uv sync --python 3.13
uv run pytest -q
uv run ruff check .
git diff --check
```

一般測試不連 Lyra、不開 CAN、不操作 GPIO／馬達，也不會產生實機測量。硬體結果必須附上原始讀值或實驗資料，並說清楚證據能證明什麼、不能證明什麼。

## 部署與完成標準

每個可獨立驗收的 runtime 節點，先測試、併入 `main`，再以 `uv run deploy/deploy.py push` 把該 commit 發布到 Lyra；工具會切換全部服務、逐一讀回運行的 commit 與健康，不成就放回原樣。一般中間提交不逐筆部署；文件或離線工具的節點標示部署不適用。測試通過不等於 Pi 已更新，沒發布就回報「已測試、未部署」。用法見 [`docs/gimbal-release.md`](docs/gimbal-release.md)。

## 本機資料保留

`experiments/`（Pi 原始證據／報表）及 `cad/local-work/`（STEP／STL 設計迭代）目前由 `.gitignore` 排除，且不一定會隨 clone 或新 worktree 出現。它們在本機存在時視為有價值資料；不要因為 Git status 看不到就忽略，也不要以重新生成的資料覆蓋原始證據。第三方 CAD 原始套件亦依 `.gitignore` 排除，未授權不得散布。
