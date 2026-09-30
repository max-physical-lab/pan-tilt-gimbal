# Pan-Tilt Gimbal

Raspberry Pi 上的兩軸雲台控制專案：Pan / Tilt 兩顆 SERVO42D、CAN 控制與 Encoder 回讀、LSM6DS3 IMU 觀測、網頁操作面板，以及 Raspberry Pi Camera Module 即時畫面。Pi Camera Module 只即時串流，不錄影。

這不是 Nikon P900 控制專案。Nikon COOLPIX P900 的 USB PTP、Wi-Fi MTP/IP 與韌體研究保留在 [`../nikon-p900-re`](../nikon-p900-re)。

## 系統邊界

```text
瀏覽器 ──Oscar 面板 / Tailscale──> Lyra API ──CANable──> SERVO42D ID 1 / ID 2
                                      ├──I²C──> LSM6DS3（唯讀觀測）
                                      └───────> Pi Camera Module 即時串流
```

- `src/gimbalctl/`：CAN、GPIO、風扇、運動參考與實驗核心；位置規劃支援每軸獨立限制與雙軸 waypoint 路徑，`motion_speed_ladder_runtime.py` 管理可復盤的研究 session。
- `tools/`：Pi API、IMU observer、面板代理、診斷與實驗報表；位置實驗可用 `gimbal_position_experiment_report.py` 重算，速度階梯 session 可用 `gimbal_motion_speed_ladder_fetch.py` 驗證後匯入本機忽略的研究資料夾。
- `web/`：控制面板；雲台操作與 camera-module 即時畫面同頁。
- `deploy/`：Pi systemd／部署工具與 Oscar 面板 launchd 範例。
- `docs/servo42d/`：SERVO42D 手冊摘錄；`docs/gimbal-*.md`：控制、觀測與實驗規格。
- `cad/`：Pan/Tilt 機構 STEP 資產與人字齒輪產生器；與 runtime 無依賴。

## 本機驗證

```sh
uv sync --python 3.13
uv run pytest -q
uv run ruff check .
```

這些檢查不連 Pi、不操作 GPIO／馬達，也不會執行實機實驗。完整矩陣仍須由明確授權的實機 run 產生，並以原始 IMU／Encoder／命令資料確認；報表工具本身不會產生測量值。

## 部署狀態

此 repo 是從既有 `p900-re` 分拆出的獨立工作樹；建立 repo、測試與名稱整理不等於已部署到 Lyra。Pi 服務與 Oscar 面板在完成獨立部署／回讀前仍視為舊版。遷移注意事項見 [`docs/repository-extraction.md`](docs/repository-extraction.md)。
