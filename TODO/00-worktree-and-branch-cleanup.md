# Git 工作樹與分支清理

## 目的

在開始 Encoder、`T_ref`、面板和 Phase 1 開發前，確保同一 repo 沒有多個舊 worktree／過時 branch 互相混淆；所有尚有價值的差異必須先合併，或做可恢復封存後才移除工作目錄與分支。

## 原則

- 根專案 `main` 的既有修改視為有效工作，不用 `git clean`、`reset`、強制 checkout 或重建目錄來清除。
- 刪除 worktree 前檢查分支、HEAD、tracked/staged/unstaged/untracked、忽略資料、是否有正在跑的 Codex agent、以及該分支和 `main` 的實際 tree 差異。
- 「commit 在 main」與「兩個 tree 一樣」分開判斷；用 ancestry、提交內容和檔案差異核對，不能只看 branch 名稱或 `prunable` 標記。
- 功能性改動如符合當前 Phase 0–3 方向，先整理、測試並合併；speed-cap 階梯或已被 `T_ref` 取代的研究流程不因為有測試就自動保留為產品方向。
- 無法合併但可能有用的實作須先封存，附原分支 tip 和用途，再刪除活躍 worktree／branch 名稱。封存不是宣稱該功能已合併。
- 檢查是否有 Git remote／PR。沒有 remote 時不得宣稱已推送或 PR 已整合。

## 本輪清理紀錄（2026-10-03）

- 開始時共有 10 個 `codex/*` branches、6 個 Codex worktrees、3 個 stale/prunable temporary worktree 記錄，以及根 `main` 一組尚未提交的修改。
- 五個由 Codex 管理、當時已不需繼續工作的 worktrees 已封存：`phase1-time-compression`、`gimbal-phase1`（其 checkout 實際在 `codex/phase2-f5-rpm-headroom`）、`panel-removal-release`、`research-screening`、`tilt-speed-cap-fix`。其中未提交差異一併進入可復原 archived-worktree snapshot。
- 一個乾淨的 `tft-web-mirror` worktree 已從 active checkout 移除；其分支 tip 以 archive tag 保留。
- 三個空的 stale temporary worktree directories／gitdir records 已清除：`/private/tmp/gimbal-release-cli.rR3Onn/pan-tilt-gimbal`、`/private/tmp/pan-tilt-gimbal-verify.PP7Ugr`、`/private/var/folders/w_/pyp_frp52cq5pm_nydww7qx40000gn/T/gimbal-tft-release.1AQ72ZmBxk/repo`。
- 初次清理曾以 archive tags 暫存原 `codex/*` tips。依使用者後續要求，2026-10-03 已刪除所有這些 tags；目前 Git refs 只保留 `refs/heads/main`，沒有 remote-tracking refs 或其他 tags。
- Codex 管理的五個舊 worktree checkout 已移除；其五個 `refs/codex/snapshots/*` refs 也已刪除。Codex app 仍保留五筆 archived-worktree 附件 metadata，但沒有 checkout 或可恢復的 Git snapshot。Git worktree list 只含根專案。
- phase1 duration-study、Phase 1 research panel removal、stale IMU fix、F5 cap headroom 與 speed-ladder screening 中，已有合併到 main 的內容不重複 cherry-pick。未合併的 cap/screening 分支依使用者目前轉向 `T_ref` 視為舊研究支線，保留 archive refs 後移除 active refs。
- TFT web mirror / display release branch 有完整功能，但它是基於早期面板與研究 API tree 的大範圍重構，不能安全當作一個小修補直接合併到目前主線。本輪已保留 archive tag；未把未審核的整體 UI／release 替換冒充成已合併功能。若之後要採用，需以目前 Panel/T_ref API 為基線挑選並移植。
- Repo 未設定 Git remote，因此本輪只有本機 main 整合，沒有 push 或 PR。

## 清理結果

- 根 `main` 的未提交修改已拆為控制 API／面板、相機候選版本驗證、直齒輪產生器、專案文件／TODO 四組；程式功能直接提交在 `main`，分別使用 `feat(control): route position controls through core`、`fix(deploy): verify historical camera candidates`、`feat(cad): support spur gear pairs`。
- 兩個既有測試假設已對齊目前實作：F5 acceleration expectation 改讀 runtime 常數；duration-study 模擬提供 motion Encoder trace，避免空 trace 被錯判成可接受。HTTP 測試結束時補上 `server_close()`。
- 驗證：`uv run pytest -q` 為 705 passed；`uv run ruff check .` 通過；`git diff --check` 通過；三張 wiring SVG 通過 `xmllint`，對應 PNG 檔案格式與尺寸可讀。
- active worktree 只剩 `/Users/chenliangyu/project/pan-tilt-gimbal`，active branch 只剩 `main`。已刪除三個 prunable temporary checkout metadata 與空目錄；Codex 管理的舊 worktree 改存 archived-worktree，沒有遺失其未提交檔案。
- `experiments/` 與 `cad/local-work/` 的忽略資料均保留，沒有在本次清理中刪除。Git remote 未設定，因此沒有 push 或 PR。

## 延後移植／封存

- `research-screening` 與 `tilt-speed-cap-headroom` 的未合併差異只改舊速度 cap 階梯研究。因目前研究已改為 `T_ref` 時間尺度，不將其併入現行程式；其 branch/tag refs 已依使用者要求刪除。
- TFT web mirror / display release 是一組範圍較大的面板與發布改造，不屬於本輪 Phase 1 控制實驗必要依賴，因此未混入 `main`；對應 branch/tag refs 已刪除。
- 本次最終狀態不保留任何 archive tags、非 `main` branches、remote branches、Codex snapshot refs 或額外 Git worktrees。預先存在的 stash 與 Codex turn-diff checkpoints 未動，因它們不屬於 worktree/branch 且可能是 app 的當前操作狀態。
- Codex app 仍顯示 archived-worktree 附件 metadata；目前提供的工具沒有刪除 archived-worktree 附件 metadata 的操作。這些條目不對應磁碟 checkout，也沒有 Git snapshot refs。
