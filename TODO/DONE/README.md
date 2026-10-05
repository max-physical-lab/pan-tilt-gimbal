# 已完成計畫

只有已完成原訂範圍、且有可核對結果的計畫才移入此處。完成紀錄保留原始計畫與限制，供後續工作追溯。

## 2026-10-03

- [00 — Git 工作樹與分支清理](00-worktree-and-branch-cleanup.md)：依計畫內清理紀錄完成主線整合與舊分支／工作樹處置。核對依據：清理計畫記載的命令、整合提交、驗證結果及無 remote 的限制；封存時 Git refs 僅有 `main`，沒有 tag 或 remote，當前列出的額外 worktree 是後續工作使用的 checkout。
- [01 — 歷史研究資料重置](01-research-data-reset.md)：刪除 39 個已終止的歷史研究 session（3,504 個檔案），保留研究方法、進度紀錄及部署收據；以刪除後路徑檢查和部署資料 SHA-256 樹快照確認範圍與保留資料。

## 2026-10-04

- [03 — 分頁式操作面板與控制模式](03-panel-layout-and-control-modes.md)：面板分頁、雙軸姿態 API 契約及相關前端／後端服務已發布並完成 Lyra runtime readback。部署收據與即時 API／頁面狀態列於計畫末尾；完成界線不包含實際運動品質研究。

## 2026-10-05

- [07 — Phase 1 舊研究動作流程退役](07-phase1-legacy-study-retirement.md)：speed-ladder 與 duration-study 硬體 runner 退役（舊路由回 `410 study_retired`），舊 session 保留唯讀 archive／報表；control-runtime（`79746c9`）與 IMU observer 已走正式 adapter 發布並讀回。完成界線不含 Phase 0／1 實機驗收。
