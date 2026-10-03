# 雲台機構資產

- `assets/pan-tilt-step/`：Pan/Tilt 底座、軸承、齒輪、固定件與組裝 STEP。
- `herringbone_gear_generator/`：獨立 uv 專案，產生參數化直齒／人字齒輪對與緊固件 STEP。
- `local-work/`：從原混合 repo 原樣保留的本機 STEP／STL 設計迭代；不進 Git。

這些檔案是機械模型，不代表已驗證馬達扭力、限位、間隙、負載或控制器安全。產生器驗證：

```sh
cd cad/herringbone_gear_generator
uv run pytest -q
```
