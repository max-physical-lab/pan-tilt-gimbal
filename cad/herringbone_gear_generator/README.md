# Herringbone Gear Generator

獨立的參數化 CAD 工具：輸入兩個齒輪的節圓中心距與輸入:輸出比例，可輸出正確相位的直齒輪或人字齒輪 STEP。預設仍是人字齒輪，以保留既有命令行行為。

### 直齒輪對

直齒輪使用橫向模數 `m = 2 × center_distance / (z1 + z2)`，兩齒輪的齒數依輸入:輸出比例決定。工具使用 `py_gearworks.SpurGear` 建模，並在輸出前檢查節圓中心距、solid 有效性與齒面交集。

例如，37 mm 中心距、12:36 齒數比（1:3），若需要較粗的齒，可採用 12 齒小齒輪與 30° 壓力角，齒寬和軸孔沿用預設值（10 mm、5/8 mm）：

```bash
uv run herringbone-gear \
  --gear-type spur \
  --center-distance 37 \
  --ratio 12:36 \
  --input-teeth 12 \
  --pressure-angle 30 \
  --output-dir ../local-work/spur-37mm-12-36
```

此組齒數會導出 `m = 1.541666667 mm`；30° 壓力角可降低 12 齒小齒輪的根切風險。輸出包含 `spur_gear_pair.step`、兩個單件 STEP、`spur_gear_pair.json` 與候選索引。

## 這次修正的核心

螺旋／人字齒輪同時有法向模數與橫向模數：

```text
m_t = 2 × center_distance / (z1 + z2)
m_n = m_t × cos(helix_angle)
```

中心距必須由橫向節圓直徑決定；`py_gearworks` 接收的是法向模數，會再轉成橫向模數。若把 `m_t` 誤當成 `m_n`，實際節圓會變大，齒輪會互相穿透。

外啮合還需要齒相位：輸出齒輪相對輸入齒輪偏移半個輸出齒距，即 `π / z2`。工具會在輸出 STEP 前用 OCC 計算兩個 solid 的交集，若穿透量超過 0.01 mm³ 就拒絕輸出。

## 生成 28:168

```bash
cd /Users/chenliangyu/project/max-physical-lab/pan-tilt-gimbal/cad/herringbone_gear_generator
uv sync --python 3.13
uv run herringbone-gear \
  --center-distance 97.25 \
  --ratio 1:6 \
  --input-teeth 28 \
  --output-dir output/selected-28-to-168
```

本組參數：

```text
齒數                 28 : 168
橫向模數 m_t          0.992346939 mm
法向模數 m_n          0.859397658 mm
節圓直徑              27.785714 / 166.714286 mm
輸出齒輪相位偏移      1.071428571°
中心距                97.25 mm
```

輸出目錄內有：

- `herringbone_gear_pair.step`：兩個已正確定位、正確相位的 solid。
- `input_gear.step`、`output_gear.step`：單獨零件。
- `herringbone_gear_pair.json`：模數公式、相位、交集檢查與所有參數。
- `candidates.json`：外層索引。

## 多組模數

未指定 `--input-teeth` 時，預設從 12–200 齒範圍挑 5 組，按橫向模數由小到大輸出；使用 `--all-candidates` 可全部輸出。

其他未指定製造參數的預設值：總齒寬 10 mm、螺旋角 30°、壓力角 20°、輸入孔 5 mm、輸出孔 8 mm，都可由 CLI 覆寫。

## 測試

```bash
uv run pytest
```

## 公制螺絲、螺帽與熱熔銅螺母

這部分是 `bd_warehouse==0.3.0` 的薄封裝，不重寫螺紋、螺絲頭、螺帽或滾花幾何。工具只負責：

- 將 `M2` 這類輸入轉成套件使用的 `M2-0.4` 公制粗牙表示法。
- 從 `bd_warehouse` 已附帶的製造商型錄挑選熱熔銅螺母。
- 將套件已有的公制螺絲頭與螺帽類別輸出成 STEP。
- 將實際選到的型錄、標準、套件版本、實體檢查寫入同名 JSON。

熱熔銅螺母的外徑與高度沒有單一通用 ISO/DIN 本體尺寸；因此不能把任意外徑／高度冒充標準件。輸入若不對應已安裝的製造商型錄，工具會拒絕生成。`--manufacturer` 可指定型錄來源；省略時只有唯一匹配才會接受。

列出 M2 的所有已知熱熔件：

```bash
uv run metric-fastener list heatset --size M2
```

生成附圖相同尺寸範圍的型錄件（M2、外徑 3.2 mm、高 4 mm）：

```bash
uv run metric-fastener heatset \
  --size M2 \
  --outer-diameter 3.2 \
  --height 4 \
  --manufacturer AE-SamZhihui \
  --output output/fasteners/M2_heatset_D3.2_H4.step
```

預設輸出包含實際螺紋；若只要較輕量的簡化模型，加上 `--simple`。

### 100 mm button-head socket set

`tools/generate_mini_button_socket_set.py` 是一個保留來源註記的 CAD 工具，
產生 M1.6、M2.5、M3 三種 100 mm button-head socket screw 的分離 STEP
組合。M1.6/M2.5 明確標成 supplier extension，不宣稱是 ISO 7380-1
正式尺寸；M3 使用 `bd_warehouse` 型錄資料。輸出仍寫入被忽略的 `output/`：

```bash
uv run python tools/generate_mini_button_socket_set.py
```

若只需要裝配外形、不需要建模螺紋，可使用簡化模式；它會輸出
`M1.6_M2.5_M3_button_socket_L100_simple.step`，每支只保留圓頭、內六角與光桿：

```bash
uv run python tools/generate_mini_button_socket_set.py --simple
```

螺絲頭與螺帽也直接使用套件中的標準類別。可先查型錄：

```bash
uv run metric-fastener list screw --head socket --size M2
uv run metric-fastener list nut --kind hex --size M4
```

生成 ISO 4762 M2 socket head cap screw，以及 ISO 4032 M4 六角螺帽：

```bash
uv run metric-fastener screw \
  --head socket --standard iso4762 --size M2 --length 8 \
  --output output/fasteners/M2_socket_ISO4762_L8.step

uv run metric-fastener nut \
  --kind hex --standard iso4032 --size M4 \
  --output output/fasteners/M4_hex_ISO4032.step
```

目前可用的螺絲頭 alias 包含 `button`、`button-collar`、`cheese`、`countersunk`、`hex`、`hex-flange`、`low-profile`、`pan`、`pan-collar`、`raised-cheese`、`raised-countersunk`、`set`、`socket`；螺帽 alias 包含 `dome`、`hex`、`hex-flange`、`high`、`square`、`thin`、`unchamfered`。每個 alias 對應的 ISO/DIN/ASME 選項以 `list` 指令及套件型錄為準。

這層採用的標準邊界：ISO 261/262 負責公制螺紋系列與選定尺寸，ISO 4762 對應 socket head cap screw，ISO 4017 對應六角頭螺絲，ISO 4032 對應一般六角螺帽；實際 STEP 幾何則由 `bd_warehouse` 的對應資料表產生。熱熔件是製造商型錄件，不宣稱其外徑／高度是通用 ISO 尺寸。

## 黃銅 male/female 六角隔離柱／銅柱

`metric-fastener standoff` 產生圖片中這類「六角黃銅柱身 + 上方公牙螺柱 + 下方盲孔母牙」的 STEP。
工具沿用 `bd_warehouse.IsoThread` 建立公制粗牙；柱身尺寸使用製造商型錄資料，不把它宣稱成不存在的通用 ISO 本體尺寸。

目前內建 Harwin 官方型錄代表件：

| 料號 | 螺紋 | 柱身長 | 對邊 | 上公牙 | 型錄下母牙深度 |
|---|---:|---:|---:|---:|---:|
| `R20-3000802` | M2 | 8 mm | 4 mm | 4 mm | minimum 4 mm |
| `R25-3000502` | M2.5 | 5 mm | 5 mm | 5 mm | minimum 2.5 mm |
| `R30-3001002` | M3 | 10 mm | 5 mm | 6 mm | minimum 6 mm |
| `R40-3001002` | M4 | 10 mm | 7 mm | 8 mm | minimum 6.5 mm |

查詢型錄：

```bash
uv run metric-fastener list standoff
uv run metric-fastener list standoff --size M3
```

生成官方型錄件：

```bash
uv run metric-fastener standoff \
  --part R30-3001002 \
  --output output/standoffs/R30-3001002_M3_standoff.step
```

只生成快速外形（無螺紋細節，但保留公稱螺柱與內孔外形）：

```bash
uv run metric-fastener standoff \
  --part R30-3001002 \
  --simple \
  --output output/standoffs/R30-3001002_M3_standoff_simple.step
```

若型錄沒有 M1.6、M5 或你指定的柱身尺寸，可明確使用 custom 模式；這類輸出 metadata 會標成 `user_custom`：

```bash
uv run metric-fastener standoff \
  --size M1.6 \
  --body-length 6 \
  --body-flats 3 \
  --male-length 4 \
  --female-depth 3 \
  --output output/standoffs/M1.6_custom_standoff.step
```

官方尺寸來源：Harwin `R20-3000802`、`R25-3000502`、`R30-3001002`、`R40-3001002` 產品頁；型錄的 female thread 深度是 minimum，工具會把這個語義保留在 JSON metadata。
