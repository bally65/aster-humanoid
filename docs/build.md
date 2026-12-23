# 從空白環境重建

[首頁](../README.md)　·　[製作順序](workflow.md)　·　[驗證結果](validation.md)

在專案根目錄執行下列命令。已用 Python 3.12、Node.js 24 和 macOS 測試。虛擬環境和套件需先安裝，開啟已打包的離線 HTML 不需要安裝。程式使用獨立目錄寫入，不覆蓋同名總成。重跑時指定另一個 `--out` 目錄，並同步更新後續讀取位置。請勿使用 Python 的 `-O` 選項關閉斷言。

## 建模與回讀

```sh
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -m unittest discover -s tests -v
python tools/build.py all
python tools/verify.py build/foot
python tools/verify.py build/arm
python tools/verify.py build/head
python tools/verify.py build/full
python tools/fit.py build/full
python tools/arm_load.py build/full
python tools/mesh.py build/arm build/foot build/head build/full
```

Windows 可用 `py -3.12 -m venv .venv`，再用 `.venv\Scripts\python.exe` 取代範例中的 `python`。只有 CAD、姿態與模型檢查需要這個環境。`tools/cost.py` 及 Skill 的 `screen.py` 只需要標準函式庫。

| 目標 | 實體 | 固定紀錄 | 線路 | 外部接口 |
|---|---:|---:|---:|---|
| `arm` | 360 | 126 | 37 | TEST_BASE 試架 |
| `foot` | 47 | 26 | 0 | F35 踝叉 |
| `head` | 14 | 8 | 0 | C04 頸托 |
| `body` | 1,452 | 633 | 102 | 無 H01，另用 `python tools/build.py body` 建立 |
| `full` | 1,466 | 641 | 102 | 頭頸接入，不缺外部接收件 |

`all` 建立 arm、foot、head 和 full。STEP 為 mm，GLB 以 m 表示，由 (X,Y,Z) 映射到 (X,Z,−Y) 再除以 1000。`parts.csv` 的 `id` 表示單件實例，`code` 表示料號，`owner` 指所屬機械連桿。`fasteners.csv` 的 `into` 是接收件。`routes.csv` 和 `paths.json` 記套管及腱索的名義尺度與路徑。

`tools/verify.py` 會檢查 ID、有效實體、外部接座、緊固軸、路徑與質量總和。full、body、foot、head 加驗原始幾何參考，試架手臂只做自身一致性檢查。`--tables-only` 省略 STEP。`--changed-design` 只跳過原幾何比對，沿用既有件數與接收件契約。新增件數時需要明確更新版本、預期數量、參考資料和測試，不要以更新基準掩蓋錯誤。

[checks/full](../checks/full) 為一份實際生成的範例輸出。不同環境或不同次匯出，幾何核心可能重新排列 STEP 的外觀標記。雜湊用於識別同一次交付，設計回歸應比對實例、邊界、形心、體積與功能。

## 離線 3D 瀏覽

```sh
npm ci --prefix viewer --ignore-scripts
node viewer/validate.mjs build/arm build/foot build/head build/full
python viewer/pack.py build/full build/ASTER.html
```

直接開啟 `build/ASTER.html`。可點選實體、搜尋 ID、切換左右分區與圖層。輸入 `M13F` → 只看此件 → 查看鎖入件，確認跳到 `M16P`。輸入 `LG_HRLN` 可查看束徑及最小彎曲半徑。使用支援 WebGL 2 與 gzip 解壓的瀏覽器。整機約 189 萬個三角面，低記憶體裝置可先使用獨立 arm、foot 或 head GLB。

另可選擇執行離線網頁測試。只載入本機單檔，在 Chromium 中檢查鎖入件連結、藍圖分區、圖層、行動版寬度和網路請求。

```sh
python -m pip install playwright
python -m playwright install chromium
python tests/viewer.py build/ASTER.html
```

如需重算首頁示意圖，使用獨立 Blender 背景程序。此命令會重設**該背景程序**的場景。腳本在 Blender 5.2.3 測試，其他版本的材質 API 可能不同。

```sh
blender -b --factory-startup --offline-mode --disable-autoexec --python tools/studio.py -- build/full/model.glb build/assembly.jpg 32
```

## 模擬

另開終端機，在相同專案根目錄建立第二個環境。這樣 CAD 核心與模擬套件可以獨立更新。

```sh
python3.12 -m venv .venv-sim
source .venv-sim/bin/activate
python -m pip install -r sim/requirements.txt
python sim/run.py verify
python sim/run.py all --device cpu --out build/newton
python tools/closure.py build/full build/newton
python sim/usd.py build/full --out build/usd
```

- `verify` 驗證三組 MJCF 和數值輸入的雜湊、關節數、有限值與取樣間隔。`all` 可改成 `flat`、`toe5` 或 `toe10`。在已配置的 CUDA 主機可用 `--device cuda:0`，另指定沒有同名子目錄的輸出位置。沒有自動登入或遠端執行程序。
- `sim/inputs` 是 R2 的三組原創指定輸入。包括目標位置、速度、前饋力矩和傳動參數。`sim/solver.py` 重跑接觸解算。`comparison.json` 並列本次與封存 CUDA 結果。完成旗標只代表取樣結束、數值有限、未重置、未直接驅動根部。
- `closure.py` 從求解後檔案讀實際關節角。動作試算不直接載入每個彈性件。每次修改 CAD，請先檢查質量、慣量、關節、控制器和參考曲線是否須重建。既有 MJCF、參考序列及 USD 物理定義不會因新 CAD 自動更新。
- `sim/usd.py` 重建 R2 的 1,452 個顯示網格，排除固定頭頸，並回讀 [機構與關節定義](../hardware/usd)。保留 `IsaacScene.usda`、`Articulation.usda`、`Mechanism.usdc` 同層。用 `IsaacScene.usda` 作場景入口。內含足底碰撞代理，沒有站立控制器，也未在 Isaac Sim 實際驗收。

## 右髖比較與費用

回到 CAD 環境。結構範例需要可使用 Gmsh 及 CVXOPT CHOLMOD 的平台。先跑粗網格，再把尺寸由 2.2 逐步減至 1.0 mm。

```sh
python -m pip install -r hardware/analysis/requirements.txt
python hardware/analysis/hip_test.py --sizes 2.2 1.7 1.3 1.0 --out build/hip
python tools/cost.py
```

`build/hip/responses.csv` 會列三個設計、四種元素尺寸的結果。`--seat` 可另測接合面全貼合的樂觀邊界。原始載荷是 [flat.npz](../hardware/analysis/flat.npz) 中 2,000 組同時刻的力、力矩和作用臂。單位為 N、N·mm、mm。外部工況不同須重建載荷。

估價時複製 [歷史基準](../hardware/data/budget-b03.csv) 和 [替換表](../hardware/data/budget-changes.csv) 到工作目錄，只在副本填價。`total_twd` 填整列含稅總價，`source_date` 填依據和日期。空白表示待詢，明確填 0 才是零成本。`arm` 已計入整機。可使用 `python tools/cost.py --baseline my-base.csv --changes my-changes.csv --reserve 0.10` 查看兩項上限。

## 遇到錯誤時

| 現象 | 檢查方向 |
|---|---|
| 找不到 `newton_usd_schemas` | 在模擬環境重新安裝 `sim/requirements.txt`，確認包含 `newton[importers]` 和 USD schemas |
| STEP 數量正確但同名螺絲重複 | 檢查 `revision.one` 是否為每個實例建立獨立幾何產品。不要只靠順序重新編號 |
| 幾何改動沒有反映在模擬 | 確認重建的是哪個變體。核對轉角、螺距、質量表、剛體註冊與指定輸入的版本 |
| 檢視器缺面或空白 | 檢查 mesh 轉換紀錄與 GLB 驗證結果。網格程式會對無法剖分的曲面逐步收緊誤差，再失敗會中止 |
| 工作資料夾已存在 | 改用新輸出目錄保留上一輪，避免把不同版本的模型和表格混在一起 |
