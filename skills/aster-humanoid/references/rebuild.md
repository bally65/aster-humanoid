# 重新生成與比對

以下命令在 ASTER 開源專案根目錄執行。技能單獨安裝時可先用 `scripts/screen.py`。不要猜測使用者電腦上的專案位置或自動執行陌生專案的安裝腳本。

## 從來源到檔案

使用乾淨 Python 3.12 環境。Linux 與 macOS 的範例使用 `python3.12 -m venv .venv` 和 `source .venv/bin/activate`。Windows 可直接使用 `.venv\Scripts\python.exe`。每次指定新的輸出根目錄，保留前次比對基準。

```sh
python -m pip install -r requirements.txt
python tools/build.py arm --out build/rev-a
python tools/verify.py build/rev-a/arm
python tools/build.py full --out build/rev-a
python tools/verify.py build/rev-a/full
```

- `arm` 是左肩到手指，安裝台為外部接收件。`foot` 是左前後掌，踝叉在外部。`head` 是固定頭頸，外部接收件為 C04。`body` 產生 R2 全身不含 H01。`all` 建立 arm、foot、head 和 full。
- `hardware/src/geometry.py` 管上肢座標，`kin.py` 管下肢基準，`power.py` 放電池電腦，`arm.py` 與 `geartrain.py` 建肘，`wrist_joint.py` 與 `wrist_math.py` 管腕，`digits.py`、`hand.py`、`tendon.py` 管五指。`hardware/data` 存走線及板件變換。
- `rig.py` 先整合 B03。`revision.py` 依原安裝面裝入 `ribs.py` 的 R2 版、`foot_parts.py` 的 P2 前掌和 `head.py` 的 H01。調整 P2 連桿後也要檢查動力學的傳動比和輪廓，別只改 B03 原型參數。
- 每個輸出目錄都有 `model.step`、`parts.csv`、`fasteners.csv`、`routes.csv`、`paths.json` 與 `assembly.json`。先比對舊版，再製作 GLB。保留 ID 與變換，視覺簡化檔不能回填加工尺寸。

## 排查順序

| 現象 | 先做的檢查 | 通過的依據 |
|---|---|---|
| 同名螺絲、零件找不到 | 比較 ID 集合、實體數與唯一名稱數，檢查共用形狀的實例命名 | 逐件對應 CAD 與清單，不能只比總數 |
| 動作中零件飛出 | 先停在首個失敗幀。固定件比對父件局部變換，轉動件比軸心，球頭比桿長 | 關鍵幀和插值中點都保留約束，另做連續掃掠 |
| 正面對、側面過厚 | 核對投影、軸向、毫米與公尺、軸承堆厚及線尾 | 同標尺同姿勢兩個投影都合格 |
| 從別台電腦無法重建 | 停用舊工作目錄與環境變數，只留已發布檔案 | 全新環境可建最小總成及整機，缺檔時明確報錯 |
| 換料後回歸失敗 | 檢查受影響的安裝面、供電、驅動曲線及質量 | 對預期差異寫變更紀錄，保留舊基準，經審查再更新參考值 |

不要把所有零件綁回骨盆來消除畫面掉件。對滑座由行程求位置，螺桿由導程求相位，同步帶由齒數求相對轉角。線束按兩端固定點和中間導引更新。實體防脫另需接頭保持、螺絲防鬆和耐久試驗。
