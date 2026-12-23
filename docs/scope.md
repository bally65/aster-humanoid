# 檔案來源、權利與限制

[首頁](../README.md)　·　[本版授權狀態](../LICENSE)　·　[驗證結果](validation.md)

## 分享邊界

| 內容 | 來源與處理 |
|---|---|
| 機構與幾何 | ASTER 自製參數化零件、名義包絡、安裝孔和線路座標。保留可以直接修改的 Python 和資料表。外購馬達只有本專案繪製的安裝空間與外形，沒有轉載供應商原始 STEP、型錄、貼圖、商標圖或內部設計 |
| 顯示 | GLB 從同版 STEP 轉出，沒有外連貼圖、人物骨架或角色動畫。首頁示意圖由同一機械 GLB 的正、背和局部視圖合成 |
| 試算 | 組裝回讀、零件表與程式輸出。舊 B03 預算給出當時使用的幣別與參考頁，缺乏來源的估值保留待詢。未確認即時庫存、落地費用或交期 |
| 模擬輸入 | 三份 ASTER 自編機械試驗的 MJCF 模型與數值參考序列，另含右髖舊版載荷。輸入是可檢查的固定試驗資料，沒有音訊、舞者影像、人物模型或下載影片片段 |
| 場景 | 自製被動 R2 關節、原始姿態與登錄資料。網格從封裝的 GLB 再生。沒有附 NVIDIA 或其他模擬器的安裝檔、驅動程式或授權金鑰 |
| 排除 | 私用角色、第三方人物、生成參考圖、未授權素材、內部筆記、雲端設定、使用者家目錄、私人倉庫歷史與裝置登入資訊 |

工程檔與安裝資料以可改動的來源為主，採用 [OSHWA 的開源硬體定義](https://oshwa.org/resources/open-source-hardware-definition/) 作整理參考。本專案未取得 OSHWA 認證。未取得完整商用零件原始設計，不宣稱整條供應鏈開放。

## 授權按元件適用

根目錄 [LICENSE](../LICENSE) 說明各元件的適用範圍。完整條款位於 [LICENSES](../LICENSES)。同一個壓縮包可同時包含不同授權的元件。

| 元件 | 適用條款 |
|---|---|
| `skills/`、`tools/`、`tests/`、檢視器原始碼、`sim/*.py`、教學文字 | [MIT](../LICENSES/MIT.txt) |
| `hardware/` 全部，包含直接生成機構的 Python、安裝面、有限元素案例及 USD 定義 | [CERN-OHL-P-2.0](../LICENSES/CERN-OHL-P-2.0.txt) |
| `sim/inputs/`、`sim/reference/`、`checks/`、機械圖、渲染圖、STEP、GLB、USD 和檢視器內嵌的機構資料 | [CERN-OHL-P-2.0](../LICENSES/CERN-OHL-P-2.0.txt) |
| 離線頁內的 Three.js | 保留 [Three.js 自己的 MIT 通知](../LICENSES/Three.js.txt) |

### 三個常見情境

1. **把試算程式整合到收費產品。** [MIT](https://opensource.org/license/mit) 允許使用、修改、合併和銷售，也允許保留自家修改。交付原軟體副本或實質部分時，附上原著作權聲明與授權許可。最直接的方法是隨產品附上完整 MIT 文字，包含免責條款。
2. **改良髖板後提供新版設計檔。** [CERN-OHL-P-2.0 第 3 節](https://spdx.org/licenses/CERN-OHL-P-2.0.html) 要求保留適用通知，加入明示修改的日期與簡述。舉例來說，可在變更紀錄寫明哪一天修改了髖板的肋寬及孔座。若以不同條件散布，另須遵循第 3.4 節。
3. **製造並交付實物。** 第 4 節要求讓產品接收者可取得適用通知。可在隨附資料提供通知與授權文字。P 版允許商用，沒有要求製造商必須公開每一份自行改良的設計。

MIT 和 CERN-OHL-P 都包含免責條款。硬體授權第 6 節的專利許可只涵蓋授權人有權授予、且使用所交付設計必然涉及的相應專利主張。第三方專利仍需另行確認。

## 相依項與第三方

Python 套件及開發工具由使用者依自己的環境安裝。其授權由各專案提供，不因 ASTER 的授權而改變。建模使用 [build123d](https://github.com/gumyr/build123d) 及其幾何核心。試算使用 NumPy、SciPy、Shapely。結構範例另用 [Gmsh](https://gmsh.info/) 和 [CVXOPT](https://cvxopt.org/)。重跑物理與匯入另用 [Newton](https://github.com/newton-physics/newton)、[Warp](https://github.com/NVIDIA/warp)、[OpenUSD](https://openusd.org/) 等。若另行分發這些套件或組成產品，需個別核對條款及散布方式。

離線 HTML 含 Three.js 0.180.0 和它的 OrbitControls、RoomEnvironment 模組。保留 [Three.js 作者的 MIT 通知](../LICENSES/Three.js.txt)。檢視器不需要上傳模型，不會連線或傳送馬達命令。外購件名稱只用於識別相容性和估算，沒有品牌背書。

## 製作與專利

實際製造前按製造地與銷售地檢查專利家族、有效狀態、權利項及各項要件。優先覆核肩肘傳動、腕踝並聯機構、指端導索、前掌四連桿和抽換式電池接口。自行建模與權利項比對是兩件事。本次未完成自由實施分析或個案法律意見。

尚無完整的止退、夾傷防護、額定負載、過流隔離、失電保護、耐久、熱路或電池驗證。風險評估可參考 [OSHA 機器人系統技術手冊](https://www.osha.gov/otm/section-4-safety-hazards/chapter-4)，其適用場景以美國工業機器人為主。實際試台和使用場域應依所在地要求及合格工程審查另行決定。
