# 如何回報與驗證改動

如果看到零件掉落，請先記下實例 ID、顯示模式、姿態或時間點與最短重現步驟。分清楚是視覺插值、機械約束、安裝資料或實體鬆脫。不要只附一張看不出版本的總圖。

| 改動類別 | 最少附上的證據 |
|---|---|
| 改馬達、料號或單價 | 來源、日期、側別、尺寸、連續工作點、幣別、交期和需要重做的安裝件 |
| 改幾何 | 舊版與新版 ID、安裝面、截面、質心、相對動作、受影響線束和 STEP 回讀 |
| 改肋板 | 固定條件、材料、載荷來源、網格尺寸、質量和位移差異 |
| 改動作 | 模型版次、輸入、初始狀態、根部外力、飽和、碰撞、失敗與回放 |
| 改 Skill | 最小案例、失敗案例、需要使用者補充的資訊、確實跑過的命令 |

本機先跑 `python -m unittest discover -s tests -v`。修改 CAD 後另跑受影響的分總成與整機驗證，見 [重建手冊](docs/build.md)。請保留可讀差異，不把新結果直接複製成舊基準。含私人帳號、第三方原檔、裝置位址或未授權角色的重現資料請先移除。請遵循 [授權狀態](LICENSE)。

When reporting a defect, include the revision, part IDs, load case and minimal steps to reproduce it. Use a synthetic fixture when the original data cannot be redistributed. Attach before-and-after measurements and disclose any interface changes. Keep historical results separate from new ones.
