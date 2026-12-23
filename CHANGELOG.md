# ASTER 變更紀錄

## [v0.1.0](https://github.com/bally65/aster-humanoid/releases/tag/v0.1.0) · 2026-12-23

首次公開 R2 機械骨架與 H01 固定金屬頭頸。這一版提供數位設計和可重現的測試案例，實體尚未製造。

- 整機 1,466 個獨立實體，附左臂、左足及頭頸分總成。STEP 保留單件實例名稱，GLB 可依同一編號查詢。
- 修正左右腳 P2 前掌四支肩銷的安裝表座標。幀間檢查覆蓋前掌兩銷、踝桿端點和連桿長度。
- 附 641 筆螺絲與肩銷安裝資料、102 條線路與腱索路徑、靜態承重篩選、右髖有限元素比較和歷史預算試算。
- 納入三組 R2 空手 Newton 試驗、CUDA 參考摘要和可回讀的被動 OpenUSD 場景。動力學仍用頭頸預留質量，未求解 H01 實際慣量。
- 提供雙語入口、離線 3D 檢視器、可獨立安裝的製作 Skill 及原始碼。各檔案適用範圍見 [LICENSE](LICENSE)。

## Initial public release

Version 0.1.0 contains a reproducible R2 + H01 CAD build, part and routing tables, the static arm screen, three hip variants, three Newton reference cases, a passive OpenUSD scene, an offline 3D inspector and the build Skill. The P2 pin tables and STEP instance naming include the fixes made during pre-release verification.
