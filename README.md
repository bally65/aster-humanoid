# ASTER Humanoid

[**▶ 英文動作展示 · 16 秒**](https://bally65.github.io/aster-humanoid/demo/)　·　[線上 3D 檢視](https://bally65.github.io/aster-humanoid/)　·　[English](docs/english.md)　·　[下載完整工程包](https://github.com/bally65/aster-humanoid/releases/download/v0.1.0/ASTER-R2-H01-Full.zip)

看 ASTER 揮手時全身如何配合，再近看手腕的兩支推桿和前掌四連桿。影片是 R2 的 31 軸 Newton 空手模擬，H01 固定頭頸僅供顯示。

https://github.com/user-attachments/assets/c6333a5a-61ad-4434-b821-0e28795e67c3

[原始 MP4](https://bally65.github.io/aster-humanoid/demo/ASTER-Open-Source-EN.mp4)　·　[製作流程](skills/aster-humanoid/references/making.md)　·　[驗證結果](docs/validation.md)　·　[製作 Skill](https://github.com/bally65/aster-humanoid/releases/download/v0.1.0/ASTER-Skill.zip)　·　[v0.1.0 發行說明](https://github.com/bally65/aster-humanoid/releases/tag/v0.1.0)　·　[授權範圍](LICENSE)

## R2 機械骨架與 H01 固定頭頸

身高 1,700 mm 的人形機器人數位試裝。先擺驅動器、軸承、螺桿和插頭，再以分叉肋和安裝面連成骨架。本版涵蓋肩胛、五指、活動腕、胸腰骨盆、雙腿、踝趾、電池匣、機載電腦與固定頭頸。右側仍為鏡像配置。**尚未製造、通電或完成負載試驗。**

先在[線上檢視器](https://bally65.github.io/aster-humanoid/)搜尋 `M13F`。點「只看此件」可檢查前掌肩銷，再點「查看鎖入件」會跳到 `M16P` 搖臂。模型約 27 MiB，初次載入需要一點時間。

![同一份 CAD 的正面、背面和上半身放大圖](docs/assembly.jpg)

## 取得 v0.1.0

| 下載 | 包含內容 |
|---|---|
| [完整工程包](https://github.com/bally65/aster-humanoid/releases/download/v0.1.0/ASTER-R2-H01-Full.zip) | 解壓後開啟 `START.md`。含四套 STEP 和 GLB、OpenUSD、原始碼、Skill、離線 3D 及檢查結果 |
| [原始碼](https://github.com/bally65/aster-humanoid/releases/download/v0.1.0/ASTER-Source.zip) | 可編輯機構、料表、三組模擬輸入和測試，可從空白環境重建 |
| [離線 3D 檢視器](https://github.com/bally65/aster-humanoid/releases/download/v0.1.0/ASTER.html) | 單一 HTML，下載後可斷網開啟 |
| [製作 Skill](https://github.com/bally65/aster-humanoid/releases/download/v0.1.0/ASTER-Skill.zip) | 製作流程、排查指南及獨立試算腳本 |
| [SHA-256](https://github.com/bally65/aster-humanoid/releases/download/v0.1.0/SHA256SUMS.txt) | 核對以上四份附件。GitHub 自動產生的 Source code 壓縮檔不含大型模型 |

## 從哪裡開始

| 想做什麼 | 入口 |
|---|---|
| 先了解機器怎麼組 | [從馬達排位走到整機](docs/workflow.md) · [製作 Skill](skills/aster-humanoid/SKILL.md) |
| 自行編輯與生成模型 | [重建手冊](docs/build.md) · [機構原始碼](hardware/src) · [安裝座與線路資料](hardware/data) |
| 逐件追溯 | [1,466 個實例](checks/full/parts.csv) · [641 筆螺絲與肩銷](checks/full/fasteners.csv) · [102 條路徑](checks/full/routes.csv) |
| 看手臂為何不一定能拿 3 kg | [各姿勢和握持方向](docs/validation.md#左臂) · [逐軸計算](checks/full/arm-load.json) |
| 比較右髖補強 | [計算方法與結果](docs/validation.md#右髖) · [四種網格與三種設計](checks/fea/right-hip.csv) |
| 驗算費用 | [350 筆歷史估價](hardware/data/budget-b03.csv) · [13 筆替換與增額](hardware/data/budget-changes.csv) · [試算結果](checks/cost.json) |
| 重跑 Newton、OpenUSD | [模擬步驟](docs/build.md#模擬) · [原始碼與三組固定輸入](sim) · [回讀結果](checks/solver) |

## 先跑一個小例子

只用 Python 標準函式庫即可試算。範例會顯示 3 kg、550 mm 力臂對應約 16.18 N·m，並攔下不完整的預算。

```sh
python skills/aster-humanoid/scripts/screen.py
python tools/cost.py
```

要看真的機構，先做左足。建議使用 Python 3.12 及新建的虛擬環境，詳細安裝見[重建手冊](docs/build.md)。

```sh
python -m pip install -r requirements.txt
python tools/build.py foot
python tools/verify.py build/foot
python tools/mesh.py build/foot
```

這會建立 47 個左足實體。從 `build/foot/fasteners.csv` 找 `M13F`，可追到接收件 `M16P`。將 `foot` 改成 `full` 可重建整機。以 `python tools/fit.py build/full` 篩查中立姿勢干涉。

## 目前的邊界

- **重量**　實例表加總約 30.44 kg，包含 H01 和部分外購件指定重量。舊 R2 動力學試驗為 34.58 kg，含頭頸等預留，沒有對 H01 真實慣量重新求解。
- **負載**　固定骨盆、掌心上轉、Ø20 mm 居中握把、摩擦係數 0.5、保留約 30% 驅動餘量時，靜力篩選值為屈肘 90° 約 4.06 kg，水平伸臂約 2.83 kg。兩者都沒有額定承重意義。
- **預算**　舊價換算後，R2＋H01 已列項目加 10% 預留約 NT$497,688，另有 13 項待詢，超過 NT$300,000。左臂含試架約 NT$96,941，兩項待詢包含在前述 13 項內。不能保證落在 NT$100,000 內。
- **動作**　附三段 6 秒空手試驗及可匯入的被動場景。無實體控制輸出。沒有驗證百米成績、跌倒保護、整機連續掃掠或長期耐久。
- **權利與安全**　未附人物、供應商原始 CAD、設備帳號或授權不明素材。未完成第三方專利自由實施分析、風險評估及加工放行。見[來源與邊界](docs/scope.md)。

## 授權

[MIT](LICENSES/MIT.txt) 適用於通用程式、Skill 和教學。可商用、改作與再散布。散布軟體副本或實質部分時，保留著作權和授權聲明。

[CERN-OHL-P-2.0](LICENSES/CERN-OHL-P-2.0.txt) 適用於機構設計、定義幾何的 Python、設計資料、模型和工程檢查資料。兩種授權按元件適用。詳見 [LICENSE](LICENSE)、[檔案範圍與範例](docs/scope.md) 和 [版本紀錄](CHANGELOG.md)。

## 使用 Skill

將 [skills/aster-humanoid](skills/aster-humanoid) 整個目錄安裝到 Codex 的技能目錄。保留 `references`、`scripts` 和 `agents`。已有同名技能時先比較版本。可輸入以下要求。

> 請使用 $aster-humanoid 重建左足。從 M13F 往回追蹤肩銷、前掌搖臂與傳力桿，核對座標、受件、桿長和活動間隙。把算過的結果與待實測事項分開列出。

歡迎提出可重現的推算錯誤、裝配衝突或更好的設計。請附版本、實例 ID、工況、原始數據和重現步驟，見 [貢獻方式](CONTRIBUTING.md)。
