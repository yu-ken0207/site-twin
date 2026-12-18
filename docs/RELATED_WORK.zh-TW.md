# 相關研究和標準：場地雙生的驗收有沒有人做了（2026-11-25）

[English](RELATED_WORK.md)

開源計畫第 ⓪ 項。問題是：「場地雙生怎樣算合格」這個位置是不是空的。

**結論：沒有人完整佔住，但比原本寫的窄。** 原本的說法「場景級的規範是空的」不準確，要改成：「一份場景跟它代表的那個現場對不對得上，用機器人自己的感測資料來量」這件事，室內的移動機器人沒有公開的規範、指標和資料。

這次調查的限度：十幾次搜尋，大多只讀到摘要或官方說明頁，沒有逐篇讀全文，也不敢說沒有漏掉的。下表每一項標了讀到什麼程度。

## 1. 已經有人做的

### 1.1 場景的結構檢查：NVIDIA 已經在做

SimReady 的規範以單一物件為主，但官方文件有一頁專講「驗證組合好的場景」，分三層：每個物件各自合格、場景整合（參照、單位、連接、設定）、在模擬器裡跑起來跟預期的結果比。它列的場景檢查是結構上的：找得到環境和機器人、感測器有掛在機器人上、參照都解得開。文件自己講明，這些檢查不保證場景跑出來的結果是對的；「預期的結果」是什麼，沒有定義。

對我們的意思：結構這一塊不要另立一套，條件的寫法（每條有編號、可以用程式檢查）要跟它對齊。它沒有碰的是「這個場景跟現場像不像」。它如果之後出場景級的 profile，補的也會是結構這一塊。

讀到的程度：官方兩頁說明讀過全文。

### 1.2 模型跟現場差幾公分：建築業有現成的標準

美國建築文件協會（USIBD）的 Level of Accuracy 規範（3.1 版）把準確度分兩種：量得準不準（現場對點雲）、畫得準不準（點雲對模型），各分五級，用公釐表示。掃描建模這一行用它當驗收的依據。它沒有規定用什麼方法檢查，也不管可以搬動的家具、物理、機器人感測。

對我們的意思：「牆的位置差多少」這類條件，可以借它的兩種準確度和分級的說法，寫文章時一定要引。這一塊不能說是我們先提的。

讀到的程度：搜尋結果的摘要和引用它的論文摘要，沒有讀規範本文。

### 1.3 模擬的結果能不能預測實體機器人：有指標，量的是任務成績

| 研究 | 做法 | 跟我們的差別 |
|---|---|---|
| Sim2Real Predictivity（Kadian 等，2020） | 掃一間實驗室做成模擬，九個導航模型兩邊各跑，算成績的相關係數（SRCC）；調模擬器參數後從 0.18 到 0.84 | 量的是任務成績；要好幾個策略、兩邊都跑 |
| Measuring Asset and Scene Reconstruction Effects（2026-09） | 同一個雙臂工作站做兩種重建，跟同一批實體機器人試驗比；相關係數 0.90 對 0.51。公開了測試工具、成績、兩種場景 | 桌上操作；證明「重建品質」會影響模擬準不準，是我們最好的旁證 |
| Idealworks 廠內導航（2026-10） | 研發中心做成雙生，同一批情境模擬和現場各跑一次 | 目的是比導航策略，沒有提出場景怎樣算合格 |
| 低成本無人車雙生的校正和軌跡驗證（Sensors，2026） | 真車和 Isaac 雙生給同樣的指令，比路徑長度、淨空、時間 | 重點在校正車子，不是場景 |
| 彈性組裝系統的導航行為（2025） | 實體機器人和 Isaac 雙生比定位準確度，用動作捕捉當真值 | 要動作捕捉 |

對我們的意思：這些都要實體機器人把任務重跑很多次。我們的光達落差比只要一趟已經錄好的資料，不用策略、不用重跑，而且拿兩趟實測互比當基準。兩種是互補的，但我們還欠一個證明：**光達落差比低，導航的結果就真的跟現場一樣嗎？** 沒有這個，指標只是一個數字。

讀到的程度：第二、三篇讀過摘要；其餘是搜尋摘要。

### 1.4 模擬光達像不像真的：有指標，都在戶外和車用

UrbanTwin（路側感知）用 Hausdorff 距離、JS 散度、點到網格的距離；另一篇用圖的頻譜比真實和 CARLA 的光達點雲（50 對）。室內移動機器人的 2D 光達，沒有找到拿實體機器人和模擬逐束比、報出數字的研究；找到的一篇（Rmagine）只說「看起來像」。

讀到的程度：一篇讀過摘要，其餘是搜尋摘要。

### 1.5 成對的資料：有，但沒有實體機器人的感測紀錄

| 資料 | 內容 | 缺什麼 |
|---|---|---|
| RoboTHOR（2020） | 真的公寓配模擬的對應場景，實體機器人挑戰賽 | 模擬場景是手工照著做的；沒有公開實體機器人的光達紀錄 |
| LIVIN（2026-10） | 30 間住家的雙生，人工逐階段對照來源修正 | 從摘要看沒有實體機器人感測資料 |
| RenderBench（2026-10） | 12 個真實場景配可編輯的雙生 | 目的是影像轉換，不是機器人 |

沒有找到「同一個工作場所的實體機器人光達、深度、位置紀錄，加一份建好的 USD 場景」這樣的公開資料。

讀到的程度：LIVIN 讀過摘要，其餘是搜尋摘要。

### 1.6 建場景的方法：很多

SimRecon、Fysiverse-3D-SimReady、CoDimRecon、ReplicateAnyScene、VR-Robo，加上之前比過的 HOV-SG、ConceptGraphs、Real2USD。它們用的評分是幾何（Chamfer 距離）、畫面（PSNR 等）、物理上站不站得穩。這確認了原本的判斷：只當一個建場景的工具，是最擠的位置。Fysiverse 提到光檢查穿插不夠，還要看動能和漂移，跟我們的靜置測試是同一個想法。

讀到的程度：SimRecon、Fysiverse 讀過摘要，其餘是搜尋摘要。

### 1.7 數位雙生的驗證標準：製造業在訂

ISO 23247 是製造業的數位雙生框架，第 8 部分（驗證、確認、不確定度）還在起草。NIST 有數位雙生可信度的文章。都是通用的框架，沒有到機器人模擬場景這一層。

讀到的程度：搜尋摘要。

## 2. 空著的是什麼

1. **場景跟現場對不對得上，用機器人的感測資料量**，而且有基準（兩趟實測互比）。室內沒有找到。
2. **一份分級的驗收條件**，把結構、幾何、物理、可不可以用來巡檢串起來，而且寫明哪一級可以拿來做什麼。SimReady 管結構、LOA 管幾何，沒有人把它們接到「機器人用起來一不一樣」。
3. **公開的成對資料**：實體機器人的感測紀錄加建好的場景。

## 3. 定位要怎麼改

- 「SimReady 只管單一物件、場景級是空的」改掉。改成：結構有 SimReady、幾何有 LOA，缺的是對機器人來說像不像，我們補的是這一段，並且跟前兩者對齊。
- 場地場景規範的條件，結構那幾條對照 SimReady 的場景檢查，幾何那幾條對照 LOA 的說法。
- 文章要多做一個實驗：光達落差比和導航結果（定位誤差、到不到得了、花多久）的關係。辦公室有每天兩趟的巡檢紀錄可以用，雙生裡照同樣的路線跑。這是整個說法站不站得住的關鍵。
- 最該引、最該對照的是 2026-09 那篇重建品質的研究：它在桌上操作證明了重建品質影響模擬準不準，我們在場地和移動機器人這邊。

## 4. 風險

- NVIDIA 的文件已經把「在模擬器裡跟預期結果比」列為第三層，只是沒定義內容。它要定義的話，我們的位置會被蓋掉一部分；跟它對齊、當成它的補充，是比較安全的做法。
- 2026 年下半年這個題目很熱（上面好幾篇都是 9、10 月的），半年內可能就有人做室內版。先公開比做完整重要。

## 來源

- NVIDIA SimReady：[驗證組合好的場景](https://docs.omniverse.nvidia.com/simready/latest/validate-a-simready-scene.html)、[常見問題](https://docs.omniverse.nvidia.com/simready/latest/simready-faq.html)、[SimReady Foundation](https://github.com/nvidia/simready-foundation)
- USIBD LOA：[Structure 雜誌的介紹](https://www.structuremag.org/article/leveraging-the-usibds-updated-loa-specification-to-enhance-structural-engineering-projects/)、[引用它的研究](https://isprs-archives.copernicus.org/articles/XLII-2-W8/45/2017/isprs-archives-XLII-2-W8-45-2017.pdf)
- [Sim2Real Predictivity](https://arxiv.org/abs/1912.06321)
- [Measuring Asset and Scene Reconstruction Effects in Real-to-Sim Robot Evaluation](https://arxiv.org/abs/2610.00731)
- [Physical AI for Intralogistics](https://arxiv.org/abs/2610.28432)
- [Real-to-Sim Calibration and Cross-Domain Trajectory Validation of a Low-Cost Multi-Sensor UGV Digital Twin](https://www.mdpi.com/1424-8220/26/18/5729)
- [Evaluating mobile robot navigation behavior in flexible assembly systems](https://link.springer.com/article/10.1007/s44430-025-00010-4)
- [UrbanTwin](https://arxiv.org/abs/2509.02903)、[Geometry vs Structure](https://arxiv.org/abs/2609.16378)、[Rmagine](https://arxiv.org/abs/2209.13397)
- [RoboTHOR](https://arxiv.org/abs/2004.06799)、[LIVIN](https://arxiv.org/abs/2610.12069)、[RenderBench](https://arxiv.org/abs/2610.08684)
- [SimRecon](https://arxiv.org/abs/2603.02133)、[Fysiverse-3D-SimReady](https://arxiv.org/abs/2609.31715)、[CoDimRecon](https://arxiv.org/abs/2609.36024)、[ReplicateAnyScene](https://arxiv.org/abs/2604.10789)、[VR-Robo](https://arxiv.org/abs/2502.01536)
- [ISO/AWI 23247-8](https://www.iso.org/standard/94858.html)、[NIST 數位雙生的可信度](https://nist.gov/publications/credibility-consideration-digital-twins-manufacturing)
