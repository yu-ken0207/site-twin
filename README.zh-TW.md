# site-twin

[English](README.md) · [專案頁](https://yu-ken0207.github.io/site-twin/)

[![tests](https://github.com/yu-ken0207/site-twin/actions/workflows/tests.yml/badge.svg)](https://github.com/yu-ken0207/site-twin/actions/workflows/tests.yml)
[![PyPI](https://img.shields.io/pypi/v/site-twin)](https://pypi.org/project/site-twin/)
![Python 3.12+](https://img.shields.io/badge/python-3.12%2B-blue)
[![License: Apache-2.0](https://img.shields.io/badge/license-Apache--2.0-blue)](LICENSE)

<p align="center"><img src="docs/media/hero.webp" width="100%" alt="機器人在辦公室裡原地轉一圈的鏡頭畫面，旁邊是 site-twin 建出來的場景在同一個位置、同一個方向看到的樣子"></p>
<p align="center"><sub>左邊是機器人自己的鏡頭，在辦公室裡原地轉一圈；右邊是 site-twin 建出來的這間辦公室，從同一個位置、同一個方向看。以 2.2 倍速播放，窗外的景色已經模糊。</sub></p>

**量出你的模擬場景跟現場差幾公分。**
給它你的場景，加上機器人在現場錄的兩趟資料，它會告訴你這個場景夠不夠準、能不能拿來測機器人，也會標出哪裡不準。

```bash
pip install 'site-twin[rosbag]'
site-twin compare 你的場景.usd 第一趟.bag 第二趟.bag
```

<p align="center"><img src="docs/media/compare_zh.jpg" width="80%" alt="compare 為範例辦公室寫出的報告：4.7 cm 通過，旁邊是兩趟實測之間的 1.31 cm，下面是標出場景和現場哪裡不一樣的地圖"></p>
<p align="center"><sub>範例辦公室的報告：平均差 4.7 cm，通過；比兩趟實測之間差更多的地方只有一處，標在地圖上。</sub></p>

錄影檔是機器人在場地裡繞一圈錄下的 ROS 2 錄影檔，最好錄的時候機器人有在地圖上定位。終端機直接告訴你過了沒，另外產生一份網頁報告（單一 HTML 檔）：佔據邊界偏差（平均 5 cm 以內、第 95 百分位 15 cm 以內算過）和兩趟實測之間的差並列、一張標出場景和現場哪裡不一樣的地圖、差最多的幾個地方；錄影檔有相機的話，每一處都附上拍到它的照片。只有一個錄影檔時，改拿範例辦公室的兩趟實測當基準，結果僅供參考。錄的時候沒有在地圖上定位的話，改用輪子推算的位置，而且只有在每一趟回到走過的地方時，看到的牆和先前對得上，才會判斷；對不上就回報「無法判斷」（CANNOT TELL）。不用開模擬器。照[輸入資料規格](docs/INPUT_SPEC.zh-TW.md)整理好的資料夾，用 `measure-scene` 量。

## 這個數字背後

它回答一個問題：**一個真實場地的模擬場景，要做到什麼程度，才夠拿來測機器人？** 分成三部分：

1. **一份規範**：[場地場景規範](docs/SITE_SCENE_SPEC.zh-TW.md)。場景要符合哪些條件，每一條都能用程式檢查，分成幾個等級，每一級說明場景可以拿來做什麼。
2. **一個量法**：感測保真度。機器人的光達在場景裡掃到的邊界，跟在現場掃到的差幾公分（佔據邊界偏差），旁邊列出同一條路線兩趟實測之間的差（重測基準）。有錄好的資料就能算，不用開模擬器、不用策略、不用重跑很多次。
3. **一份做得到的實作**：一支程式，把機器人或手機拍到的資料建成符合規範的場景，證明這份規範做得到；加上一間用它建出來的真實辦公室，當公開的範例資料。

還沒有場景的話，site-twin 也能用機器人或手機拍到的資料建一個，見[建一份場景](#建一份場景)。

> 狀態：草案 0.1，一個真的場地（一間辦公室）和一台真的機器人，加上一個模擬的停車場和另一台機器人。[還沒證明的事](#還沒證明的事)寫在下面。

## 90 秒看它跑一次

https://github.com/user-attachments/assets/cd868aac-b496-4abd-bed1-088670d8752f

一個指令建出範例場景，接著是它寫出的報告，最後在 Isaac Sim 裡讓一個跟機器人一樣大的方塊照路線開一遍，角落是實體機器人在每一站看到的畫面。每一站都到了，沒有碰到任何東西。

![從機器人拍到的資料，到拿回去跟現場比的場景](docs/media/pipeline_zh.jpg)

## 建好的辦公室

![從上方看辦公室場景：吧台、走道和會議室](docs/media/office_overview.jpg)

<table>
<tr>
<td width="50%"><img src="docs/media/office_meeting.jpg" alt="場景裡的會議室"></td>
<td width="50%"><img src="docs/media/office_bar.jpg" alt="場景裡的吧台"></td>
</tr>
<tr>
<td align="center"><sub>會議室</sub></td>
<td align="center"><sub>吧台</sub></td>
</tr>
<tr>
<td><img src="docs/media/office_robot_meeting.jpg" alt="離地 16 公分，沿著會議桌看"></td>
<td><img src="docs/media/office_robot_roomB.jpg" alt="離地 16 公分，B 區的桌子底下"></td>
</tr>
<tr>
<td align="center"><sub>離地 16 公分，也就是機器人鏡頭的高度：沿著會議桌看</sub></td>
<td align="center"><sub>同樣的高度，B 區的桌子底下</sub></td>
</tr>
</table>

43 件家具，每件都是獨立的資產，有碰撞體、標籤和重量；牆、玻璃牆和門是看機器人拍的照片判斷的。畫面用 Isaac Sim 渲染。

## 建一份場景

```bash
python -m site_twin build 你的來源資料夾 out/你的場地 --exam 趟X,趟Y --isaac /path/to/isaac-sim/python.sh
```

一個指令照順序把每一步跑完，手上有什麼就做到哪裡：

| 手上有的 | 得到的 |
|---|---|
| 光達和地圖 | 導航級：有碰撞體的結構、對應的 Nav2 地圖 |
| 加上深度和照片 | 每一塊東西切出來，附上判斷用的照片 |
| 加上判斷（你自己寫，或看得懂圖的模型寫） | 一件一件的家具、場景、家具的六項檢查、報告 |
| 加上留著當考卷的幾趟 | 佔據邊界偏差、每件家具跟實測核對 |
| 加上隔幾天再錄的一趟 | 場景離現在的現場漂移了多少 |
| 加上 Isaac Sim | 靜置測試、路線實際走一遍 |

辦公室（43 件家具）從原始資料建完不到兩分鐘；`python -m site_twin demo` 會下載這份範例資料（237 MB）並建出來。從 [上手頁](docs/GETTING_STARTED.zh-TW.md) 開始看。

## 資料怎麼進來

| 來源 | 怎麼轉 | 做得到哪一級 |
|---|---|---|
| 任何跑 ROS 2 的機器人 | `from-rosbag`（錄的時候機器人要有在地圖上定位） | 導航級；有深度的話到完整級 |
| 有光達的手機（Polycam） | `from-phone` | 俯視級：從上方看得到的東西 |
| 其他 | 照 [輸入資料規格](docs/INPUT_SPEC.zh-TW.md) 自己整理 | 看感測器 |

## 跟其他人做的事的關係

- **場景的結構**（單位、參照、碰撞體、標籤）是 NVIDIA SimReady 在管的。site-twin 做出來的每件家具都通過 SimReady 的 `Robotics-Prop`，這一塊我們不另立一套。
- **模型跟建築差幾公分**，建築業有現成的規範（USIBD Level of Accuracy）。
- **模擬的結果能不能預測實體機器人**，已經有人量過，做法是模擬和現場各跑很多次。佔據邊界偏差便宜得多、也早得多：用錄好的資料，量的是感測器看到的東西。
- **從拍攝資料建場景**的方法很多。site-twin 的建置程式是用來證明規範做得到，不是要當最好的那一個。

細節和出處在 [docs/RELATED_WORK.md](docs/RELATED_WORK.zh-TW.md)。

## 還沒證明的事

- 佔據邊界偏差小，導航的結果就跟現場一樣嗎？還沒有證明。它管的是感測；巡檢在場景和現場的結果另外逐站比（任務保真度），門檻還沒定。
- 5 cm、15 cm 的門檻換個場地還成不成立。它是照一間辦公室訂的；大十倍、換了機器人的模擬停車場量出來的數字落在同一個範圍，只能算初步跡象。
- 第二個真的場地、第二台真的機器人。一間辦公室、一台小機器人，要撐起一份標準還不夠。
- [量測架構](docs/FIDELITY_FRAMEWORK.zh-TW.md)的十六項指標裡有五項（現場清點、重量和摩擦、門的鉸鏈、光達對玻璃、機器人自己的動作）要等現場量。
- 完整級要看照片判斷每一塊是什麼。本機模型判得多準，可以用 `judge-test` 跟人判的比；比較小的模型成績如何，寫在 [docs/JUDGMENTS.md](docs/JUDGMENTS.md)。
- 靜置測試和路線要 Isaac Sim。其他都不用模擬器。
- 手機看不到離地很低和被桌面擋住的東西，它建的場景不能拿來驗證導航。
- 椅子的底座照類別做在光達掃描高度以下：現場的光達掃得到椅腳，場景裡只掃得到中間那根柱子。用範例內附的考題量，場景和現場不同的格子有 1.7%，同一條路線兩趟實測之間是 0.4%。

## 文件

| | |
|---|---|
| [場地場景規範](docs/SITE_SCENE_SPEC.zh-TW.md) | 等級、條件、感測保真度的定義 |
| [上手頁](docs/GETTING_STARTED.zh-TW.md) | 從你的資料到一份場景 |
| [輸入資料規格](docs/INPUT_SPEC.zh-TW.md) | 來源資料夾怎麼擺 |
| [判斷檔](docs/JUDGMENTS.md) | 判斷檔的格式，和三種寫它的方法 |
| [證據](docs/EVIDENCE.md) | 這些條件本身量過什麼、還沒量過什麼（英文） |
| [場景保真度的量測架構](docs/FIDELITY_FRAMEWORK.zh-TW.md) | 十六項指標的全貌：定了什麼、量了什麼、還沒做什麼 |
| [新場地要怎麼錄](docs/NEW_SITE_CAPTURE.zh-TW.md) | 帶機器人去新場地之前看：要錄哪幾趟、哪些話題 |
| [決定紀錄](docs/decisions/) | 為什麼這樣設計 |
| [用詞表](CONTEXT.md) | 用到的詞 |

## 授權

程式是 Apache-2.0（[LICENSE](LICENSE)）。辦公室的範例資料（`demo` 從 Release 下載）用 CC BY 4.0，另外放、另外標。
