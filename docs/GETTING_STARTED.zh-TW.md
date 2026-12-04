# 第一次用：從資料到場景

[English](GETTING_STARTED.md)

這一頁給手上有一個場地的資料、想建成模擬場景的人。資料格式的細節在 [INPUT_SPEC.md](INPUT_SPEC.md)，每一級要符合什麼在 [場地場景規範](SITE_SCENE_SPEC.zh-TW.md)。

## 1. 會得到什麼

| 等級 | 內容 | 需要什麼資料 |
|---|---|---|
| **導航級** | 牆和所有立著的東西（有碰撞）、Nav2 地圖、機器人的出生點。機器人可以在裡面導航 | 形狀：光達或深度，加上每一刻感測器在哪 |
| **完整級** | 再加上一件一件可以搬動的家具（椅子、桌子、櫃子、門），各有質量和碰撞 | 再加照片（判斷每件是什麼）和深度（量高度） |
| **俯視級** | 手機掃的：牆、桌子、從上方看得到的椅子。離地很低和被桌面擋住的東西認不到 | 有光達的手機掃一圈 |

輸出是 USD 檔，Isaac Sim 可以直接載入。

## 2. 你的資料是哪一種

| 來源 | 怎麼變成輸入資料夾 | 試到什麼程度 |
|---|---|---|
| iPhone、iPad（有光達） | `python -m site_twin from-phone polycam\|3dscanner 資料夾 my_site --body x0,x1,y0,y1 --lidar-height 公尺`（場景是要給哪台機器人用的） | Polycam 掃過一間辦公室（8 m 長），導航級建得出來、對位得上；椅子底座掃得不全。3D Scanner App 沒對過真的檔案（匯出要付費） |
| 任何跑 ROS 2 的機器人 | `python -m site_twin from-rosbag 錄影檔 my_site --map 地圖.yaml --body x0,x1,y0,y1` | 模擬裡的機器人由 Nav2 帶著跑五站巡檢，同時用 `ros2 bag record` 錄：轉檔一次就過，轉出來的光達跟錄它的那個場景只差 1.6%。還沒用真機錄的檔試過 |
| 其他 | 照 INPUT_SPEC 第 4 節自己整理（辦公室的資料就是這樣進來的：一台 Kachaka 機器人，用我們自己的駕駛台錄，另外寫了一支轉檔） | 辦公室做到完整級，43 件家具 |

**ROS 2 錄影檔要注意的事**（`pip install 'site-twin[rosbag]'`，不用裝 ROS）：

- 錄的時候機器人一定要有在定位（AMCL，或 SLAM 的定位模式），錄影檔裡要有 `map` 到 `base_link` 的 `/tf`。只有輪子里程計的話位置會漂，牆會歪、會重影，程式救不回來，所以沒有 `map` 這個座標系時直接拒絕。
- 要錄的話題：`/tf`、`/tf_static`、光達（`LaserScan`，或 3D 光達的 `PointCloud2`，用 `--points 話題`，再用 `--nearest 公尺` 給它的最近量程，點雲訊息裡沒有帶）；要做到完整級再加相機的影像和 `CameraInfo`，以及深度：3D 光達，或深度相機的影像（`--depth 話題 --depth-info 話題`，16UC1 公釐或 32FC1 公尺）。錄影檔的深度只用合成資料試過。
- 話題照訊息類型自己找；同一種有好幾個時會列出來，用 `--scan`、`--image`、`--camera-info` 指定。
- `--map` 給定位用的那張 Nav2 地圖；`--body` 是機器人在自己座標系裡的外框（公尺）。
- 拍攝建議：每個地方至少走兩趟、不同天更好（路過的人和被搬走的東西靠多趟濾掉）；留兩趟不拿來建，當考卷；轉彎放慢。

輸入資料夾長這樣（細節看 INPUT_SPEC 第 4 節）：

```
my_site/
  site.yaml          要模擬的機器人多大、光達多高、感測器怎麼裝
  map/               有機器人的地圖就給，沒有會自己畫
  runs/<一趟>/       位置、光達、照片、深度
```

## 3. 安裝

```bash
python3 -m venv .venv && .venv/bin/pip install site-twin
.venv/bin/python -m site_twin get-people-model     # 遮人用的模型，抓一次
```

- 要轉 ROS 2 錄影檔：`pip install 'site-twin[rosbag]'`。要用 MCP 工具判斷：`pip install 'site-twin[mcp]'`。
- 要檢查 SimReady 規則（資產合規性）：`pip install 'site-twin[validate]'`，再抓一次 NVIDIA 的規則：`python -m site_twin get-simready-rules`（要有 git）。
- 還沒有自己的資料、想先看整套跑一次：`python -m site_twin demo` 會下載辦公室範例（237 MB，CC BY 4.0）並建出來；跟 `build` 一樣加 `--isaac` 會多跑靜置測試和路線，`--from` 可以換別的壓縮檔。
- Python 3.12 以上。只建場景不需要 GPU，也不需要 Isaac Sim。

## 4. 一個指令建到底：build

```bash
python -m site_twin build my_site out/my_site --exam 趟X,趟Y
```

`build` 照順序把每一步跑完，手上有什麼就做到哪裡，最後告訴你還缺什麼：

| 手上有的 | 做到哪裡 |
|---|---|
| 只有光達和地圖 | 導航級 |
| 加上深度和照片 | 切出候選、挑好照片，等判斷 |
| 加上判斷（自己寫 `judgments.json`，或設好看得懂圖的模型） | 家具、場景、物件獨立性到視覺完整性六項 的檢查、報告 |
| 加上考卷（`--exam`：沒拿來建的幾趟） | 光達落差比、家具位置核對、路線的停靠點 |
| 加上 Isaac Sim（`--isaac`） | 靜置測試、路線實際走一遍 |

- 考卷至少給兩趟：前兩趟量光達落差（第一趟當考題，兩趟互比當基準），全部拿來核對家具位置。考卷不能是拿來建的那幾趟。
- **考卷挑哪幾趟很有關係。** 考題最好是跟建場景的那幾趟同一個時段拍的、場地還沒被動過：這樣量到的才是場景自己的誤差。隔幾天才考，這段時間被挪過的椅子都會算在場景頭上；尺如果也是隔好幾天的兩趟，又會把它蓋掉。報告在比值旁邊會列絕對的落差和各趟相隔幾天，要一起看。
- 不寫 `--runs` 就用考卷以外的全部。`--tops` 可以多給幾趟拿來找桌面和挑判斷用的照片，不拿來建場景（白天、椅子拉開時拍的，桌面看得比較全，照片也最清楚）。
- 模型用環境變數設：`SITE_TWIN_MODEL_URL`（到 `/v1` 為止的網址）、`SITE_TWIN_MODEL`（模型名稱）、要金鑰的再加 `SITE_TWIN_MODEL_KEY`。雲端的服務和自己機器上的 Ollama、llama.cpp、vLLM 都是這個介面。
- 它印出每一步實際下的指令，哪一步壞了可以單獨重下。做過的步驟不會重做：中途斷掉，或後來補了模型、考卷、Isaac，同一個指令再下一次就從上次停的地方接著做。`--from 步驟名` 可以指定從哪一步重來。
- 最後一關的核准（幾何準確度）要人看過報告後自己下：`python -m site_twin approve out/my_site 日期`。

辦公室從原始資料到全部檢查做完是 1 分 41 秒（43 件家具，光達落差比 0.92，路線 21 站全到），結果跟一步一步手動做的一模一樣。

下面第 5、6 節是 `build` 裡每一步各自的說明，想單獨做某一步、或想知道它在做什麼時再看。

## 5. 導航級的指令

```bash
python -m site_twin nav my_site 趟1,趟2,趟3 out/my_site --name my_site
```

- 多給幾趟比較好：多數趟都看到的才算數，路過的人和搬走的東西會被濾掉。
- 做完看 `out/my_site/site.json` 的 `checks`：格式合規性（格式）、碰撞完整性（碰撞和地圖一致）會自動檢查。
- 場景保真度 的光達落差比（場景裡的光達跟實際的差多少）也是一個指令，不用模擬器。要另外留兩趟沒拿來建的當考卷：

  ```bash
  python -m site_twin nav my_site 趟1,趟2 out/held_out            # 少用一趟建一份
  python -m site_twin lidar out/my_site out/held_out my_site 趟3 趟4   # 照趟3 的軌跡量，趟3、趟4 互比當分母
  ```

  1.5 以內算過。`out/my_site/checks/lidar_gap.png` 會畫出哪裡不一樣。

手機掃的資料座標是手機自己定的。同一個場地已經有機器人建好的場景時，先對位再建，兩邊才比得起來（INPUT_SPEC 4.8）：

```bash
python -m site_twin place my_phone_scan 趟 out/robot_site   # 會改寫 my_phone_scan，原檔留在旁邊（.before-place）
```

## 6. 完整級：程式量、人判斷

順序不能換，每一步用到前一步的結果。

```bash
S=out/my_site
python -m site_twin candidates $S                       # 1. 把沒貼著牆的東西切成一塊一塊的候選
python -m site_twin views my_site $S                    # 2. 每個候選挑三張看得最清楚的照片，人先遮掉
#   3. 看照片，把每個候選是什麼寫進 $S/judgments.json（人或 AI 判）；格式見 docs/JUDGMENTS.md
python -m site_twin cloud my_site 趟1,趟2 $S            # 4. 從深度量每個候選多高（要在第 3 步之後）
python -m site_twin pieces $S                           # 5. 判成家具的各做成一個資產
python -m site_twin assemble $S as_found                # 6. 組成場景
python -m site_twin measure $S my_site/runs/沒用過的那趟  # 7. 拿沒用來建的一趟核對每件家具的位置和大小
python -m site_twin check $S                            # 8. 檢查 完整級的七項條件
python -m site_twin report $S                           # 9. 一頁報告 $S/report.html
```

哪些步驟要人：

- **第 3 步**：程式切得出「這裡有一塊東西」，但它是椅子、桌腳還是柱子要看照片判斷。辦公室是 AI 看遮過人的照片判的，再由人抽查。
- **家具的外觀**：椅子這類形狀複雜的，從一張照片生成模型放在 `$S/looks/`；沒有的話用方塊或「桌面加桌腳」代替，碰撞一樣是對的。
- **靜置測試（物理合理性）**：場景放進 Isaac 靜置 30 秒，確認沒有東西彈開或倒下。需要 Isaac Sim，指令是 `python -m site_twin rest $S as_found --isaac …`。
- **路線（場景保真度）**：`python -m site_twin route $S patrol --run my_site 趟 --isaac …`。它在場景自己的導航地圖上規劃路徑，讓一個跟機器人一樣大的方塊照著走，停靠點取真機那一趟每 3 m 到過的地方（也可以用 `--stops "x,y;x,y"` 自己給）。每一站都到、沒碰到任何東西才算過。它問的是「場景走不走得通」，不是導航軟體好不好，所以不用 ROS、不用 Nav2。
- `--isaac` 填本機 Isaac Sim 的 `python.sh`，或 `docker:容器名`（Isaac 在容器的 `/isaac-sim`）；也可以設環境變數 `SITE_TWIN_ISAAC`。
- **核准（幾何準確度）**：人看過核對結果後 `python -m site_twin approve $S 日期`。

## 7. 外觀和會動的家具（可以不做）

做到第 5 步，場景已經能用：碰撞、光達、導航都對，只是每樣東西是一個色塊。想要看起來像那個地方，再做下面兩件。這兩件只改「看到的樣子」，量到的位置、尺寸、碰撞體都不動。

**場地的材質**：在 `out/my_site/looks/site.json` 寫每一類是什麼做的，貼圖檔放同一個資料夾，然後重跑 `pieces` 和 `assemble`。沒寫的照舊是色塊。

```json
{
 "floor":  {"texture": "carpet.png", "metres": 1.0},
 "floors": [{"within": [0, 13.6, 11, 19.1], "texture": "plank.png", "metres": 1.2}],
 "wall":   {"texture": "paint.png", "normal": "paint_normal.png", "metres": 1.0, "skirting": {"high": 0.08, "rgb": [0.12, 0.12, 0.13]}},
 "glass_wall": {"opacity": 0.12, "roughness": 0.03,
                "frame": {"rail": 0.06, "post": 0.05, "every": 1.2, "rgb": [0.04, 0.04, 0.045]}},
 "kinds":  {"table": {"top": {"texture": "oak.png", "metres": 1.2}, "legs": {"rgb": [0.93, 0.93, 0.92]}}}
}
```

- `metres`：貼圖鋪多大重複一次。貼圖要做成無縫的，只放顏色和紋理，不要有陰影和反光。
- `floors`：地板不只一種時，一塊一塊矩形寫。
- `normal`：法線貼圖，照貼圖同樣的大小鋪，讓表面在光下有細微起伏。`tools/look_paint.py` 會產生牆面的滾筒漆（`paint.png`、`paint_normal.png`）。

**家具的形狀**：一件家具可以掛一個「外觀」（`looks/名字/`），判斷檔裡那一筆加 `"look": "名字"`。外觀可以是從照片生成的模型。兩個工具（都用 Blender 跑）：

- `tools/look_from_glb.py`：把生成的模型擺正、縮到指定高度。
- `tools/look_parts.py`：把一張椅子的模型照部位分開，各給一個材質。

生成的形狀套上去之前先量一下：上半部的中心有沒有在腳的中心正上方、該一樣寬的兩邊是不是一樣寬。從地面近拍的照片生成出來的東西會是歪的。

**會動的家具**：外觀如果另外切成了幾塊、定義了關節（`tools/chair_bodies.py` 是辦公椅的做法：輪子、座位、椅背、扶手），組場景時可以選哪些家具用會動的版本。在給 `assemble --moves` 的檔案裡寫：

```json
{"moves": [], "moving": {"within": [0, 6.3, 10.2, 10.5]}}
```

- `"moving"` 可以是 `"all"`、一個範圍，或 `{"pieces": ["名字", ...]}`。沒寫就全部是一整塊。
- 會動的版本用的是家具真實的大小，所以組場景時會把它挪到不卡住別的東西的最近位置，挪了多少寫在 `scene.json`。
- 兩種怎麼選：要光達最像真的，用一整塊的；要家具能被推、能調，用會動的。

### 類別的尺寸

辦公椅、高腳椅、門扇這三種，有些尺寸不是量出來的，是照類別給的（椅面多寬、高腳椅多高、門多高）。你的場地不一樣的話，在場地資料夾放一個 `classes.json`，只寫要改的：

```json
{"chair": {"seat_m": 0.45}, "stool": {"seat_high_m": 0.65, "side_m": 0.36}, "door": {"high_m": 2.0}}
```

可以改的項目和預設值在 `site_twin/piece.py` 的 `CHAIR`、`DOOR` 和 `site_twin/inventory.py` 的 `STOOL`。寫了不存在的項目會直接報錯。

## 8. 資料要多少

辦公室的實際數字，當參考：

- 範圍約 11 m × 18 m，機器人自己拍了 3 趟加 1 趟巡檢，另外留 3 趟當考卷。
- 照片：建場景的 4 趟約 3.3 萬張，加上補拍的 3 趟共約 6.3 萬張；實際拿來判斷的是 238 張。多拍是為了每件家具都有幾個角度。
- 建一次（不含 Isaac 的測試）幾分鐘。

## 9. 已知的限制

- **玻璃**：光達和手機光達都會穿過去或量錯，玻璃牆要靠照片判。
- **桌子底下、椅子後面**：矮的機器人看不到桌面，高的看不到桌下。兩種高度的資料一起用最好。
- **沒拍到的地方不會憑空出現**：場景只包含感測器看到的；看不到的牆段會標成「沒判」，不會假裝有。
- **位置的準度靠來源**：機器人有自己的定位；手機的位置會慢慢漂，範圍大了要分段掃。
- **材質**：要自己準備貼圖、自己寫每一類是什麼做的（第 7 節）；不會從照片自動貼。

## 10. 量別人建的場景

場景不是 site-twin 建的也可以量：給一份 USD 和一個來源資料夾裡的兩趟真機資料。不用開模擬器。

```bash
python -m site_twin measure-scene 場景.usd my_site 趟A 趟B --picture gap.png
```

它回報三件事：

- **格式合規性**：單位是不是公尺、是不是 z 軸朝上、有沒有預設的 prim。不合也照樣量，程式會照場景自己寫的單位和軸換算。
- **碰撞完整性**：每個網格有沒有碰撞、有沒有類別標籤。整份場景都沒有設碰撞的話，當成每個網格都擋得住。
- **場景保真度**：機器人照趟 A 的路線在這個場景裡會掃到什麼，跟趟 A 真的掃到的差多少，除以趟 A 和趟 B 兩趟真機之間的差。1.5 以下算過。`gap.png` 上灰色是兩邊都有、紅色只有場景有、藍色只有現場有。

要注意：

- 場景要站在機器人地圖的座標上。不是的話用 `--placed=x,y,yaw` 說它的原點在地圖的哪裡、轉了多少（公尺、弧度）；或是用 `--placed fit` 讓程式自己對：把那一趟光達掃到的東西疊到場景上（一間辦公室約兩分鐘，會報對上幾成、轉到別的方向最多幾成）。位置沒對上的話落差比會是十幾。自動對位準到兩公分左右，這麼一點差距會讓比值變動百分之幾。
- 趟 A 不能是拿來建這個場景的那一趟，不然是拿考卷當課本。程式沒辦法知道，要自己把關。
- 網格、立方體、圓柱、膠囊、圓錐、球都會被掃到。其他種類的形狀不會，報告會寫有幾個。
- 走路線的測試不在這個指令裡。

