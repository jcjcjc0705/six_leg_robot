# six_leg_robot 系統架構

最後更新：2026-11-18
狀態：規劃階段。機構暫定為舊 repo 的 `test_six_leg/test04_description`，之後可能小改。5.6 的接線和 CAN ID 依照它的肢和關節命名，其他部分不依賴特定的機構尺寸或關節命名。

## 1. 機器人概述

- 六肢的輪腿機器人。前兩肢末端有夾爪，另外四肢末端是輪子。
- 機構上下對稱，可以翻面運作。不管哪一面朝上，有夾爪的那一端永遠是前面。
- 目標功能：平衡、行走、爬樓梯、導航、避障。
- 關節馬達用 MIT 模式控制，控制策略以強化學習（RL）為主。

## 2. 設計原則

1. **模擬器只當物理引擎。** Isaac 只算剛體動力學（重力、科氏力和離心力、慣性耦合、關節約束）和碰撞、接觸。馬達、減速機、皮帶和關節內部的摩擦全部在 Isaac 外面計算，經 ROS 以關節扭矩送進去（見 5.2）。例外只有轉子慣量（見 5.4）。Isaac 裡只有固定的接收端，也就是場景裡的 ROS graph，不含任何模型。
2. **參數只有一個來源。** 所有參數放在這個 repo 的設定檔和模型包。場景檔需要的值（轉子慣量、接觸參數）由 `sim_isaac/make_scene.py` 從這些來源寫入，不在場景檔裡手改。
3. **層與層之間用固定的介面連接。** 每一層可以單獨更換，例如把模擬換成實機、把理想馬達模型換成學習出來的模型。
4. **RL 的輸入盡量少。** 只有高頻率、有接觸、難建模的部分交給 RL，其餘用現成的演算法和流程控制。
5. **Isaac 由人開啟、按 Play，執行時不跑任何 Isaac 腳本。** 一次性的模擬設定存在場景檔裡；需要一步一步推進時，也從 ROS 那一邊控制（見 6.1）。
6. **模型由資料決定，一版固定一版。** 動態模型分成馬達模型和整機模型（見 5.2）：先在測試架上把馬達模型做準、固定，再用它辨識整機。摩擦、效率這些不逐一量、不寫死，由實驗資料學出（見 5.3、6.5）。RL 訓練時兩個模型都固定；模擬跟實機夠接近、滿意了才訓練，實機表現不好、懷疑模型不準時，再回來調、出新的一版（見 8.2）。
7. **機器人自己就能跑，不需要桌機。** 所有執行時的演算法和模型（policy、狀態估測、地形感知、導航、任務流程、安全層、翻面對應）都在 AIPC 上跑，AIPC 和桌機各有一份，兩邊都能單獨運作，不依賴對方。桌機只用來開 Isaac 看模擬的結果、跑訓練。兩台只有在虛實對照（5.7、6.4），以及訓練要搬資料、送新模型時才通訊。所以每一步都要跑的、只跟模擬有關的東西（等指令節點、馬達和 IMU 模型節點、跟著物理步跑的 policy）都只在桌機；模型以檔案（ONNX、模型包）放到 AIPC。

## 3. 分層總覽

```
任務流程          模式切換、任務順序
    │ 目標點、模式
導航              全域路徑、區域避障
    │ 速度指令 (vx, vy, 轉向)
動作選擇          演算法：現在要做哪個動作、用哪個 policy
    │ 選中的 policy、速度指令
運動 policy (RL)  每種動作一個 policy：直走、轉彎、爬樓梯、起身……
    │ MIT 指令（正立編號）
翻面對應層        正立編號 ↔ 實際的關節和感測器
    │ MIT 指令（實際編號）
機器人層          ros2_control：實機或 Isaac Sim，以 hardware 參數切換；Isaac Lab 不經過 ROS
```

任務流程到翻面對應層是功能層，執行時 bind mount 進機器人 image；機器人層就是機器人 image 本身，只讀寫硬體，不含任何功能（見第 11 節）。

旁邊有三個模組，供應資訊給上面各層：

| 模組 | 輸出 |
|---|---|
| 狀態估測 | 機身姿態、速度、在地圖上的位置 |
| 地形感知 | 機器人周圍的高程圖 |
| 安全層 | 限制速度，或強制進入阻尼模式 |

各層採用的做法：

| 類型 | 適合的問題 | 用在哪一層 |
|---|---|---|
| RL | 高頻率、有接觸、動力學難建模 | 運動 policy：每種動作各訓練一個 |
| 演算法 | 幾何、估測、規劃，已有成熟解法 | 狀態估測、地形感知、導航 |
| 流程控制 | 離散的判斷和規則 | 任務流程、動作選擇、翻面對應、安全層 |

**決定做什麼的不是模型。** RL 只負責「把一個動作做好」：直走、轉彎、爬樓梯、起身，每種動作訓練一個 policy。現在要做哪個動作，由動作選擇用演算法決定，依據是速度指令、地形感知（例如偵測到樓梯）、翻面對應的狀態（正立、倒立、過渡）和安全層，不經過任何學出來的模型。這樣每個 policy 可以單獨訓練、單獨驗證、單獨換版本，切換的規則也看得懂、調得動。

## 4. 介面

### 4.1 MIT 指令（運動 policy 到馬達層）

每個關節五個量：目標角度 q*、目標角速度 q̇*、kp、kd、前饋扭矩 τ_ff。馬達依下式出力：

```
τ = kp·(q* − q) + kd·(q̇* − q̇) + τ_ff，再截在扭矩上限
```

- 單位一律用關節端的 SI 單位（rad、rad/s、N·m）。換算成馬達端的值只在兩個地方做：實機的硬體 plugin（URDF 的 `SimpleTransmission`），和模擬裡馬達模型的入口（5.2）。兩邊用同一組減速比：皮帶關節是 60/14，其他是 1。
- 在 ROS 上用 `mit_msgs/MitCommand`（ros2_control_image 提供）送到每肢的 `mit_controller_<肢>`，它每個週期把五個量寫進馬達的 command interface。超過 0.5 s 沒有新指令就切到阻尼（kp 0、kd 1）。每肢一個 controller，一肢的硬體失聯只停那一肢。

### 4.2 速度指令（導航到運動 policy）

前進速度、側移速度、轉向角速度。手動控制（之後的鍵盤 UI，5.7）送的也是這個，所以導航還沒完成時可以先手動測試行走。

### 4.3 高程取樣（地形感知到運動 policy）

機器人周圍固定格點上的地面高度，以機身座標表示。這個格式跟感測器無關：模擬裡對地形打射線取得，實機由深度資料建高程圖後取樣。

### 4.4 頻率

| 項目 | 頻率 |
|---|---|
| 物理步、馬達模型 | 200 Hz |
| 運動 policy | 50 Hz |
| 實機 controller_manager（CAN 指令） | 100 Hz |

物理步選 200 Hz 的原因：馬達行為在 Isaac 外面計算時，只能用每一步開始時的狀態（顯式），扭矩在整個物理步內固定不變。步長太大時，這樣的計算會不穩定，所以物理步必須夠小。具體條件是 Kd × 步長 ÷ J < 2，J 包含 armature 和連桿慣量。以 Kp 100、Kd 5 為例，J 為 0.06 kg·m² 時，50 Hz 在 Kd 隨機化到 6.5 就會發散，200 Hz 則有足夠餘裕。另外，模擬的馬達模型要模仿的是驅動器內部的 PD，不是 CAN：實機的 PD 在驅動器裡以很高的頻率計算，跟 CAN 的頻率無關。

實機 CAN 選 100 Hz 的原因：MIT 的 PD 在驅動器裡計算，CAN 只負責送目標和讀回授，不需要跟物理步一樣快。controller_manager 以 100 Hz 呼叫各硬體 plugin：`write()` 每顆馬達送一幀、不等回覆，回授由 USB2CAN 的接收執行緒收好，`read()` 取最新一筆；policy 每 20 ms 取最新的狀態，算出的目標在下一個週期送出。測試台（2 顆 10010 加 1 個輪子）在 100–1000 Hz 都沒有 overrun，提高頻率只受匯流排負載限制。觀測的延遲最多約一個 CAN 週期（10 ms），訓練時延遲的隨機化要涵蓋這個範圍。

CAN 匯流排的負載：每顆 DM 每個週期 2 幀（指令和回授），輪子約 2 幀，夾爪每秒最多 10 幀，可以忽略；1 Mbps 下每幀約 0.12 ms。每一肢一條匯流排（見 5.6），一肢 4 顆 DM 加末端約 10 幀，100 Hz 時約 12%，200 Hz 也只有約 24%。負載要留在 50–60% 以下，因為讀參數、心跳和錯誤重送也會佔用。達妙 USB2CAN 實測每秒 6000 幀（約 70%）都能收到；匯流排滿載時，多出來的幀會直接被丟掉，不會回報錯誤，所以硬體 plugin 自己檢查每顆馬達的回授有沒有逾時（DM、輪子、夾爪都是 1 s），逾時就讓 controller_manager 停掉那個 component。轉接器在流量大時，回授會一批批延遲才送到：一肢 4 顆 DM 加夾爪時，每秒好幾次 40–60 ms，偶爾超過 100 ms，流量越大越多。這跟 CAN 線、終端電阻、USB 孔都無關（2026-12-01，左手的轉接器，一顆一顆、停掉同一個 USB 控制器上的 ToF 和 LiDAR 比較過）。DM 原本的 0.1 s 會把它誤判成斷線，所以 DM、輪子、夾爪都改成 1 s。另一個實測限制：同一個 USB2CAN 上一次連送多幀給 OID 輪子驅動器、同時又有 DM 的流量時，轉接器會進入慢速模式（約 150 幀/秒、回覆每 48 ms 一批），要斷電才恢復；輪子的 plugin 因此每個週期只送一幀，轉速約 50 Hz 更新、位置約 12.5 Hz。

### 4.5 ROS 慣例

- ROS 2 Jazzy。
- ROS domain 不寫進 `~/.bashrc`，寫在 `docker/robot.env`，兩台電腦的設定一樣。實機和模擬各用一個，平常互相看不到（設計原則 7、5.7）：
  - `ROBOT_DOMAIN_ID`：實機那份 stack（`robot.sh`、`mock.sh`），空白時是 1。
  - `SIM_DOMAIN_ID`：模擬那份（`isaac.sh`、`sim.sh`、`both.sh`）和 Isaac 的場景（`make_scene.py` 預設讀它寫進場景檔），空白時是 2。
  - 每個 script 一開始照這兩個設定 `ROS_DOMAIN_ID`，並設好自己的 `FASTDDS_BUILTIN_TRANSPORTS`（見下），終端機裡留著的（別的 ROS 專案、開 Isaac 時設的）不會用到。`robot.env` 的名稱刻意不叫 `ROS_DOMAIN_ID`，所以只有寫明 `ROBOT_DOMAIN_ID=…` 才會換掉。
- 虛實對照時由 `experiment pair` 把兩個 domain 接起來（5.7）。兩台電腦之間 multicast 被擋時，用 `ROS_STATIC_PEERS`（`docker/robot.env`，兩台的 IP 以 `;` 分隔）。
- Isaac Sim 在 host 以一般使用者執行，機器人在 container 裡以 root 執行，兩者之間 Fast DDS 的 shared memory 傳不了資料（找得到彼此但收不到）。所以會跟 Isaac 溝通的 container（`isaac.sh`、`sim.sh` 和 `both.sh` 的 sim、`dev.sh`）設 `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`；只要一邊只用 UDP 就夠，Isaac 維持預設。不設 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`，它會擋掉 host 和 container 之間的通訊。

## 5. 馬達層

### 5.1 三種後端

運動 policy 和上層不變，只換後面接的東西：

| | Isaac Sim | Isaac Lab | 實機 |
|---|---|---|---|
| 用途 | 設計檢查、檢查 ROS 介面、整合測試 | 驗證馬達模型、訓練和驗證 RL | — |
| 控制器 | ROS 節點 | 行程內直接呼叫 | ROS 節點 |
| MIT 指令變成扭矩 | 馬達模型和整機模型的傳動部分，在一個 ROS 節點裡 | 同一份模型（行程內） | 真的馬達，由 ros2_control 的硬體 plugin（`damiao_hardware`）送出 |
| 物理 | PhysX，200 Hz | PhysX，200 Hz | 真實世界 |

實機和 Isaac Sim 都是 ros2_control 的硬體 plugin，由 bringup 的 `hardware` 參數切換（`real` / `isaac` / `mock`），controller 和上層不變。Isaac Sim 的 plugin（`robot_image/hardware/sim/isaac_sim_hardware`）透過 Isaac 的 ROS 2 graph 溝通：`/isaac/joint_command`（q*、q̇*、τ_ff）、`/isaac/joint_gains`（kp、kd、上限）、`/isaac/joint_states`；即時場景（`scene.usda`）的 MIT PD 在 PhysX drive 裡算（和 six_leg_test 一樣）；`scene_gate.usda` 是扭矩模式，扭矩由 `isaac_sim_hardware` 的馬達模型節點在外面算（5.2），以等指令節點執行（6.1）。`mock` 不接任何東西，用來測功能程式的介面。實機和 Isaac Sim 也可以同時跑，同一份指令兩邊一起送，見 5.7。

Isaac Sim 後端的資料流：

```
控制器 ──MIT（關節端）──▶ 換成馬達端 ──▶ 馬達模型 ──輸出軸扭矩──▶ 傳動（整機模型）──關節扭矩、阻尼──▶ Isaac Sim
   ▲                                                                                             │
   └──────────────── 關節狀態（跟實機量到的是同一個量，見 6.5）、IMU ◀────────────────────────────┘
```

馬達模型扮演實機上「CAN 節點加馬達」的角色；皮帶這類輸出軸之後的傳動，屬於整機模型（6.5）。

### 5.2 馬達模型和整機模型

動態模型分成兩個，分界在 DM 的輸出軸（皮帶關節就是小皮帶輪裝的地方）：

| | 馬達模型 | 整機模型（6.5） |
|---|---|---|
| 範圍 | DM 的馬達和內建的減速箱，到輸出軸為止 | 輸出軸之後的一切：皮帶傳動、關節軸承、連桿、質量分佈、接觸 |
| 回答的問題 | 馬達目前的狀態加上 MIT 指令，輸出軸會出多少扭矩；在測試架上給定外部扭矩時，速度和位置怎麼變 | 機器人目前的姿勢和狀態，加上每顆馬達輸出的扭矩，整機會怎麼動 |
| 單位 | 馬達端（輸出軸的角度、扭矩、kp、kd） | 關節端 |
| 資料 | 測試架（第 7 節） | 組好的機器人（7.5），馬達模型固定不動 |
| 順序 | 先做；準確到標準（13）後固定成一版 | 用固定的馬達模型訓練 |

兩個模型都在 Isaac 外面（設計原則 1），各自管理版本。外部扭矩只有在測試架上量得到；裝到機器人上後，馬達受的外部扭矩就是傳動的反作用力，事先不知道。所以在模擬裡，馬達模型只提供扭矩和轉子慣量，速度和位置的變化由 Isaac 把馬達和整機一起解。

馬達模型的介面固定：輸入 MIT 指令（馬達端）和馬達的狀態（q、q̇、溫度），輸出兩個量：

- **扭矩**：輸出軸的扭矩。經整機模型的傳動部分換成關節扭矩，送到 drive 的 effort。顯式，在整個物理步內固定。
- **阻尼**：減速箱的黏滯摩擦和近似的靜摩擦。同樣經傳動部分換到關節端（乘 N²），跟整機模型自己的阻尼相加，送到 drive 的 damping。隱式，由 PhysX 在求解時一起算：低速時給大阻尼，關節就接近卡住。阻尼在求解器裡算，數值再大也穩；同樣的效果如果放在顯式扭矩裡，速度在 0 附近正負翻轉時關節會抖。扭矩模式下 drive 的 stiffness 是 0，阻尼這個欄位剛好空著，經現有的 `/isaac/joint_gains` 送進去，不需要新的接收端。

摩擦和效率不逐一量、不寫死，由資料學出：馬達的部分用測試架的資料（5.3），整機的部分用機器人上的資料（6.5、7.5）。

馬達模型的內容分兩個階段：

| 階段 | 內容 |
|---|---|
| 馬達到貨前 | 理想 MIT 公式，加上扭矩上限和扭矩-轉速限制 |
| 馬達到貨後 | 用測試架資料訓練的串接式神經狀態空間模型（cascaded NSSM） |

理想模型不含摩擦和各種損失，用它做的設計檢查結果會偏樂觀。

**馬達模型輸出扭矩、運動交給物理引擎，而不是直接預測馬達的位置和速度。** 這有實驗根據：isaac_motor_control 的 cascaded NSSM 是直接預測運動的，多接一節連桿時，馬達那一級的 pos_motor R² 從 99.99% 掉到 95.85%、vel_motor 從 99.98% 掉到 97.13%（dynamic model 簡報 p.44）。原因是馬達受到的反作用力變了，模型卻看不到。輸出扭矩的話，反作用力由物理引擎算，關節變多不影響馬達模型。

**輪子也有馬達模型**（OID-MINI-CAN 加輪轂馬達，速度模式）。Isaac 的速度驅動一個 frame 就到達目標轉速；實體輪子則有延遲、加速斜坡、停車時的指數衰減，轉角處也是圓的。做法照dynamic model 簡報 p.99–102：
- 把輪子架空，對模擬和實體送同一串速度指令。
- 用網格搜尋擬合這幾個參數，取 RMS 誤差最小的組合。
- 寫成模型節點，放在控制器和 Isaac 之間。

參數在 `actuators.yaml` 的 `wheels`：延遲、加速斜坡、速度迴路的 kd、扭矩上限 `torque_limit`（現在是暫定值，上限用 URDF 的 effort 2.5 N·m）。扭矩上限只在模型裡限：PhysX 的關節力上限只管 drive，不會限制從外面寫進去的扭矩（12，2026-11-24）。

### 5.3 Cascaded NSSM

每一種致動器（10010、4310）訓練一個模型，步長 5 ms，單位用馬達端。

```
輸入 u = [q*−q, q̇*−q̇, q̇, q, kp, kd, τ_ff, τ_MIT, 溫度]
u ──▶ [A 段] ──▶ 電流換算的扭矩 ──(不回傳梯度)──┐
│                                               ├──▶ [B 段] ──▶ 輸出扭矩
└───────────────────────────────────────────────┘
```

| 段 | 學的內容 | 標準答案 |
|---|---|---|
| A | 指令到馬達電流的關係：電流限制、高轉速時扭矩下降、延遲 | 馬達回授的電流換算扭矩 |
| B | 電流到輸出軸的關係：減速箱的摩擦和效率、比例誤差 | 測試架的扭矩計讀值 |

- τ_MIT 是先用 MIT 公式算好的理想扭矩，當成一個輸入，網路只需要學它跟實際值的差。
- q、溫度的用途：q 表示齒輪和磁極造成、隨角度變化的扭矩波動；溫度會改變線圈電阻和磁鐵強度。
- 有兩個跟加速度有關的參數跟網路一起訓練：轉子慣量 J，以及步內反應比例（見 5.4）。
  訓練時：預測的扭矩計讀值 = B 段輸出 − (J + 步內比例 × R) × 角加速度，
  其中 R = kd·dt/2 + kp·dt²/6。
- 分成兩段的原因：實機上沒有扭矩計，但仍有馬達回授。A 段的預測可以跟實際回授比對，差距變大代表馬達進入模型沒學過的狀況。
- B 段除了扭矩，也輸出 5.2 的阻尼。
- 只用測試架的資料訓練。準確到標準（13）後固定成一版；之後機器人上的資料只拿來訓練整機模型，不回頭修改馬達模型。
- **延遲是一個單獨的參數**（純延遲，以 5 ms 為單位），不讓網路自己學。
  - **為什麼：** 網路學到的延遲只適用於訓練時那條資料路徑。isaac_motor_control 用延遲 1 tick 和 10 tick 的資料各訓練一個模型、交叉測試：延遲一致時 vel_joint1 的 R² 是 99.91% 和 87.69%，不一致時掉到 5.73% 和 −62.12%（dynamic model 簡報 p.52）。
  - **好處：** 測試架、Isaac Sim、Isaac Lab、實機的傳輸延遲各不相同。延遲是單獨的參數時，換地方只要改這個數字。
  - **範圍：** 這個參數只代表馬達本身的延遲（CAN 加上驅動器）。模擬那邊的管線不能再多出延遲（6.1、6.4）。
- 裝上機器人後，A 段是判斷馬達模型還有沒有效的依據：把實機錄下的指令和狀態餵進 A 段，跟實機的電流回授比。差距變大，代表馬達進入了模型沒學過的狀況，要回測試架補資料（6.4）。

### 5.4 轉子慣量（armature）

馬達轉子的慣量換算到關節端的值，約等於 轉子慣量 × 減速比²。它是機構的質量性質，必須由物理引擎放進質量裡一起解；在外面用扭矩模擬它，輕的關節會發散。所以它是唯一進 Isaac 的馬達參數，每個關節一個數字。

減速比是 DM 內建的 10:1，皮帶關節再乘上 60/14，所以皮帶關節是 轉子慣量 ×（10 × 60/14）²，約是直驅關節的 18 倍。這些關節的等效慣量大部分來自轉子，外面顯式算扭矩時比較穩；但 J 錯一點，到關節端也被放大 18 倍，所以皮帶關節特別要求馬達模型準確。小皮帶輪的慣量跟著馬達轉，同樣乘上 (60/14)² 加進來。

實際設進模擬器的 armature 還要加上一項：

```
armature = 轉子慣量 + 步內比例 × (kd·dt/2 + kp·dt²/6)
```

驅動器的 PD 迴路比物理步快得多，一步之內速度一變它就跟著反應；模擬器裡扭矩卻是在一步開始時算好、整步不變。兩者的差正比於這一步的加速度，所以等效成一份慣量。步內比例介於 0 和 1 之間：沒有延遲的理想驅動器是 1，電流環的延遲會讓它變小。這一項跟該關節的 kp、kd 和物理步長有關。

上式的 kp、kd 用關節端的值。轉子慣量由 `sim_isaac/make_scene.py --gate` 寫進場景檔（`physxJoint:armature`），不需要 Isaac 腳本：
- 轉子慣量和步內比例來自馬達模型包。
- 皮帶比、名目 kp 和 kd 來自 `robot/config/actuators.yaml`。之後小皮帶輪的慣量來自整機模型。
- 換到關節端是「減速比² × 轉子慣量 + 步內比例 ×（kd·dt/2 + kp·dt²/6）」，用的是關節端的 kp、kd。減速比在步內那一項會抵消。
- 輪子只有它速度迴路的步內項（kd·dt/2）。
- 目前的值：J1 0.0819、皮帶關節 1.318（其中 0.069 ×（60/14）² = 1.267）、J4 0.00379（4310 的 0.0025 加上步內項 0.00129）、輪子 0.0025 kg·m²。10010、4310 的轉子慣量是 I_BW 2000 下從指令看的值（5.5）。Isaac 裡皮帶當成不會伸長，轉子慣量直接放在關節上；皮帶的彈性和背隙在 6.5 處理。上式跟 kp、kd 有關，增益在執行中改變時（例如站起時把 kp 慢慢加上去），轉子慣量要跟著更新，得在執行中經 ROS 送進 Isaac；PhysX 能不能在模擬中即時套用新的值，還沒驗證（13）。

### 5.5 馬達模型包

訓練匯出的結果包含：NSSM 權重、輸入輸出的正規化參數、轉子慣量、步內比例、延遲（5.3）。這些必須成對使用，一起管理版本。Isaac Sim 和 Isaac Lab 的 `armature` 都由這個包依關節的 kp、kd 算出。理想致動器也匯出成同樣格式的包，介面相同，可以直接互換。

每一版有編號。整機模型另有自己的版本（6.5）。模擬執行時，馬達模型節點公告它用的每個模型包和 `model.onnx` 的 sha256，每次錄製都記下來（6.4）。

- **兩種執行方式，模型只定義一次（PyTorch）：**
  - Isaac Lab 直接載入包（`actuator_model/package.py`）。
  - Isaac Sim 的馬達模型節點用 `model.onnx`。它是 `python -m actuator_model.export_onnx` 從包匯出的單步模型：輸入 MIT 指令、狀態和隱藏狀態，輸出扭矩和新的隱藏狀態，以關節為批次。包的 J、步內比例、dt、延遲寫在 ONNX 的 metadata 裡。匯出時會跟 PyTorch 比對：理想模型誤差 0，NSSM 最大 1.1×10⁻⁵。
  - 所以機器人 image 不需要 PyTorch，只要 onnxruntime。
- **馬達到貨、模型訓練好以前用理想模型包：** `dm10010-ideal`、`dm4310-ideal`（`python -m actuator_model.ideal`），數字取自規格書：
  - DM-J10010-2EC：額定 40 N·m、額定轉速 10.47 rad/s、空載 15.7 rad/s，轉子慣量 0.069 kg·m²：I_BW 2000（5.6）下從指令看的值，測試台三顆的前饋脈衝是 0.068–0.070（12，2026-11-24）。驅動器在加速時少給扭矩，看起來比轉子本身重；轉子本身是驅動器辨識的 0.0502–0.0523（test04 是 0.0512）。
  - DM-J4310-2EC 24 V：額定 3 N·m、12.57 rad/s、20.9 rad/s，轉子慣量 0.0025 kg·m²：同上，前饋脈衝 0.0025–0.00255；轉子本身是驅動器辨識的 0.00184。
  - 扭矩上限用的是額定值，沒有模擬峰值扭矩。每個 RL policy 記下訓練時用的馬達模型包和整機模型的版本；比對模擬和實機時也用同樣的版本（6.4、8.2）。
- **假設的模型包**（`python -m actuator_model.hypotheses`），給測試 policy 對馬達模型的容忍度用（12，2026-11-24）。拿來訓練的兩組：
  - `-slow`：驅動器比量到的慢。轉子慣量用 I_BW 1000 下的值（× 1.75 / 1.35），再加 10 ms（2 步）自己的延遲。
  - `-lossy`：測試台量到的減速箱摩擦（10010：靜止 1.8 N·m 的 Stribeck 曲線，5 rad/s 約 1.0、15 rad/s 約 1.9 N·m；4310 照額定扭矩比例縮小），扭矩和轉速少 15%。
  - 另外四組只拿來跑、不拿來訓練（held out），看 policy 遇到訓練範圍外的馬達會怎樣（12，2026-11-25）：
    - `-worst`：slow 和 lossy 疊在一起（各自都訓練過，沒有一起出現過）。
    - `-late`：ideal 加 20 ms（4 步）自己的延遲，加上控制迴圈共 40 ms。
    - `-weak`：扭矩和轉速少 30%，摩擦是測試台的 1.5 倍。
    - `-extreme`：weak 的扭矩和摩擦、late 的延遲，轉子慣量 1.6 倍。
  - Isaac Lab 用 `robot_cfg(motor_set=...)` 或步態任務名稱裡的 `Ideal`、`Slow`、`Lossy` 選；held-out 的四組（`Worst`、`Late`、`Weak`、`Extreme`）只有 `…-Play-v0`。

### 5.6 實機的接線和 CAN ID

每一肢有四個關節和一個末端裝置。關節編號 J1–J4 照 URDF 的關節鏈，以左前腳為例：`base_leg_lf` 是 J1，`leg_lf1_lf2` 是 J2，`leg_lf2_lf3` 是 J3，`leg_lf3_lf4` 是 J4。

| | J1 yaw、J2 pitch、J3 pitch | J4 | 末端 |
|---|---|---|---|
| 腳 ×4（lf、lr、rf、rr） | DM-J10010-2EC | DM-J4310-2EC V1.1（roll） | 4 吋輪轂馬達，由 OID-MINI-CAN 驅動 |
| 手 ×2（arm_l、arm_r） | DM-J10010-2EC | DM-J4310-2EC V1.1（手腕 pitch） | WHEELTEC MS42DC 夾爪 |

#### 一肢一條線

每一肢從身體拉一束線（電源加 CAN）到末端，有自己的 CAN 匯流排和 USB2CAN。6 個 USB2CAN 接在同一個 Multi-TT hub 上，hub 接 AIPC 的 USB 2.0 孔；感測器另外接一個 hub（10）。

| | 電源（並聯） | CAN（串成一條） |
|---|---|---|
| 腳 | 48 V：電池 – 輪子驅動 – J1 – J2 – J3；24 V：身體的 48→24 V（左右各一）– J4 | AIPC – hub – USB2CAN – 輪子驅動 – J1 – J2 – J3 – J4 |
| 手 | 48 V：電池 – J1 – J2 – J3；24 V：身體的 48→24 V – J4；12 V：身體的 48→12 V – 夾爪 | AIPC – hub – USB2CAN – J1 – J2 – J3 – J4 – 夾爪 |

選擇一肢一條的原因：

- 負載低：一肢每週期約 10 幀，100 Hz 約 12%（見 4.4）。
- 線從身體直接走到末端，不用走出去再繞回來。
- 一肢的線斷了，其他肢照常運作。

接線規則：

- 電源是一條主線，在每個裝置旁分出去。CAN 從一個裝置串到下一個；必須 T 接時，分支在 1 Mbps 下不超過 30 cm。
- 終端電阻兩顆：USB2CAN（板上開關）和 J3 的 10010。每顆 10010 都內建 120 Ω，J1、J2 的要關掉；4310、夾爪和輪子驅動都沒有內建，所以遠端的終端放在最後一顆 10010。
  - 10010 的終端是驅動板邊緣的一個小撥動開關，在電源頭（XT60）正下方、外殼開口裡，用塑膠的工具撥，斷電時做。開關上看不出哪一邊是開：斷電、拔掉 CAN 線，單顆量 GH1.25 的 CAN_H 對 CAN_L，約 120 Ω 是開，開路（kΩ 以上）是關。
  - J3 之後到末端的線沒有終端：腳是 J3 的馬達到 J4，約 0.3–0.4 m；手再加上 J4 到夾爪，約 0.5–0.6 m（J3 的馬達在前一節連桿裡、離 J3 軸 107 mm）。CAN 標準在 1 Mbps 下要這段不超過 30 cm；一肢整條約 2 m，訊號跑一趟約 10 ns，一個 bit 1000 ns，反射在取樣點之前就消失了，預期沒問題，要在機器人上驗證（13）。
  - 驗證不過時，J3 的關掉，在末端外接 120 Ω：腳是在 J4 空著的 XT30(2+2) 口插一顆只在 CAN_H、CAN_L 之間焊 120 Ω 的插頭（電源兩根不接，做完量正極對 CAN_H、CAN_L 都開路）；手是焊在夾爪那端。
  - 斷電時量 CAN_H 對 CAN_L，應約 60 Ω。約 120 Ω 表示少一顆，40 Ω 以下表示 J1 或 J2 也開著終端。
- CAN 線用跟電源不同的顏色，兩條絞在一起。
- 10010 的 CAN 是獨立的 GH1.25；4310 的 CAN 則在 XT30(2+2) 的兩根小針上，要自己做線把電源和 CAN 併進同一顆接頭。做完量正極對 CAN_H、正極對 CAN_L，都必須開路。接錯一次，電源電壓會打進 CAN，整條匯流排的收發器會一起燒掉。
- 手臂的夾爪從 4310 第二個 XT30(2+2) 口只接出 CAN（GND、CAN_H、CAN_L），那個口的兩根電源不接：它帶著 4310 的 24 V，4310 回生時會被推高，夾爪最高只能 25 V。夾爪的電源走身體的 48→12 V 拉出來的 12 V（下面的電壓）。
- 輪子驅動放在身體，所以輪轂馬達的三相線和霍爾線要穿過 J1–J4，包括行程 ±180° 的 J4。
- hub 要選 Multi-TT 的。USB2CAN 是 USB CDC 裝置，如果是 full-speed（12 Mbps，用 `lsusb -t` 確認），Single-TT 的 hub 讓 6 個共用一條 12 Mbps：100 Hz 時每秒約 12,000 個封包，接近上限，延遲會變大、會掉幀。Multi-TT 的 hub 每個孔各有一條（`lsusb -v` 看到 `TT per port`）。
- hub 是單一故障點，一斷就 6 肢同時失聯。每顆 DM 要設 TIMEOUT（暫存器 0x09，單位 50 µs）並存進 flash；輪子驅動要設心跳逾時。測試台的兩顆 DM 目前都是 0，plugin 啟動時會警告：程式被強制結束時馬達會維持使能並執行最後一筆指令，所以一律用 SIGINT 停止：離開 `docker/scripts/robot.sh` 的 shell、`robot.sh down`，或 Ctrl+C。
- USB2CAN 用 `robot.sh usb_names` 命名成 `/dev/six_leg/can_<肢>`（10 的「序列埠的固定名稱」），xacro 的 `port_<肢>` 預設就是這些名稱。哪個轉接器接哪一肢記在每台電腦的命名紀錄裡；序號唯一就用序號認，重複就用插的 USB 孔認。規則是 host 的 udev，image 裡裝不了（`/dev` 是 host 的 udev 建的）。
- 實機啟動時只開插著的設備（`six_leg_bringup/launch/six_leg_devices.py`）：`devices:=auto`（預設）拿掉沒插的那一肢、沒插的 IMU、LiDAR、相機和 ToF，`devices:=all` 缺一個就不啟動。組裝中的測試台用 auto；整台組好後用 all，因為少一隻腳或少 IMU 還照常啟動的機器人，比啟動不了更危險。LiDAR、相機和 ToF 的驅動是一般的 node，不是 ros2_control 的設備：只有它們、沒有任何一肢也沒有 IMU 時，不開 controller_manager（它沒有 ros2_control 的設備就不能跑），只開 `robot_state_publisher`、這些感測器、`state_monitor` 和 rosbridge。相機用 USB 序號（sysfs）看有沒有插、是不是 USB 3。
- 插著但起不來的設備（不回應、DM 拒絕使能）：auto 時 controller_manager 不因它結束（`hardware_components_initial_state.shutdown_on_initial_state_failure` 設 false），它留在 unconfigured；每個 controller 有自己的 spawner，所以只有用到它的 controller 不啟動。`state_monitor` 每 2 s 查 controller_manager 的硬體清單，不是 active 超過 3 s 就報錯（紀錄、diagnostics 的 `hardware <名稱>`）並附重試指令。all 時照 ros2_control 的預設，controller_manager 結束。controller_manager 一結束（不管原因），bringup 就把整個 stack 停掉。
- 執行中改設備的狀態：在 stack 的 shell 打 `devices`（`six_leg_bringup` 的 `device_tui`；compose 的 `SIX_LEG_NAMESPACE` 讓它和 `joint_tui` 自動看自己那份 stack），對一個設備啟動（重試）、停止、放開序列埠。一肢的 DM 和它的輪子或夾爪是不同的 hardware component，共用一個 USB2CAN（`hw_transport::acquire_can_bus`：同一個 port 只開一次，最後一個放開才關），所以放開序列埠是整個轉接器上的設備一起放開，接回來也一起。限制：ros2_control 在設備 configure、activate 的時候，controller_manager 的迴圈是停的，太久會讓其他設備逾時（實測：IMU 原本檢查 0.5 s，讓旁邊的夾爪 0.5 s 沒回應而被停掉）。所以 configure 要短：IMU 收到第一個封包就繼續（11–16 ms），夾爪不回應時最多 3 × 36 ms。DM 的 configure 會讀每顆馬達的暫存器，時間還沒量；量到之前，有 DM active 時啟動別的設備，`device_tui` 會先問。

#### 電壓

電池用 48 V 級。測試台用 GW Instek GPS-3303 的串聯追蹤模式供 48 V，最多 3 A（約 144 W）：左邊 TRACKING 鍵按下、右邊放開，負載接 CH1 的 + 和 CH2 的 −，CH1 顯示 24.0 V 就是輸出 48 V，用電錶量 CH1 + 和 CH2 − 之間確認。

| 裝置 | 電壓 | 注意 |
|---|---|---|
| DM-J10010-2EC | 額定 48 V（可用 24–48 V）。過壓保護 OV（暫存器 0x1D）測試台兩顆讀到 54 V，手冊建議設定不超過 52 V；欠壓保護 UV（0x00）15 V | 減速比 10:1，48 V 時額定 100 rpm（10.47 rad/s，即 URDF 的值）、空載最高 150 rpm（15.7 rad/s）。25 V 時空載實測 8.17 rad/s，正好是 15.7 × 25/48，受電壓限制；48 V 時空載實測可追到 15 rad/s |
| DM-J4310-2EC V1.1 | 使用 24 V 版（已確認）：工作電壓 24–28 V，最低 20 V、最高 28 V；過壓保護 OV 手冊建議設定不超過 32 V，欠壓保護出廠 20 V | 不能接 48 V 母線，經 48→24 V DC-DC 供電。手冊的額定值兩版相同（3 / 7 N·m、120 rpm，即 URDF 的值），差在空載最高轉速：24 V 版 200 rpm（20.9 rad/s），48 V 版 400 rpm |
| OID-MINI-CAN | 12–60 V；持續 4 A、最大 8 A、200 W | |
| 4 吋輪轂馬達 | 額定 36 V、150 W，霍爾感測，帶胎直徑 105 mm | 額定約 20 km/h，即 URDF 的 105.8 rad/s。接 48 V 時要在 U-FOC 把最高轉速設在這附近 |
| MS42DC 夾爪 | 10–25 V，最大工作電流 1.2 A | 不接 4310 的 24 V，由身體的 48→12 V 供電 |

- 電池用 12S（滿電 50.4 V）。市面上常見的「48 V」電池是 13S，滿電 54.6 V，超過 10010 的過壓保護（目前 54 V，手冊建議 ≤ 52 V）。
- 12S 滿電時離目前的 54 V 只剩 3.6 V（照手冊設成 52 V 則只剩 1.6 V），煞車回生會把電壓推高，10010 可能跳過壓保護、退出使能。不要充到全滿，並確認 BMS 允許回生的充電電流，否則 BMS 會斷電。
- 48 V 接上時會有火花，要用防火花接頭或預充電路（達妙手冊：超過 36 V 建議減少熱插拔）。
- 降壓模組放在身體中間，共三顆，每肢從身體拉出 48 V、24 V 和 CAN（手再加 12 V）：

  ```
  電池 48 V ── 主開關／預充 ── 主保險絲 ── 48 V 匯流排（身體中間）
   ├── 每肢的 48 V 分支 ×6（各一顆保險絲）──▶ 輪子驅動（腳）、J1、J2、J3（10010）
   ├── 48→24 V（左）── 左 24 V ─┬─ 保險絲 7.5 A ──▶ lf 的 J4
   │                           ├─ 保險絲 7.5 A ──▶ lr 的 J4
   │                           └─ 保險絲 7.5 A ──▶ arm_l 的 J4
   ├── 48→24 V（右）── 右 24 V ─┬─ rf、rr、arm_r 的 J4（同上）
   └── 48→12 V ── 12 V ─┬─ 保險絲 2 A ──▶ 左夾爪
                        └─ 保險絲 2 A ──▶ 右夾爪
  ```

  - 放在身體的理由：肢體末端不用帶模組（輕、不受腳著地的衝擊），模組可以鎖在身體的金屬件上散熱，也好維修。代價是每肢多一對 24 V（手再多一對 12 V）穿過 J1–J3，腳的線束本來就有輪轂馬達的三相線和霍爾線，要確認關節的走線空間夠。
  - 線：48 V 主線 14 AWG 以上；每肢的 48 V、24 V 和夾爪的 12 V 都用 16 AWG（4310 峰值約 5 A，1 m 來回約掉 0.13 V）。都用矽膠線，負極跟正極成對拉，不拿機身當回路。
  - 三顆都用非隔離型（輸出和母線共地）。用隔離型時，要把輸出負極接到母線負極，否則 4310、夾爪跟同一條 CAN 上的其他裝置沒有共同的地。
  - 輸入都要涵蓋 12S 從沒電到滿電再加上回生（約 36–54 V），選最高輸入 60 V 以上的。
  - 故障的影響：一顆 48→24 V 壞了，那一側三顆 J4 斷電，10010 照常；48→12 V 壞了，兩隻夾爪一起斷。
- 48→24 V 左右各一顆，各供那一側三顆 4310：
  - 輸出 24 V，12 A 以上（約 300 W）。依手冊的額定值和相電阻估計，4310 額定時約 2 A，峰值扭矩時短暫約 5 A：三顆額定合計約 6 A，峰值同時出現時約 15 A。
  - 會發熱：效率約 90% 時，三顆額定約 15 W 變成熱。不要包在密閉的殼裡，最好貼在金屬件上。
  - 降壓模組吸收不了回生電流。同一側的三顆 J4 共用一條 24 V，一顆煞車的回生會被另外兩顆用掉；同時急停時只能靠電容，把 24 V 推向 4310 的 OV（32 V）。所以模組輸出端的電容要 1000 µF 以上、耐壓 35 V；線到 J4 約 1 m，每顆 J4 旁邊再並一顆 220–470 µF／35 V。
    - 電容從 24 V 推到 32 V 能吸收 ½C(32² − 24²) = 224·C J：1000 µF 是 0.22 J，470 µF 是 0.11 J。
    - 4310 從輸出軸看的轉子慣量 0.0025 kg·m²，10 rad/s 時的動能就有 0.13 J（還沒算夾爪），損耗會吃掉一部分。
    - 所以要避免三顆同時急停，轉得快就慢慢減速。
- 48→12 V 一顆，供兩隻夾爪：
  - 輸出 12 V，3 A 以上：夾爪各最大 1.2 A。之後 PN54 或 hub 也要從這顆取電的話要重算。
  - 夾爪是步進馬達，電壓越高、高速時越有力（輸入 10–25 V）。
- URDF 的六節 J3–J4 連桿現在還加著每顆 129 g 的模組（`six_leg.xacro` 的 `dcdc_mass`，模擬由 `robot_config.urdf_added_masses` 讀進去）。三顆模組裝進身體、秤重後，要拿掉連桿上的，改加到 `base_link`。
- 測試台目前是 48 V，4310 不能直接接上去。只測 4310 時，把 GPS-3303 的 TRACKING 兩個鍵都放開（獨立模式），用 CH1 單獨調到 24 V；跟 10010 一起測時，就要經過 DC-DC。
- 每一肢的分支加保險絲。主線用 14 AWG 以上；上機器人後用壓接或焊接，不用夾線器。
- 測試台的電供不能吸收回生電流，48 V 時離過壓保護只有 6 V（照手冊的 52 V 則是 4 V）。從高速直接煞停會讓電壓衝高、馬達掉線，要慢慢降速。需要快速煞停時，在電供和馬達之間加 regen clamp（例如 ODrive Regen Clamp，輸出比輸入高約 2.4 V 時把能量洩到煞車電阻）。

#### CAN ID

6 條匯流排在電氣上是分開的。hub 只是把 USB 資料送到各自的轉接器，不看 CAN ID，一條匯流排上的幀不會出現在另一條。所以 ID 只需要在同一條匯流排內不重複，不同肢可以用一樣的 ID。

三種裝置的 ID 規則：

- **DM**：指令收在 CAN ID 上（MIT 模式；其他模式是 0x100、0x200、0x300 加上 CAN ID），讀寫參數用 0x7FF，回授從 Master ID 送出。回授第一個 byte 是 `ID | ERR<<4`，CAN ID 超過 0x0F 會跟狀態碼重疊，所以 CAN ID 只用 1–15。
- **輪子驅動**：指令和回覆都用自己的 ID。這個 ID 上收到的任何幀都會被當成指令，例如 DATA[0] 是 0x01 就是設電流、0x02 就是設轉速。
- **夾爪**：指令收在它的地址上，回授固定從 0x0A 送出，不能改。

三種裝置出廠都是 ID 1，放在同一條匯流排上一定會撞。撞到的後果：

- 輪子驅動的 ID 等於某顆 DM 的 Master ID：那顆 DM 失能時，回授的第一個 byte 是 0x02，輪子會當成「設轉速」而轉起來。
- 輪子驅動或夾爪的 ID 等於某顆 DM 的 CAN ID：MIT 指令會被它們當成自己的指令。

分配如下，L 是肢的編號，照 URDF 的順序：

| 肢 | L | DM CAN ID（J1–J4） | DM Master ID | 末端裝置 |
|---|---|---|---|---|
| 左前腳 lf | 1 | 1, 2, 3, 4 | 0x11–0x14 | 輪子驅動 5 |
| 左後腳 lr | 2 | 1–4 | 0x21–0x24 | 輪子驅動 5 |
| 右前腳 rf | 3 | 1–4 | 0x31–0x34 | 輪子驅動 5 |
| 右後腳 rr | 4 | 1–4 | 0x41–0x44 | 輪子驅動 5 |
| 左手 arm_l | 5 | 1–4 | 0x51–0x54 | 夾爪 5（回授 0x0A） |
| 右手 arm_r | 6 | 1–4 | 0x61–0x64 | 夾爪 5（回授 0x0A） |

- 每條匯流排上的幀 ID：指令 1–5，DM 回授 0xL1–0xL4，夾爪回授 0x0A，彼此不重疊。0x0A 不給任何其他裝置用。
- CAN ID 只看關節位置，輪子驅動和夾爪一律是 5，所以備品不分肢；換到別肢只要改 Master ID。
- Master ID 整台唯一。`damiao_hardware` 在 configure 時檢查每條匯流排回來的 Master ID 是不是該肢的 0xL1–0xL4，不是就拒絕啟動（已實作）。CAN ID 1–4 在每一肢都一樣，轉接器插錯或名稱對調時，只看 CAN ID 看不出來。
- 兩肢的 CAN 線不能接在一起，否則 CAN ID 1–4 會重複。
- 新裝置先單獨設好 ID 再接上匯流排：DM 用達妙調試助手，或在 0x7FF 寫暫存器；夾爪用 USB 的參數指令；輪子驅動用 U-FOC（只能在 Windows 上執行）。
- 每顆 DM 的電流環頻寬 I_BW（暫存器 0x18）設成 2000 並存進 flash，出廠是 1000。電流環沒補反電動勢，轉子加速時少給扭矩，從指令看等於慣量變大：1000 時是暫存器值的 1.75 倍，2000 時 1.35 倍（12，2026-11-24）。bringup 給 `damiao_hardware` 的 `current_loop_bandwidth` 是 2000：configure 時讀每顆的 I_BW，不同就寫進 RAM、發出警告（還是要存進 flash，下次才不會再警告），寫不進去就不啟動。
- 這些是實際的編號。翻面時的左右對調由翻面對應層處理（見第 9 節），不改 ID。

### 5.7 控制實機、模擬或兩者

功能程式一律送到同一組 topic（`/mit_controller_<肢>/commands`、`/wheel_controller/commands`；實機另有 `/gripper_controller/commands`），由啟動方式決定這些指令送到哪裡：

| 模式 | 啟動 | 指令送到 | 回授 |
|---|---|---|---|
| 實機 | `docker/scripts/robot.sh` | 實機 | `/joint_states` |
| 模擬 | `docker/scripts/isaac.sh` | Isaac Sim | `/joint_states`、`/imu`、`/isaac/odom` |
| 兩者，分開（兩台電腦，或同一台） | 實機那邊 `robot.sh`，模擬那邊 `sim.sh`，各在自己的 domain；比對時 `experiment pair` | 實機和 Isaac Sim，各由自己的指令來源 | 實機：`/joint_states`（實機的 domain）；Isaac：`/sim/joint_states`、`/sim/imu`、`/isaac/odom`（模擬的 domain） |
| 兩者，同一台、同一個 domain | `docker/scripts/both.sh` | 實機和 Isaac Sim 同時（可用 mirror） | 同上，都在模擬的 domain |

（還有 `mock.sh`：整台接 mock 硬體。）實機和模擬各在自己的 ROS domain（4.5）：實機那份用 `ROBOT_DOMAIN_ID`，模擬那份和 `both.sh` 用 `SIM_DOMAIN_ID`。平常兩邊互相看不到，桌機上的程式不會不小心控制到實機，Wi-Fi 上也沒有它們的流量。

一台電腦上一次只能跑一種模式，例外是實機那份（`robot.sh`、`mock.sh`）加模擬自己那份（`sim.sh`）：它們在不同的 domain，container 和 namespace 也不同，就是兩台電腦的用法搬到一台上。其他組合會讓兩個 controller_manager 搶同一組 topic，或重複控制同一組 Isaac 關節。所以啟動前會做兩個檢查：

- **本機：** script 用固定的 container 名稱和 `six_leg.mode` 標籤，已經有一種衝突的模式在跑時，啟動另一種會被擋下。不是這些 script 開的機器人 container（沒有標籤）也算另一種模式：不擋的話，compose 會把它當成自己的服務直接重建。2026-11-19 就這樣把一個舊 compose 檔開的測試台 container 換掉了，之後才加上這條規則。
- **ROS domain 上：** 在這個 domain 上找同一個 namespace 的 controller_manager（`/` 或 `/sim`），另一台電腦已經在跑也擋得下。

「兩者」是同一份 bringup 跑兩份：
- `robot`（`docker/compose/docker-compose-robot.yaml`，container `six_leg_robot`）照常接實機，不加 namespace，跟單獨用實機時完全一樣。
- `sim`（`docker-compose-sim.yaml`，container `six_leg_sim`）以 `hardware:=isaac namespace:=sim` 接 Isaac。它的 controller、topic、controller_manager 都在 `/sim` 底下，TF 在 `/sim/tf`，不會跟實機的 frame 打架。

#### 兩份 stack 的指令從哪來

| | 各放一份指令來源 | mirror（`MIRROR=true`） |
|---|---|---|
| 怎麼做 | 每份 stack 旁邊跑同一個指令來源（`ros2 run six_leg_control experiment`），在同一個時間開始 | `sim` 裡的 `mirror_commands` 把送到不帶 namespace 的 controller 的每一筆指令，原封不動複製到 `/sim/<controller>/commands` |
| 經過網路的（兩台電腦時） | 只有開始時間（`experiment pair`） | 每一筆 MIT 指令；要兩邊同一個 domain，所以只用在 `both.sh` |
| 模擬收到指令的時間 | 跟實機同時 | 晚了網路延遲，Wi-Fi 下忽快忽慢。這等於模擬的馬達延遲比實機長，延遲不一致時模型會失準（5.3） |
| 適合 | 開迴路序列（比對、調模型）；policy（閉迴路比對）；即時看兩邊是否一樣 | 只送到不帶 namespace topic 的功能程式（例如 `stand.py`），臨時看一下 |
| 預設 | `robot.sh` 加 `sim.sh` | `both.sh`（為了讓既有的功能程式直接能用） |

`MIRROR=false both.sh` 關掉 mirror。mirror 要實機的 topic 跟模擬在同一個 domain，所以只在 `both.sh` 用。兩種不能同時用：開著 mirror 時，指令來源會拒絕在 `/sim` 上開始，因為那邊會收到兩串指令。

mirror 的實測（Isaac 和兩份 stack 都在 ROS domain 42，`robot` 用 mock 代替實機）：
- 兩份 stack 各 8 個 controller 啟動，`/joint_states`、`/sim/joint_states` 都是 100 Hz。`/tf`、`/sim/tf` 各只有一個 publisher。
- `stand.py` 只送到不帶 namespace 的 topic。mock 誤差 0；Isaac 的機身從 z −0.39 m 升到 −0.10 m 並維持，跟單獨用 Isaac 時一樣。
- 輪子指令 2 rad/s，mock 和 Isaac 四輪都量到 2.00。

兩種方式都只給指令，不同步狀態：
- **兩邊會慢慢分開。** Isaac 不會被拉回實機的姿勢，例如腳滑了、摩擦不同，兩邊就會越差越遠。要讓模擬跟著實機的量測姿勢走（數位分身），是另一種模式，還沒做。
- **兩邊的關節要一樣。** `sim` 用跟 `robot` 一樣的 `JOINTS` 和 `LAUNCH_ARGS`（`docker/robot.env`），兩邊的 controller 才會一致；兩台電腦時，兩台的 `robot.env` 也要一樣。測試台時，Isaac 裡沒接線的關節沒有人控制，會垮下來。
- **實機那邊完全不知道模擬存在。** `sim` 停掉或 Isaac 當掉，實機照常運作。

#### 指令來源（`ros2_ws/src/six_leg_control`、`ros2 run six_leg_control experiment`）

同一份來源，每份 stack 旁邊各跑一份。來源在 dev container 裡執行，是功能層，不在機器人 image 裡。下面的 `experiment` 是在 dev container 裡執行的 `ros2 run six_leg_control experiment`（`experiment_cli.py`）。

- **找出這台電腦的 stack：** 每份 stack 啟動時在 `/six_leg/stacks` 留一則資訊（`six_leg_bringup` 的 `stack_info`，transient local）：哪台電腦、namespace、硬體、有沒有 mirror。`experiment` 在兩個 domain（`ROBOT_DOMAIN_ID`、`SIM_DOMAIN_ID`，dev container 從 `robot.env` 拿到）各看 2 秒，只取主機名稱跟自己一樣的（container 用 host 的網路，主機名稱就是那台電腦的）。所以來源一定跟它的 stack 在同一台，指令不經過網路；桌機也不會替 AIPC 上的實機開來源。
- **一次管好幾個 domain：** 一個程序只在一個 domain，所以 `experiment` 替每份 stack 各開一個子程序、各設自己的 domain。每個子程序有自己的 process group，Ctrl-C 只到 `experiment`，由它給每個來源各送一次停止訊號，來源照常結束、controller 進阻尼。

| | `experiment play <序列.csv>` | `experiment policy <檔.onnx>` |
|---|---|---|
| 迴路 | 開迴路 | 閉迴路 |
| 兩份 stack 收到的指令 | 每一筆都相同（零階保持，每秒送 200 次） | 同一個 policy，各讀自己的狀態，所以指令會慢慢不同 |
| 用途 | 同樣指令下比反應、調模型（6.4、6.5） | 看 policy 在模擬和實機上表現一不一樣（6.4 的閉迴路比對） |

- **閉迴路蓋掉模型誤差。** 回授會把誤差修掉，所以兩邊「看起來很像」不代表模型準，調模型要用開迴路。用 policy 跑的實驗要拿來調模型，就把實機那邊錄下的 MIT 指令拿到模擬裡重播（6.4）。
- **開始的方式：**
  1. 每個來源啟動後，向自己 stack 的 controller_manager 查詢有哪些 controller、各有哪些關節，測試台和整台都能用。
  2. 每秒在 `/experiment/ready` 廣播一次：節點、電腦、檔案名稱和 sha256、狀態。
  3. `experiment start` 收集這些廣播，送出開始時間 T（現在加 1 秒）。
  4. 每個來源用自己的時鐘等到 T，一起開始。
- **時鐘：** 兩台電腦的時鐘要對齊（chrony）。`start` 會顯示每個來源的時鐘偏差加網路延遲，超過 5 ms 會提醒；開始時間已經過了 20 ms 以上才收到的話，來源會拒絕開始。
- **不強制版本一致。** 兩邊可以跑不同的檔案，用來比較兩個模型或兩個 policy。`start` 會提醒檔案不同，每個來源的廣播（含 sha256）也會進錄製的資料。
- **開始前的檢查，不通過就拒絕開始：**
  - 沒有 `joint_states`。
  - 別的節點也在送同一個 controller 的指令。
  - 第一筆指令在目前狀態下要求的扭矩超過 5 N·m（`max_start_torque`）。序列要從目前姿勢附近開始，或讓 kp 從 0 漸增；policy 可以先用 `stand_time` 站起來。
  - 停止後就不再送指令，controller 在 0.5 s 後切到阻尼。
- **policy 的格式：** ONNX。觀測和動作的定義寫在模型的 metadata 裡（8），所以兩個不同的 policy 可以並排跑。
- **錄製和比對：** 每台跑 `experiment record`，每次開始各錄一份；`experiment compare` 把它們對齊比較（6.4）。
  - 錄製程序事先啟動一個暫停中的 `ros2 bag record`，收到開始時才恢復錄製。新開一個 bag 要幾秒才找得到所有 topic，事先開好就不會漏掉開頭。
  - 每台只錄自己的 stack，所以不會把另一台 200 Hz 的 topic 拉過網路。
- **廣播的 QoS 是 transient_local：** 新加入的程序一連上就拿得到每個來源最新的廣播。domain 上程序多時，要幾秒才找得到彼此；`start` 會等到每個來源都收到兩則廣播，最多等 8 秒。
- **IMU：** 模擬那份的 IMU 來自等指令節點（`scene_gate.usda`，6.1），100 Hz，跟實機一樣是 stack 的 `<namespace>/imu`，policy 節點直接讀它。
  - 即時場景（`scene.usda`）沒有 IMU：`experiment policy … --realtime` 改用 `/isaac/odom` 的機身姿態，policy 照電腦時鐘跑。odom 的角速度是世界座標（實測：機身繞 x 轉 90°、繞世界 z 以 1 rad/s 轉動，odom 回報 (0, 0, 1)），policy 節點會先轉成機身座標。
  - 實機的 IMU 是 `cmp10a_imu_hardware`：在 controller 的每個週期讀，跟關節狀態同一個週期發成 `<namespace>/imu`（100 Hz；模組本身 200 Hz，每週期取最新的一組）。
- **時間軸：**
  - 開始時間兩邊都用電腦的時鐘。
  - 實機那份的 policy 跟著自己的 `joint_states` 跑（`clock:=states`，預設）：每兩筆（100 Hz 的 controller、50 Hz 的 policy）一收到就算、就送，等同一個控制週期的 IMU 最多 2 ms。指令一定趕上 controller 的下一個週期，所以從量到狀態到指令生效固定是兩個週期，20 ms，跟模擬那份的 `policy_delay_steps` 4 一樣。照電腦時鐘算（`clock:=wall`）的話，它跟 controller 週期的相位是碰運氣：一次執行裡大致固定、每次不同，落在週期邊界附近的那幾次會整次都是 30 ms（12，2026-11-20）。
  - 模擬那份的 policy 跟著等指令節點的物理步跑（`clock:=steps`，6.1）：每 4 步用那一步的狀態和 IMU 算一次，指令從 4 步後開始作用（`policy_delay_steps`，跟實機的 20 ms 一樣），不受 Isaac 的 frame 影響。`ros2 run six_leg_control experiment` 自動這樣設。
  - 序列（`command_player`）在模擬那份還是照電腦的時鐘，經 controller 送（還沒改）。
  - 即時場景約 0.9–1 倍速，ROS graph 每秒 60 個 tick，所以模擬那邊會慢慢落後、指令以 60 Hz 套用。實機的 controller 是 100 Hz。
- **實測**（同一台電腦，domain 42，兩份 mock stack）：
  - 序列：兩份都在開始時間後 0.1 ms 開始播。比對兩邊 `joint_states` 的同一個關節，模擬那份晚 1 ms，這是兩個 controller_manager 的相位差。播完後再 start 一次，兩份都從頭播。
  - 開始前的檢查：第一筆離目前姿勢太遠（628 N·m）、另一個節點也在送指令，兩種情況都拒絕開始，並顯示原因。
  - policy：隨機權重的代用品，89 個觀測、28 個動作，先站 2 s 再跑。每步中位數約 1.9 ms，包含建觀測、ONNX 推論、送出 7 個訊息。

#### 兩台電腦（實機在 AIPC、模擬在桌機）

AIPC 是 ASUS PN54（AMD Ryzen，x86-64），跟桌機用同樣的 image。

```
AIPC（機器人上，ROBOT_DOMAIN_ID）           桌機（SIM_DOMAIN_ID）
 robot.sh：ros2_control ─▶ 馬達               Isaac ⇄ 等指令節點 ⇄ 馬達、IMU 模型
 功能層、policy（跟著 joint_states）          sim.sh：/sim 的 ros2_control
                                               同一套功能層、policy（跟著物理步）
            └── 只在 experiment pair 時：開始時間、ready（雙向）───────────────┘
```

- **機器人自己就能跑（設計原則 7）。** AIPC 上有全部的執行程式和模型，桌機關著也能跑；桌機只開 Isaac 和訓練。
- **兩個 domain，平常互相看不到。** AIPC 在 `ROBOT_DOMAIN_ID`，桌機的模擬在 `SIM_DOMAIN_ID`（4.5）。兩台的 `docker/robot.env` 一樣，挑實驗室裡沒人用的兩個號碼。
- **虛實對照時：** 任一台跑 `experiment pair`（Ctrl-C 斷開）。它同時加入兩個 domain，只轉這幾樣：
  - `/experiment/ready`、`/experiment/start` 雙向：一次 `start` 就能開始兩邊的來源。
  - 其他都不轉，包括 `/cmd_vel`：兩邊的 policy 各自收自己 domain 的速度指令。
  - 轉過的訊息會在 JSON 裡標 `relayed`，不會再轉回去。
- **每 5 ms 的迴圈留在桌機。** 等指令節點每一步都要等外面的模型回覆，同一台電腦上約 0.9 ms；經過網路，尤其是 Wi-Fi（2–10 ms，偶爾幾十 ms），一步就超過 5 ms 了。
- **找不到彼此時**（`pair` 要找到另一台）：DDS 預設用 multicast 找其他電腦，Wi-Fi 或校園網路常常擋掉。這時把兩台的 IP 填進 `docker/robot.env` 的 `ROS_STATIC_PEERS`，以 `;` 分隔，列到自己的 IP 也沒關係。
- **網路：** 盡量用有線網路，或專用的 5 GHz 路由器。
- **錄製：** 每台各自在本機錄，事後把一台的錄製複製到另一台，用開始時間對齊。兩邊的錄製都有 `/experiment/*`。同一台電腦跑兩個 domain 時，`experiment record` 每個 domain 開一個，錄成 `<編號>_<電腦>-robot` 和 `<編號>_<電腦>-sim`。
- **看狀態：** 每個 ROS domain 開一個 rosbridge（`six_leg_bringup` 的 `foxglove_port`，機器人那份 9090、`sim.sh` 9091，`both.sh` 只開機器人那份），桌機的 Foxglove 用 Rosbridge 連線看。預設唯讀：可以訂閱所有 topic，不能發佈、呼叫服務（`/rosapi/*` 除外）、設參數。每份 stack 的 `state_monitor` 把每顆馬達（`dynamic_joint_states`）、IMU 和 LiDAR 整理成 `<namespace>/diagnostics`，0.5 s 一次。它們都只讀 topic，AIPC 沒有人連的時候 rosbridge 幾乎不花資源。
- **手動控制：** 之後寫一個用鍵盤操作的 UI，送 `/cmd_vel`（policy 的速度指令，絕對名稱）到它所在的 domain；跟 `joint_tui` 一樣在 `robot.sh` 或 `sim.sh` 裡開。超過 `cmd_timeout` 沒更新，policy 就當成零速度。
- **模型以檔案送到 AIPC。** 訓練出新的 policy 或模型包，才把檔案（ONNX、模型包）複製過去；平常不需要連線。
- **實測**（2026-11-19，同一台電腦預演：mock 在 domain 41、`sim.sh` 和 Isaac 在 42）：
  - 不接起來時，兩個 domain 互相看不到對方的 topic；這時 `experiment start` 會擋下並提示先開 `pair`。
  - 開了 `pair` 後，從 domain 41 的 `start` 列出兩邊的來源（模擬那份的時鐘加網路偏差 +0.5 ms），兩邊同時開始播序列。
  - 兩個錄製程序各錄一份，`compare` 找到同一個實驗的兩份並對齊比較。

## 6. 模擬

### 6.1 Isaac Sim

場景分兩層：

| 檔案 | 內容 | 怎麼產生 |
|---|---|---|
| `robot.usd` | 幾何、質量、關節、碰撞形狀 | 由 URDF 匯入，機構改了就重新產生，不進 git |
| `scene.usd` | 場景設定，用參照的方式載入 `robot.usd` | 手動設定一次後存檔 |

手動設定並存在 `scene.usd` 的項目（詳細數值另列在 `docs/scene_checklist.md`）：

- 物理步 200 Hz、重力 9.81 朝 −Z、場景單位為公尺
- 地面和它的摩擦係數、燈光、相機
- ROS graph：發佈關節狀態、IMU、時鐘，訂閱扭矩指令
- 機器人的休眠門檻設 0、求解器迭代次數、腳底的摩擦材質、感測器

掛在機器人路徑上的設定，在重新匯入後只要連桿名稱不變就會保留；名稱變了會無聲失效，改機構後要檢查。

URDF 匯入時的選項：

- 匯入成 Referenced Model、Moveable Base
- 每個關節的 Target 選 None，讓 drive 的 stiffness 和 damping 為 0（damping 在執行中由 5.2 的阻尼通道寫入）
- URDF 裡的 effort 和 velocity 填得比實際大，因為上限改在馬達模型裡計算

不需要 Isaac 腳本：

- `armature` 和接觸參數由 `sim_isaac/make_scene.py` 從模型包寫進場景檔（5.4）。
- 起始姿勢：機身用 `set_entity_state`（見下）。關節角度沒有對應的 ROS service，先用 drive 把關節帶到目標角度、等它穩定再放開（還沒驗證，見 13）。

四種執行方式：

| | 即時 | 等指令節點 | 2 倍 graph tick | sim_control 推進 |
|---|---|---|---|---|
| 場景檔 | `scene.usda` | `scene_gate.usda` | `scene_tick2x.usda` | `scene_lockstep.usda` |
| 怎麼跑 | 按 Play，ROS graph 跟著畫面更新（60 Hz） | 按 Play；物理 200 Hz、frame 40 Hz，每個物理步之前都等外面的扭矩 | 按 Play；物理 200 Hz、frame 400 Hz，ROS graph 每個物理步跑兩次 | Isaac 暫停，由推進節點經 ROS service 一步一步推 |
| PD | 在 PhysX drive 裡（隱式） | 馬達模型在外面算扭矩和阻尼（5.2），每 5 ms 一步 | 同左 | 同左 |
| 速度（實測） | 約即時 | **1.00 倍，開不開視窗都是** | 0.24 倍（不開視窗） | 0.10–0.11 倍（不開視窗） |
| 用途 | 「兩者」模式、看動作、整合測試 | 模型在外面又要即時：數位分身、驗證馬達模型、重播比對（6.4） | 不想在場景裡放程式時的替代方式 | 只在需要暫停或重設狀態時 |

馬達模型在外面時，每 5 ms 要算一次，而且這一步的扭矩必須用這一步的狀態算（4.4）。一般按 Play 時 ROS graph 跟著 60 Hz 的畫面更新，做不到，所以要用後三種方式之一；要即時就用等指令節點。

#### 等指令節點

一段放在場景裡的程式（script node，跟 MitGains 同一類），掛在 PhysX「每一個物理步之前」的時機。它不含任何模型，每一步只做三件事：

1. 從 PhysX 讀出關節和機身的狀態，連同步數發到 `/isaac/step_state`。
2. 等到 `/isaac/step_command` 回覆同一個步數（外面的馬達模型、機構模型算的扭矩和阻尼）。
3. 寫進 PhysX，讓它走這一步。

物理照樣 200 Hz，跟物理無關的事（畫畫面、ROS graph 的其他節點）一個 frame 才做一次。所以 frame 的固定開銷由好幾步分攤，不用每一步付一次（2 倍 graph tick 是每步付兩次）。它用步數對照，所以一定一步一步輪流，不會多出延遲。

實測（2026-11-19，test04、28 個關節，物理 200 Hz，`sim_isaac/lockstep_tests/step_gate/`）：

| frame 頻率（每 frame 步數） | 100 Hz（2） | 50 Hz（4） | **40 Hz（5）** | 25 Hz（8） | 20 Hz（10） | 10 Hz（20） |
|---|---|---|---|---|---|---|
| 不開視窗 | 0.64 倍 | 0.99 倍 | **1.00 倍** | 1.00 倍 | 1.00 倍 | 1.00 倍 |
| 開視窗 | 0.57 倍 | 0.94 倍 | **1.00 倍** | 1.00 倍 | 1.00 倍 | 1.00 倍 |

外面跑的是最終方案的代用品，計算量跟真的一樣：
- **NSSM 馬達模型：** `actuator_model` 的 synthetic_demo 包（真正的架構和尺寸，numpy 版，跟 torch 的差 < 5×10⁻⁶）。殘差限制在 ±1 N·m，免得別的致動器訓練出來的模型把機器人甩飛。
- **機構模型：** 隨機權重的小網路，代表皮帶和軸承的修正。
- **輪子：** 延遲加加速斜坡的反應模型。
- **RL policy：** 81→512→256→128→24、ELU，隨機權重，50 Hz。

每一步的實際成本：等指令節點 1.0–1.3 ms（其中等外面回覆約 0.9 ms，外面模型計算 0.53 ms，p99 0.93 ms），PhysX 走一步約 0.5 ms，合計約 1.5 ms／5 ms。每個 frame 另有約 12–14 ms 跟物理無關的固定開銷，開視窗時只多約 1.6 ms。policy 每 4 步一次，每次 0.39 ms，跟主迴圈並行。所有測試都沒有任何一步逾時，機器人一直站著。

**frame 頻率建議 40 Hz：**
- **為什麼不能更高：** 50 Hz 以上，frame 的固定開銷太多，到不了一倍。
- **40 Hz 的好處：** 一個 frame 涵蓋 25 ms，不到 PhysX 預設的上限 1/30 s，所以 Isaac 的設定都不用改。估計還有約 10–20% 的餘裕，給更大的模型或更多感測器。
- **25 Hz 的取捨：** 餘裕更多（約 35–40%），但要把 PhysX 的 `/persistent/simulation/minFrameRate` 調到 25 以下。它是使用者偏好設定，會存進 Isaac 的設定檔；沒調的話，每個 frame 最多只算 6 步，多的模擬時間會直接丟掉，速度掉到 0.75 倍。

#### 正式版（`scene_gate.usda`）

`make_scene.py --gate` 產生 `scene_gate.usda`，把 `sim_isaac/step_gate.py` 以 ScriptNode 的形式整段寫進場景裡自己的 graph（`/test04/Graph/StepGate`）。用法跟即時場景一樣：
1. 開 Isaac，開 `scene_gate.usda`。
2. ScriptNode Warning 按 Yes。
3. 按 Play。
4. 開 `isaac.sh`、`sim.sh` 或 `both.sh`。

| 誰 | 做什麼 |
|---|---|
| 等指令節點（Isaac 裡） | 每步之前發 `/isaac/step_state`，等 `/isaac/step_command`；每 2 步發一次 `/isaac/joint_states`（100 Hz，effort 是實際施加的扭矩），給 `isaac_sim_hardware` 讀 |
| 馬達模型節點（`isaac_sim_hardware/scripts/motor_model_node.py`，bringup 在 `hardware:=isaac` 時一起啟動） | 讀 `isaac_sim_hardware` 送的 MIT 指令（`/isaac/joint_command`、`/isaac/joint_gains`），每步算出扭矩和阻尼回覆 |
| IMU 模型節點（`isaac_sim_hardware/scripts/imu_model_node.py`，同上） | 從 `step_state` 的機身狀態每 2 步算一筆 IMU，發到 `/isaac/imu`（100 Hz，模擬時間）；`isaac_sim_hardware` 的 `IsaacSimImu` 把它放進 ros2_control，stack 的 `imu_sensor_broadcaster` 發成 `<namespace>/imu` |
| `robot/config/actuators.yaml` | 每個關節用哪個馬達模型包、減速比（皮帶 60/14）、輪子的響應模型參數 |

馬達模型節點每一步做的事：
- **DM 關節：**
  1. 把關節端的指令換到馬達端：q* 和 q̇* 乘 r，kp 和 kd 除以 r²，τ_ff 除以 r。
  2. 跑該關節的模型包（`model.onnx`），加上包裡記錄的延遲。
  3. 輸出的扭矩乘 r，換回關節端。
- **輪子：** 用 5.2 的響應模型，也就是延遲、加速斜坡，加上一個速度迴路，扭矩截在 `torque_limit`。
- 扭矩都由這個節點限（模型包限馬達的、輪子模型限輪子的）。等指令節點用 `set_dof_actuation_forces` 寫扭矩，PhysX 的關節力上限只管 drive（這裡是阻尼），不會把它截掉。
- **沒有指令的關節**（沒接線），以及超過 0.5 s 沒有指令時的所有關節：扭矩 0，阻尼 1。
- **還沒有的部分：** 整機模型（6.5）還沒訓練，之後接在馬達模型後面。阻尼通道（5.2）等模型包有這一項再加。
- **用即時場景時**沒有 step_state，這個節點什麼也不做，所以 `hardware:=isaac` 一律啟動它。

IMU 模型節點每 2 步做的事：
- **姿態：** 機身的四元數。
- **角速度：** 機身的角速度，從世界座標轉成機身座標。
- **加速度：** 比力 Rᵀ(dv/dt − g)，dv/dt 用最近一步的速度差，正立靜止時是 (0, 0, +9.81)。IMU 假設在機身原點、軸跟機身一致。
- **之後：** CMP10A 量好以後，它的雜訊、偏差、延遲加在這個節點，跟馬達模型一樣在 Isaac 外面（設計原則 1）。
- **沒有 IMU 時**（Isaac 暫停、即時場景）：`IsaacSimImu` 0.2 s 沒收到就改發 NaN，policy 節點把 NaN 當成沒有 IMU，不會當成靜止站著。

等指令節點自己處理的事：
- **時間軸：** 每次 Play 時設定 frame 40 Hz、每 frame 一個 tick、主迴圈 rate limit 40 Hz。場景關閉時把 rate limit 改回原值。只改場景的 `timeCodesPerSecond` 不夠：Isaac 會在一個時間碼裡插入好幾個 frame，讓每秒維持約 60–100 個 frame。
- **原本的指令路徑：** 場景原本的 joint state 發布和兩個訂閱（指令、增益）關掉，ArticulationController 和 MitGains 不會執行，只剩 odometry。每個 drive 的 stiffness 是 0，damping 1，等指令節點接手前機器人只是被阻尼住。
- **ROS：** 在 Isaac 裡用內建的 rclpy，跟 sim_control 一樣，不能從 source 過系統 ROS 的終端機開 Isaac。domain 寫在場景裡，不受環境變數影響。
- **逾時：**
  - 每步最多等 50 ms。
  - 連續 20 步沒有回覆，就不再等，改給阻尼，模擬照常跑下去，跟實機的 controller 逾時一樣。
  - 回覆一回來，就恢復每步等待。
  - 每 5 秒在 Isaac 的終端機印一行狀態：倍速、沒回覆的步數、每步等了多久。

正式版的實測（2026-11-19，domain 42）：
- **組態：** test04 全身 28 個關節，理想馬達模型包，`both.sh`（實機用 mock，Isaac 那份在 `/sim`），兩邊各跑 `stance_sway.csv`。
- **速度：** 不開視窗和開視窗都是 1.00 倍，沒有任何一步沒回覆。每步等 0.8–0.9 ms，馬達模型節點每步 0.24–0.27 ms（p99 0.45 ms）。
- **姿勢：** 機身從垮下的姿勢站到 z −0.12 m 並維持。即時場景用 PhysX PD 時是 −0.10 m，但兩邊的站姿其實一樣高，差的是 `/isaac/odom` 的起點（12，2026-11-24，站姿的兩個問題）。
- **沒有馬達模型節點時：** 照設計改給阻尼繼續跑，1.00 倍。
- **IMU**（2026-11-19，`sim.sh`，機器人垂在地上不動）：
  - `/isaac/imu` 每秒 100.3 筆，時間戳每 10.0 ms 一筆；`/sim/imu` 每秒 100.1 筆。
  - 姿態跟同一個模擬時間的 `/isaac/odom` 一樣（差 3×10⁻¹²）。
  - 加速度的大小 9.810 m/s²，方向跟姿態算出的「上」差 0.26°；角速度 rms 0.0002 rad/s。
  - 代用 policy 用它跑：站 2 s 後執行 policy。把 IMU 模型節點停掉，0.2 s 後 IMU 變 NaN，再 0.1 s policy 停下並說明原因。
- **IMU 和關節狀態有多新**（以電腦時鐘 50 Hz 讀，看拿到的最新一筆是多久以前的模擬狀態）：

  | | 頻率 | 中位數 | p95 |
  |---|---|---|---|
  | `/isaac/imu` | 100 Hz | 18.0 ms | 28.0 ms |
  | `/isaac/joint_states` | 100 Hz | 17.7 ms | 27.7 ms |
  | `/isaac/odom`（ROS graph，每 frame 一次） | 40 Hz | 18.7 ms | 33.7 ms |

  IMU 現在跟關節狀態來自同一個物理步、同一個頻率，但新舊只比 odom 好一點。原因是 frame：一個 frame（25 ms）裡 5 個物理步在約 7.5 ms 內一口氣算完，剩下的時間在畫面和其他工作，這段時間沒有新的狀態。所以照電腦時鐘跑的 policy 拿到的資料，不管 IMU 頻率多高，都會晚到 frame 的長度左右。實機的 IMU 和關節是 100 Hz，最多晚約 10 ms。所以模擬那份的 policy 改成跟著物理步跑，見下面。

#### 跟著物理步跑的 policy（`clock:=steps`）

照電腦時鐘跑的 policy，拿到的狀態會晚一個 frame 左右，指令還要經過 controller（100 Hz）和 `isaac_sim_hardware`（50 Hz）才到馬達模型，同樣被 frame 打散。所以模擬那份的 policy 改成整條跟著物理步：

1. 等指令節點照常每步發 `step_state`。步數 k 是 4 的倍數時（物理 200 Hz、policy 50 Hz），`policy_runner` 用第 k 步的關節狀態和 IMU（`/isaac/imu`，時間戳就是第 k 步）算一次。
2. 指令帶著步數 k 發到 `/isaac/step_policy`：`[k, 4, q*…, q̇*…, kp…, kd…, τ_ff…]`，關節照 `step_names` 的順序，它沒在控制的關節填 NaN，輪子的轉速放在 q̇*。同一份指令也照常送給 controller，所以錄下的指令 topic 跟實機一樣，馬達模型節點退回去時也有指令可用。
3. 馬達模型節點收到第一筆後進入這個模式：第 k 步（加上 `policy_delay_steps`）的指令還沒到，它就先不回覆等指令節點，指令一到才回覆；那份指令從這一步起取代 controller 送來的。最多等 30 ms，沒到就沿用上一筆。
4. policy 停止時送出 `[k, 0]`，馬達模型節點退回 controller 的指令；controller 已經沒有新指令，0.5 s 後進阻尼。policy 異常結束沒送出時，連續 3 次沒收到也會退回去。

這只在桌機上：實機那份跟著自己的 `joint_states` 跑（5.7），不受影響（設計原則 7）。`policy_delay_steps` 在 `robot/config/actuators.yaml`，是 4：實機從量到狀態到指令生效約 20 ms（12，2026-11-20）。馬達本身的延遲在模型包裡（5.3）。

實測（2026-11-19，domain 42，test04 全身 28 個關節，代用 policy：89 個觀測、28 個動作）：
- 24 s 內 1158 筆指令，步數間隔全部是 4，沒有跳步；每一筆都有那一步自己的 IMU。
- 指令在那一步的狀態發出後中位數 1.14 ms、p95 1.48 ms 到；1151 筆在等指令節點發下一步之前就到了，其餘是開始和停止時的幾筆。
- policy 一步 0.62 ms（建觀測、推論、發指令）；馬達模型節點每次等 policy 中位數 1.17 ms。
- 等指令節點每步等 1.12 ms（原本 0.8 ms），1.00 倍速，沒有沒回覆的步數。
- 停止（Ctrl-C）時送出 `[k, 0]`，馬達模型節點立刻退回 controller 的指令；直接殺掉 policy 時，連續 3 次沒收到後退回。
- 一開始馬達模型節點改成多執行緒（為了邊等邊收），結果只要它在回覆就掉到 0.6 倍速；改回單執行緒、指令沒到就先不回覆之後恢復正常。
- **夾爪的 J4 垂了約 0.35 rad。** kp 10 × 0.35 rad 約 3.5 N·m，超過 4310 的額定 3 N·m，被扭矩上限卡住。test04 的 drive 上限也是 3 N·m。

延遲 4 步實測（2026-11-24，`policy_delay_steps` 4，其他同上，armature 是 5.4 現在的值）：
- 25 s 內 1249 筆指令，間隔全部是 4，沒有跳步，每一筆都有那一步自己的 IMU；policy 一步中位數 0.73 ms。
- 指令在那一步的狀態發出後中位數 1.32 ms 到；1241/1244 筆在第 k+4 步（開始作用的那一步）之前就到了。馬達模型節點只在開始和停止時各等了一次（25–30 ms），其他時候不用等，等指令節點每步等 0.9 ms，1.00 倍速，沒有沒回覆的步數。
- 用錄下的每一步狀態和 policy 指令重算 MIT 公式，跟馬達模型節點送進 Isaac 的扭矩比：取第 j−4 步的指令時，24 個關節（不含輪子）、11.9 萬筆的差最大 1.7e-5 N·m（浮點誤差）；取 j−3 或 j−5 時只有 92% 對得上，差到 2 N·m。所以第 k 步算的指令正好從第 k+4 步起作用。

#### 2 倍 graph tick

做法來自 isaac_motor_control（dynamic model 簡報 p.45–53）：ROS graph 每個物理步跑兩次。

1. 第一個 tick 發出這一步的狀態，外面的模型算好扭矩送回來。
2. 第二個 tick 把扭矩寫進 ArticulationController。
3. 下一個物理步就用上這個扭矩。

訂閱只留最新一筆（queueSize 1），舊資料直接丟掉，不會排隊造成延遲。不需要推進服務，也不需要 Isaac 腳本，場景由 `make_scene.py --tick2x` 產生。它不是嚴格的輪流，靠的是外面的節點在下一個 tick 之前回覆，所以要用延遲檢查確認（6.4）。

實測（2026-11-18，不開視窗，test04、28 個關節，外面算站姿 PD、drive 的 kp 和 kd 設 0，`sim_isaac/lockstep_tests/tick2x_check.py`）：

- **速度：** 一步（5 ms）約 20.8 ms，0.24 倍即時，是 sim_control 推進的 2.3 倍。關掉限速也一樣：一個 frame 約 10 ms，慢在 Isaac 每個 frame 本身的工作。
- **回覆時間：** 外面的節點算一次只要 0.11 ms（p99 0.17 ms），下一個狀態約 20 ms 後才來，餘裕很大。
- **沒有多出延遲：** 在懸空的 `base_arm_l` 每步加 ±2 N·m 的隨機擾動，擾動和速度變化的相關性只在下一步有峰值（+0.30–0.42），其他延遲都在 ±0.15 以內。
- **順序：** 先開程式再按 Play、先按 Play 再開程式，結果一樣，因為訂閱只留最新一筆，沒有排隊。
- **可重現：** 同樣的擾動序列跑兩次（限速開和關），結果完全一樣。
- **站姿：** 機身站到 −0.101 m 並維持。
- **開視窗會更慢：** dynamic model 簡報影片裡 GUI 的一個 frame 約 25 ms（RTX PRO 6000），每步兩個 frame 就約 0.1 倍。要跑得快就不開視窗。

#### sim_control 推進

推進節點用 Isaac 5.1 內建的 `isaacsim.ros2.sim_control`。它以 ROS 2 標準的 simulation_interfaces 提供 `step_simulation`（推進幾步）、`set_simulation_state`（播放、暫停）、`set_entity_state`、`reset_simulation` 等 service。推進節點每一步：讀狀態 → 馬達模型算扭矩和阻尼 → 送出 → `step_simulation`。它只負責執行，不寫入任何參數。

要用它需要（2026-11-18 實測）：

- 在 Isaac 的 Extension Manager 啟用 `isaacsim.ros2.sim_control`，並勾選自動載入。
- **Isaac 要用內建的 ROS 函式庫。** 這個 extension 是 Python 寫的，載入系統 ROS 2 的 rclpy（Python 3.12）會失敗：`No module named 'rclpy._rclpy_pybind11'`。所以不要從已經 source `/opt/ros/jazzy` 的終端機開 Isaac（`~/.bashrc` 有 source）。
  - 用選單的「Isaac Sim」（直接執行 `isaac-sim.sh`）就沒問題。
  - 用 selector 時不要勾 Show Console：勾了它會用 `x-terminal-emulator -e bash -i` 開 Isaac，`bash -i` 會載入 `.bashrc` 的 ROS，等指令節點的 rclpy 就壞了（2026-11-26，`/isaac/step_state` 沒有發布者，`policy_runner` 報 no step gate）。
  - 要在終端機看輸出，就用乾淨的環境開：`env -i HOME=$HOME USER=$USER DISPLAY=$DISPLAY XAUTHORITY=$XAUTHORITY XDG_RUNTIME_DIR=$XDG_RUNTIME_DIR PATH=/usr/bin:/bin ~/Desktop/isaac_sim_5.1/isaac-sim.sh`。
- **它的 service 用 Isaac 行程的 `ROS_DOMAIN_ID`**（沒設就是 0），不是場景裡寫的 domain。決定：推進節點呼叫這些 service 時另外用 domain 0，其他 topic 照樣在 domain 1，Isaac 的啟動環境不用改。domain 0 是 ROS 的預設值，實驗室裡別人的 Isaac 如果也開著這個 extension，`/step_simulation` 這些名稱會撞在一起；撞到時改成開 Isaac 時設 `ROS_DOMAIN_ID`。
- **機器人 image 加裝 `ros-jazzy-simulation-interfaces`。** apt 的 1.5.1 和 Isaac 內建的 1.1.0，`StepSimulation`、`SimulateSteps` 的型別雜湊相同，可以互通。
- **開 `sim_isaac/scene_lockstep.usda`**（`make_scene.py --lockstep` 產生），不按 Play。它的 `timeCodesPerSecond` 和物理步都是 200，一個 frame 剛好是一個物理步。
- `step_simulation` 最少要 2 個 frame；要一步一步走，用 `simulate_steps` action（可以 1 個 frame）。

實測速度（不開視窗）：

| 呼叫 | 每次的牆鐘時間 | 前進的模擬時間 | 倍速 |
|---|---|---|---|
| `step_simulation(2)` | 47–51 ms | 10 ms | 0.20 |
| `step_simulation(10)` | 208–211 ms | 50 ms | 0.24 |
| `simulate_steps(1)` | 30–33 ms | 5 ms | 0.15 |
| 完整的迴圈，每步一次（讀狀態 → 算 PD → 送 effort → `simulate_steps(1)`） | 約 47 ms | 5 ms | 0.10–0.11 |

- **慢在 sim_control 每次呼叫的額外負擔：** 請求要排進 Isaac 的主迴圈，然後按 Play、跑 N 個 frame、按 Pause、再多跑 2 個暫停的 frame。每次約 20–27 ms，比模擬本身（播放時一個 frame 約 11 ms）還久。測試程式自己在每步前後各等了 2 ms、5 ms。
- **所以模型在外面時改用等指令節點**（不想在場景裡放程式時，用 2 倍 graph tick）。sim_control 只在需要暫停、重設狀態時用，例如把機身設到實機錄製開始時的姿勢。只用 2 倍 graph tick 時不需要 sim_control，上面那些限制（內建 ROS 函式庫、domain 0）也就不適用。
- **要跑很多次的擬合，兩種方式都太慢。** 改在 Isaac Lab 做（行程內、可以平行），用同一個 `actuator_model` 套件；Isaac Sim 只做最後的驗證。

實測穩定性（PD 在外面算，每 5 ms 一步，`stand.py` 的站姿和增益）：
- 機身從 −0.43 m 升到 −0.10 m，跟 PhysX drive 算 PD 時一樣。
- 皮帶關節 kp 200、kd 20 是穩的，test04 給它的 armature 是 0.94。
- 腳的 J4（4310，kp 10、kd 0.5）在 test04 裡 armature 是 0，會一直抖：最後 0.5 s 最快 12.6 rad/s。只加上 5.4 的步內項（0.0013 kg·m²，不含轉子慣量）就降到 1.15 rad/s，機身 −0.106 m。

5.4 的 armature 修正是必要的。4310 的轉子慣量（I_BW 2000 下從指令看是 0.0025 kg·m²，12，2026-11-24）比步內項大；填進 `dm4310-ideal` 後，J4 的 armature 是 0.00379。

用 `scene_gate.usda` 和現在的 armature（J1 0.0819、皮帶關節 1.318、J4 0.00379）站 20 s（12，2026-11-24）：機身從 −0.41 m 升到 −0.124 ~ −0.126 m，6 s 內穩住；最後 0.5 s 腳的 J4 最快 0.005–0.006 rad/s，手腕 0.011–0.015，其他 0.001；等指令節點 1.00 倍速，沒有一步等不到回覆。

#### 目前的狀態

兩個場景都以 test04.usd 為 sublayer，由 `make_scene.py` 產生，domain 寫在檔案裡（預設是 `docker/robot.env` 的 `SIM_DOMAIN_ID`，空白時 2）。Isaac 由人自己開（選單的 Isaac Sim，或 `isaac-sim.selector.sh` 選 ROS 2 bridge、不勾 Show Console，見 sim_control 那段），開檔、按 Play；程式端只跑 ROS，不碰 Isaac 的啟動和環境。
- `scene.usda`（即時）：只把 graph 的 topic 改到 `/isaac/` 底下。PD 在 PhysX drive 裡算，物理步照 USD。test04.usd 存的物理步是 30 Hz，之後應該提高，例如 240 Hz，畫面 60 Hz 時每個 frame 剛好 4 步。
- `scene_gate.usda`（馬達模型在外面、即時）：等指令節點和馬達模型節點都做好了（上面）。機器人那邊不用改，同一份 bringup 接兩種場景都行。
- `scene_tick2x.usda`、`scene_lockstep.usda`：其他兩種方式，只有實測腳本（`sim_isaac/lockstep_tests/`）。

### 6.2 Isaac Lab

- 不開畫面，多個環境平行執行。
- 只載入 `robot.usd`。地面、物理步、重力寫在它自己的設定裡，數值要跟 `scene.usd` 一致。
- 馬達模型以自訂的顯式致動器實作，每個物理步計算一次，drive 阻尼（5.2）也每步寫進模擬器。隱藏狀態每個環境、每個關節各一份，環境重置時清零。
- Isaac Lab 不經過 ROS：馬達模型和整機模型的傳動部分以 `actuator_model` 套件在行程內呼叫。Isaac Sim 的模型節點是同一個套件外面包一層 ROS，兩邊用同一份權重和程式，比對的結果才能直接用在訓練上。
- 訓練 RL 之前，先建一個測試架的複製品（單一關節加上同樣的負載），用沒拿來訓練的資料確認馬達模型正確。
- 已建立（`sim_isaaclab/`，12，2026-11-24）：Isaac Lab 2.3.2 接桌機的 Isaac Sim 5.1，conda 環境 `isaaclab`。
  - 機器人：跟 Isaac Sim 的場景同一台。`make_usd.py` 寫一個只引用 `test04.usd` 的 `/test04`（ROS graph 關掉）的 USD（不進 git）；test04 跟 `robot/` 的 URDF 和網格完全相同；URDF 之後手動加上的質量（每肢 DC-DC 的 129 g）由 `make_usd.py` 蓋上去（5.6）。物理設定照 test04（TGS、CCD、stabilization、求解器迭代 32 / 1、預設材質的摩擦 0.5 取平均）。關節、站姿、模型包、減速比、kp 和 kd、armature、延遲、輪子模型都由 `robot_config.py` 從 `actuators.yaml` 和模型包讀，算法跟 `make_scene.py --gate` 相同。
  - 致動器：模型包在行程內批次算（`PackageActuator`），MIT 指令延遲 `policy_delay_steps` 再加上模型包自己的延遲，經減速比換到馬達端；輪子跟馬達模型節點一樣在外面顯式算（`WheelActuator`），扭矩上限也從 `actuators.yaml` 讀，不用 USD 的力上限。drive 阻尼的通道（5.2）模型包還沒有，現在不寫。
  - 環境：平地追速度指令，觀測和動作照第 8 節，匯出的 ONNX 帶 `six_leg.policy`，`policy_runner` 直接讀。測試架的複製品還沒建。
  - 步態模仿（`SixLeg-Gait-<步態>-<馬達>-v0`）：test_six_leg 的四種 rule-based 步態由 `export_gaits.py` 匯出成參考軌跡，policy 輸出對參考的修正量（MIT 指令，跟部署的一樣）。馬達模型可以選 ideal、slow、lossy（5.2 的假設模型包），或 mixed（每個環境各用其中一組），用來測 RL 對馬達模型的容忍度（12，2026-11-25）。held-out 的四組只拿來跑。`-Pose` 任務的 policy 另外看得到軌跡在哪（機身位置和朝向的誤差）。匯出時軌跡跟著 policy 放進 ONNX（`six_leg.track`），`policy_runner` 照著播，在 Isaac Sim 由 `track_report` 量，數字跟 `eval_gait.py` 的定義一樣（12，2026-11-26）。

### 6.3 每樣東西放在哪裡

| 東西 | 位置 |
|---|---|
| 幾何、質量、關節極限、簡化的碰撞形狀；比對後辨識出的質量、質心、慣量 | URDF |
| 扭矩和轉速上限、減速比、預設 kp 和 kd、站姿 | `robot/config`；每個關節的馬達、模型包、減速比和名目 kp、kd 在 `actuators.yaml` |
| policy 頻率、動作幅度、隨機化範圍 | `robot/config` |
| MIT 公式、單位換算、運動學、觀測和動作的定義 | `six_leg_core` |
| NSSM 權重（含減速箱的摩擦）、正規化參數、J、步內比例、版本編號 | 馬達模型包 |
| 皮帶比 60/14（J2、J3）、關節方向和零點 | bringup 的 xacro（`SimpleTransmission`）；也是整機模型的固定值 |
| 傳動的資料驅動修正（皮帶彈性、背隙、皮帶和軸承的摩擦）、小皮帶輪的慣量、版本編號 | 整機模型包 |
| 地面的摩擦係數、接觸剛性和阻尼，每種地面一組 | `robot/config`，由 `make_scene.py` 寫進場景 |
| 場景設定 | 場景檔；ROS graph 的 topic、domain、`armature`、接觸參數由 `make_scene.py` 寫入 `scene.usda` |

### 6.4 模擬和實機的比對

目的：同樣的指令下，讓模擬盡量跟實機有一樣的表現。調的對象是整機模型（6.5）：傳動、URDF 的質量參數、接觸參數，以及之後加進模擬的感測器。馬達模型在這時是固定的。

兩種比對，用途不同：

| 比對 | 怎麼做 | 看的是 |
|---|---|---|
| 模型（開迴路） | 錄下實機的指令和回授，把同一串指令每步一筆重播進 Isaac（等指令節點，6.1） | 同一串指令下兩邊的反應差多少；找出是哪個關節、哪種動作不準 |
| policy（閉迴路） | 同一個 policy，用 `experiment policy` 在實機和模擬上各跑一份、同時開始（5.7）；或分別用 `robot.sh`、`isaac.sh` 各跑一次 | 步態、速度、站高等表現有沒有轉移過去 |

工具（5.7）：
- `experiment record`：每台各自錄自己的 stack。每次開始錄一個 bag，連同開始時間和每個來源的檔案、sha256，存在 `experiments/recordings/<編號>_<電腦>/`。模擬那份的錄製還記下模擬當時用的模型：馬達和 IMU 模型節點在 `/isaac/models`（latched）公告自己用的每個模型包（名稱、種類、建立時間、延遲、`model.onnx` 和 `package.json` 的 sha256、哪些關節）、輪子和 IMU 模型的參數、`actuators.yaml` 的 sha256，錄製程式寫進 `experiment.json`，`compare` 也會印出來。
- `experiment compare`：把兩邊的 `joint_states` 依開始時間對齊，逐關節比較位置差、速度差和延遲，輸出 csv 和圖。可以加 `--window FROM TO` 只比其中一段，例如去掉站起來的那段。
- 延遲先把兩邊各自的平均扣掉再找，所以重力造成的下垂算偏差、不算延遲。
- 實測：mock 的實機直接照指令到位；Isaac 那份的 J2 撐著機身、kp 200，左右擺動 0.5 Hz 時落後 270–284 ms，跟直接算的相關係數峰值（300 ms，0.92）一致。

5.7 的「兩者」模式是即時的：
- 用 mirror 時，模擬收到的指令會晚一點，所以只適合用眼睛看。
- 各放一份指令來源時，兩邊同時收到逐筆相同的指令，可以直接比。但即時場景只有約 0.9–1 倍速、ROS graph 每秒 60 個 tick，所以量化的比對仍以錄製重播為準，之後也可以用等指令節點。

錄製重播的流程：

1. 實機跑一段實驗，用 rosbag2 錄下指令（`/mit_controller_<肢>/commands`、`/wheel_controller/commands`）和回授（`/joint_states`、`/dynamic_joint_states`、感測器）。
2. Isaac 暫停，把機身和關節設到錄製開始時的狀態（6.1）。
3. 依錄製的時間，每個物理步餵一筆指令進 Isaac（等指令節點，6.1），錄下模擬的回授。
4. 比較。腿式機器人開迴路跑久了一定會分開，就算模型完美也一樣。所以比的是「從同一個狀態出發，接下來 0.5–2 s」的誤差，加上站高、追蹤誤差這類統計，不比整段軌跡。
5. 調整，出新一版整機模型；用沒拿來調的另一種動作驗證。

要注意：

- **先確認管線沒有多出延遲。**
  - **為什麼：** 延遲不一致時，模型會完全失準（5.3）。
  - **不能直接比對指令：** Isaac 回報的 effort 是關節實際承受的力，不是送進去的指令，所以不能拿指令和回報值逐筆比。
  - **模擬那邊的做法：** 在懸空的關節上每步加一個隨機的小擾動，看它在第幾步之後改變速度，峰值要在下一步（`sim_isaac/lockstep_tests/tick2x_check.py`）。
  - **實機和測試架的做法：** 每一筆資料都記下送出和收到的時間（7.4），再用同樣的擾動方法量。
- **先分辨是馬達還是整機的問題。** 實機上有 DM 的電流回授：把錄下的指令和狀態餵進馬達模型的 A 段，跟實機的電流換算扭矩比（5.3）。A 段對得上、動作卻對不上，問題在整機；A 段就對不上，是馬達進入了模型沒學過的狀況，回測試架補資料，不在這裡調。

- **原因會被搞混。** 摩擦太小、轉子慣量太大、延遲、連桿質量錯誤都會造成類似的誤差。只看總誤差的話，最佳化可能把誤差算到錯的原因上，這組資料很準、換一種動作就不準。所以保留物理結構（τ_MIT、J，網路只學差值），並用不同的動作驗證。
- **量不到的東西學不到。** DM 的編碼器在小皮帶輪那一端，皮帶的伸長和背隙不會直接反映在關節回授上，只能從 IMU、機身姿態間接推（6.5）。
- **模擬要有跟實機一樣的感測器**，訊息格式也要一樣，才比得了 IMU 這類資料。目前 Isaac 有關節狀態、IMU（`scene_gate.usda`，6.1）和機身真值（`/isaac/odom`）。
- **接觸留在 PhysX。** 碰撞偵測和接觸力要在求解器裡每個子步一起算：接觸很硬，在外面顯式計算會反彈；摩擦是限制條件，當成力來算會抖。能調的是參數（`physics:staticFriction`、`physics:dynamicFriction`、`physxMaterial:compliantContactStiffness`、`physxMaterial:compliantContactDamping`），或加修正的外力。
- **輪子已經知道有問題。** PhysX 的 patch friction 會放大滑移轉向（左右輪速差轉彎）時的側向阻力。dynamic model 簡報的四輪車左右輪 7、10 rad/s 跑 6 秒，理論上應該轉 89°，PhysX 只轉了 10°，側向摩擦是應有的 5.5–9.3 倍（p.106–108）。
  - **那個專案的解法：** PhysX 的輪子摩擦設成 0，只負責撐住車重；由外面依滑動速度算庫倫摩擦，加在每個輪子的接地點（p.109）。
  - **我們也會遇到：** 我們的四個輪子轉彎時也會碰到同樣的問題，要評估同樣的做法；它需要場景裡有施加外力的接收端。

### 6.5 整機模型

回答「機器人目前的姿勢和狀態，加上每顆馬達輸出的扭矩，整機會怎麼動」。由四部分組成：

| 部分 | 內容 | 在哪裡 |
|---|---|---|
| 剛體動力學 | 重力、科氏力和離心力、慣性耦合、關節約束、碰撞和接觸 | Isaac（PhysX） |
| 質量參數 | 連桿的質量、質心、慣量。皮帶關節的馬達裝在上一節連桿裡、離關節 107 mm（皮帶兩軸的距離），質量算在那節連桿上 | URDF，比對後辨識修正 |
| 傳動 | 皮帶關節（J2、J3）：位置和速度的比例固定為 60/14；皮帶彈性、背隙、皮帶和軸承的摩擦和損失由資料學出。直驅的 J1 和 4310 的 J4 只有軸承 | Isaac 外面，跟馬達模型在同一個節點裡，以關節扭矩和阻尼送進去 |
| 接觸參數 | 地面的摩擦係數、接觸剛性和阻尼 | `robot/config`，由 `make_scene.py` 寫進場景 |

- **60/14 不調。** 它是齒數比，同步皮帶靠齒嚙合、不會打滑，位置和速度的比例是精確的，固定在 bringup 的 `SimpleTransmission`。資料裡看起來像「比例變小」的現象其實是扭矩損失，由傳動的摩擦項表示；如果去改 60/14，位置換算就錯了。
- **損失不用固定的效率乘數。** 馬達帶動關節時，損失讓輸出變小；關節反推馬達時（例如往下壓），損失的方向相反。所以用跟速度方向有關的摩擦項，也就是扭矩和阻尼兩個通道（5.2）。
- **量到的關節角是馬達端的估計。** DM 的編碼器在小皮帶輪那一端，實機回報的關節角是「馬達角 ÷ 60/14」。它跟大皮帶輪的真實角度差一個皮帶伸長量和背隙，負載越大差越多。所以模擬回報給比對和 policy 的關節角也要是同一個量：傳動部分由關節扭矩算出皮帶伸長，加回 Isaac 的關節角。RL 的觀測同樣用這個量，不用 Isaac 的真實關節角，不然會多出一個 sim-to-real 的差距。要量準皮帶的伸長，就要在大皮帶輪裝編碼器（13）。
- **Isaac 裡皮帶是剛性的。** 轉子慣量直接放在關節上（5.4），皮帶的彈性只影響量到的角度和扭矩損失。皮帶的共振如果重要，要在場景裡把馬達轉子做成獨立的物體、用彈簧連到關節，還沒決定（13）。
- **資料。** 懸空的肢：用逆動力學算出關節需要的扭矩，跟「固定的馬達模型算出的輸出軸扭矩 × 60/14」比，差的就是傳動的損失。整台著地：用 6.4 的重播比對，調質量參數、接觸參數和修正項。
- **版本。** 傳動的修正項、辨識出的 URDF 參數、接觸參數合成一個版本，跟馬達模型包分開管理。

## 7. 測試架和馬達辨識

### 7.1 設備

- 馬達端：送 MIT 五個指令；回授位置、速度、電流換算的扭矩、溫度。
- 負載端：可設定扭矩的磁煞、扭矩計、轉速量測。也可以空載（不接負載）。
- 電源端：母線電壓和電流。

### 7.2 安全規則

- kp 和 kd 不同時為 0。純扭矩指令一旦空載或打滑，轉速沒有任何限制。
- 需要給固定扭矩時，優先用角度偏移產生（τ = kp × 角度差）；萬一鬆脫，最多只轉 τ ÷ kp。
- 程式內有看門狗：轉速、轉過的角度、溫度超過門檻就送失能指令。
- 上電前磁煞先設在鎖死；從額定扭矩的 10% 開始逐步增加。
- **激勵訊號要先規劃，再送出：**
  - 先預測會擺多大，再決定振幅，讓動作留在安全範圍內。
  - 加上淡入、限制變化率、超過門檻立刻中止；等機構靜止了才開始錄。
  - isaac_motor_control 的 `signals.py`（`fit_to_travel`、`predict_peak`、`limit_slew_rate`）和 `data_collection.py` 已經有這些，要移植到 `actuator_model`。

### 7.3 實驗項目

以 τ_ff = 0 為主，因為 RL 的用法就是 τ_ff = 0。

| 實驗 | 做法 | 得到什麼 |
|---|---|---|
| 空載 | 不接負載，等速和梯形軌跡，正反兩個方向，冷熱機 | 減速箱摩擦對轉速、空載最高轉速（受母線電壓限制） |
| 鎖死、測扭矩 | 磁煞鎖死，改變 q* | 指令扭矩對實際扭矩、飽和、實際 kp |
| 穩態格點 | 等速轉動，磁煞打滑；轉速 × 磁煞扭矩 × 冷熱機 | 摩擦對轉速、效率 |
| 最大扭矩 | 各轉速下磁煞加載到馬達維持不住 | 扭矩-轉速曲線 |
| 動態 | 磁煞固定在幾個扭矩；50 Hz 更新的隨機階梯、掃頻、低速換向 | NSSM 的主要訓練資料 |
| 慣量 | 正弦和加減速，空載做一次、接上磁煞（放開）做一次；回授扭矩對角加速度做最小平方法（扣掉摩擦）。另用 `dm_bench.py pulse`（1 kHz 的前饋扭矩脈衝）量從指令看的慣量 | 空載：馬達自己的 J，跟驅動器辨識的值（暫存器 0x0C × 減速比²）對照；從指令看的 J（電流環少給的扭矩算在裡面，12，2026-11-24）是模型包和 armature 用的值。接磁煞：負載側的慣量，閉迴路檢查要用 |
| 長時間保持 | 額定扭矩持續數分鐘 | 溫升、扭矩隨溫度的變化 |
| 驗證 | 重播模擬裡的關節扭矩和轉速曲線 | 不拿來訓練，只檢查模型 |

最後另外做一小段 τ_ff 的實驗（磁煞鎖死、保留 kd），單獨量出扭矩比例，供之後加重力補償時使用。

### 7.4 訓練時要注意

- 資料重新取樣成固定的 5 ms。每一列的扭矩是該列區間內的平均，不是瞬時值；角加速度由下一列的轉速事後計算。
- J 的初值用驅動器辨識的值（暫存器 0x0C × 減速比²）。訓練後跟它、以及 7.3 慣量實驗的最小平方法比對。
- 用整段滾動的誤差訓練。
- 資料要盡量涵蓋關節在機器人上會遇到的情況。測試架的負載慣量小，只用輕負載訓練的模型很少看到扭矩長時間飽和，所以要用磁煞加大扭矩，把飽和、低速大扭矩的情況做出來。
- 訓練完除了看扭矩誤差，還要做閉迴路檢查：把模型接上已知負載重播，跟記錄的運動比對。
- **測試架的資料走跟實機一樣的路徑錄：** 經過 ros2_control 和 `damiao_hardware`，CAN 一樣 100 Hz。
  - 每一筆記下送出和收到的時間（`time_actual`），另外存理想的時間軸 `time_ideal`（步數 × dt），格式照 isaac_motor_control。
  - 訓練前先做延遲檢查，確認延遲是固定的，而且跟模型包裡的延遲參數一致（5.3、6.4）。

### 7.5 機器人上的資料

測試架只看得到馬達和減速箱。皮帶、軸承和整台的動態要在組好的機器人上取得，而且不逐一量每個摩擦來源，整包由資料學出。這些資料只拿來訓練整機模型（6.5），馬達模型此時固定不動：

| 實驗 | 做法 | 用途 |
|---|---|---|
| 懸空的肢 | 機器人架起來（或只動一肢），隨機階梯、掃頻、低速換向、停住；換幾種姿勢；冷機和熱機 | 由 q、q̇、q̈ 和 URDF 以逆動力學算出關節需要的扭矩，跟固定的馬達模型算出的扭矩比，得到傳動的損失（6.5） |
| 整台 | 站立、蹲起、行走等，錄下指令和所有回授 | 重播比對、微調模型（6.4） |
| 驗證 | 沒拿來訓練的另一種動作 | 只檢查，不訓練 |

- q̈ 由位置微分而來，雜訊大；離線處理可以前後一起濾波。
- 懸空時沒有接觸力，逆動力學才算得準；著地的資料只能用重播比對。
- 資料要涵蓋 policy 會用到的範圍（轉速、負載、姿勢、溫度），模型只學得會資料裡出現過的情況。

## 8. 強化學習

| 項目 | 內容 |
|---|---|
| 觀測 | IMU 的角速度和重力方向、q、q̇、上一步動作、速度指令、高程取樣（爬樓梯時） |
| 動作 | q* = 站姿 + 幅度 × 動作；q̇* = 0、kp 和 kd 固定、τ_ff = 0；輪子給速度 |
| 頻率 | 50 Hz |
| 隨機化 | 質量和質心、地面摩擦、kp 和 kd、`armature`、馬達出力、延遲 |
| 部署的格式 | ONNX，一個輸入（觀測）、一個輸出（動作）。觀測和動作的定義（項目和順序、scale、default 姿勢、kp、kd）以 JSON 寫進模型的 metadata `six_leg.policy`，或放在旁邊同名的 `.json`。觀測項目用 Isaac Lab 的名稱（`base_ang_vel`、`projected_gravity`、`velocity_commands`、`joint_pos_rel`、`joint_vel_rel`、`last_action`）。實機和模擬都用 `six_leg_control` 的 `policy_runner` 執行（格式見它的 README） |

- 觀測只用實機有的感測器。機身的線速度實機量不到，不放進觀測。
- 步態 policy 另外看機身在軌跡上的位置和朝向（`-Pose` 任務的 `track_error`）。實機上用狀態估測的位姿（`policy_runner` 的 `pose_source:=odom`）。
  - 估測可以慢、可以吵：延遲 0.5 s、2 Hz、雜訊 10 cm／10° 都不影響。
  - 但一整段步態（25–45 s）裡不能漂：絕對位置要準到幾個百分比，航向要準到幾度。位置的比例誤差會一比一變成走錯的距離，trot 在航向漂 0.5°/s 時就跟不看軌跡一樣（12，2026-11-26）。
- 預計的 policy：直走、轉彎、爬樓梯、起身，每種動作一個，之後再加。
- **切換由動作選擇（演算法）決定**（第 3 節），不由模型決定。切換只在 policy 步的邊界上做；新的 policy 從上一個留下的狀態接手，所以訓練每個 policy 時，起始狀態要涵蓋其他動作會留下的姿勢和速度，`last_action` 在切換時重設。
- `policy_runner` 要能同時載入多個 policy、依動作選擇的輸出切換（現在一次只跑一個檔案）。每個 policy 自帶觀測和動作的定義（`six_leg.policy`），所以不同動作的 policy 觀測可以不同。
- 之後再評估：雙臂離地時加重力補償、把估計的輸出扭矩加進觀測。

### 8.1 先 BC 再 RL

不直接從頭練 RL：先用 behavior cloning（BC）學出選好的步態，再以 BC policy 當老師訓練 RL，讓動作照想要的方式。

```
示範資料 ──▶ BC policy ──(老師)──▶ RL（Isaac Lab）──▶ policy ──▶ isaac.sh、robot.sh
```

- **示範資料的觀測和動作，必須跟 RL policy 的定義完全一樣**（上表）。動作空間固定了 kp、kd，而且 q̇* = 0、τ_ff = 0；用別的方式產生的步態（不同的 kp、kd，或有 q̇*、τ_ff）表達不出來，BC 就學不像。所以產生步態的程式要限制在同樣的動作空間裡，不然就擴大動作空間。
- **定義只有一份。** 觀測和動作的定義放在 `six_leg_core`，錄示範的 ROS 節點、BC 訓練、Isaac Lab 環境都用它；匯出 policy 時由它寫出 ONNX 的 `six_leg.policy`，部署端（`policy_runner`）只讀模型帶的那份。所以每個 policy 自己帶著定義，不同版本可以並排比較（5.7）。`six_leg_core` 還沒建立，目前觀測項目的算法寫在 `six_leg_control/policy.py`。
- **示範的來源：** 步態程式在 Isaac Sim 裡跑（資料乾淨，要多少有多少），或在實機上跑（動力學是真的）。兩邊的 topic 一樣，同一個錄製節點都能用。在 Isaac Sim 錄時，用跟 RL 同一版的馬達模型包和整機模型。
- **老師的權重隨訓練降低。** BC policy 在示範沒涵蓋的狀態下給出的動作很差，RL 一探索就會走進這些狀態。在意的是步態的樣子時，也可以改成獎勵「追蹤參考步態」，不要求模仿 BC 的動作，比較不受老師的錯誤牽連。
- 老師和學生都在 Isaac Lab 的行程內執行，所以 BC policy 要匯出成可以批次執行的 torch 模型。
- **多種動作：** 一種動作一個 policy，每個各自用自己的示範資料做 BC、再訓練 RL；由動作選擇（演算法）切換，不做「把要哪種動作當成輸入」的單一 policy。

### 8.2 模型版本和 sim-to-real 的循環

1. 在測試架上把馬達模型做到準確的標準，固定成一版（5.3）。
2. 用固定的馬達模型，以 6.4 的比對調整機模型，直到模擬跟實機夠接近，固定成一版（6.5）。
3. 用這兩版訓練 BC 和 RL；policy 記下兩個版本。
4. 在實機上跑。表現不好時，先做閉迴路比對（同一個 policy 在實機和模擬上各跑一份，5.7），確認問題出在轉移；再用開迴路比對找出哪裡不準。A 段對不上是馬達模型，回到 1；A 段對得上、動作對不上是整機模型，回到 2。

## 9. 上下翻轉

翻面等於整台機器人繞前後軸轉 180°：前後不變，左右互換，上下互換。機構上下對稱，所以同一個 policy 兩面都能用，只需要一層對應。

| 項目 | 翻面後 |
|---|---|
| 肢體 | 左右互換 |
| 關節角度、輪子轉向 | 互換後部分關節變號，由 URDF 的關節軸決定 |
| IMU | 左右軸和上下軸的分量變號 |
| LiDAR、GPS | 改用翻面後朝上的那一顆 |
| 照地板的 ToF | 改用翻面後朝下的那一對 |
| 深度相機 | 前後不變，畫面倒過來 |

實作：

- 對應表由工具從 URDF 產生，不手寫。
- 控制器永遠使用正立的編號；翻面對應層夾在控制器和馬達層之間。
- 多發佈一個「正立機身」的座標系。感知和導航以它為基準，不需要為翻面修改。
- 用 IMU 的重力方向分成正立、倒立、過渡三種狀態。過渡狀態（側躺、翻滾中）停用行走 policy，改用起身動作，往比較近的那一面站起來。對應表只在過渡狀態切換。

機構設計要滿足：

- 關節極限對零點對稱。
- 夾爪若不是上下對稱，roll 關節的行程至少 180°。
- 質量分布上下對稱。

## 10. 感測器

| 感測器 | 數量和位置 | 用途 | 屬於哪一層 |
|---|---|---|---|
| IMU：Yahboom CMP10A | 1，夾在兩片板子中間 | 角速度、重力方向 | RL 輸入、狀態估測 |
| 馬達回授 | 每個關節 | q、q̇；腿和輪的里程計 | RL 輸入、狀態估測 |
| 深度相機：RealSense D455 | 2，前、後 | 前後的高程圖、障礙物 | 地形感知、導航 |
| 3D ToF：DFRobot SEN0581 | 4，上下各 2，照地板 | 補深度相機的近距離盲區 | 地形感知 |
| 2D LiDAR：YDLIDAR T-mini Plus | 2，上下各 1，有保護棚 | 朝上那顆做定位建圖和避障 | 導航 |
| GPS：u-blox MAX-M10S | 2，上下各 1；接身體裡的 Arduino Mega 2560 | 朝上那顆做室外粗略定位 | 狀態估測 |
| 紅外線測距：GP2Y0A02YK0F | 6，每肢腳踝；類比輸出由同一塊 Arduino Mega 讀 | 腳前方的障礙、落差 | 安全層 |

接法：

```
AIPC USB 3 ── D455（前）
AIPC USB 3 ── D455（後）
AIPC USB 3 ── 感測器 hub（有電源、Multi-TT）─┬─ IMU CMP10A（自己的 USB，CP2102）
                                              ├─ ToF SEN0581 ×4（各自的 USB）
                                              ├─ LiDAR T-mini Plus ×2
                                              └─ Arduino Mega 2560（CH340）─┬─ GPS ×2（UART：Serial2、Serial1）
                                                                            └─ 紅外線 ×6（類比：A0–A5）
AIPC USB 2.0 ── CAN hub（Multi-TT）── USB2CAN ×6（5.6）
```

- **只有本來沒有 USB 的小感測器集中到 Mega。** GPS（UART）和紅外線（類比）資料少、慢一點沒關係，由 Arduino Mega 用自己的時鐘標時間，整理成一個封包串經它的 USB 送給 AIPC，省下轉接器和 USB 裝置。Mega 是通用的集線板（`hardware/boards/mega_hub`）：韌體不認識感測器，只照 AIPC 的設定轉送 UART 的 bytes、讀類比腳（mV，板子的 ADC 細節留在韌體）；它們之間的 sensor hub 協定不綁 Mega，換集線板時只要新韌體講同一套協定。AIPC 端的 `mega_hub_node.py` 管板子，每個感測器是它自己 package 的外掛（GPS：`ublox_max_m10s/hub_gps.py`，紅外線：`gp2y0a02_ir/hub_ir.py`），接了什麼寫在 `six_leg_bringup/config/mega_hub.yaml`。發布 `/gps_up/fix`、`/gps_down/fix`（NavSatFix）和 `/ir_<肢>/range`（Range），stamp 換到 AIPC 的時鐘（Mega 的時鐘慢 0.65%，用最近 30 s 擬合偏差和漂移）。
- **其他的各自走 USB：**
  - IMU 是 policy 一定要有的輸入，要最短的路徑，也不能因為 Mega 當機一起斷；裝了金屬殼也只能用 USB。
  - ToF 每顆 100×100 深度圖，每秒 10 幀；模組照自己的速度每秒送約 15 幀（沒有新的就重送，約 150 kB；小螢幕輸出要關掉，否則只送得出約 7 幀），4 顆約 4.8 Mbps，Mega 跟 AIPC 之間（USB 轉序列，500 kbaud）裝不下，大資料也會擋住小資料。驅動是自己寫的 `a010_node.py`（`hardware/sensors/sen0581_tof`），發布深度影像和點雲，同樣由 `driver_port.py`（node `tof_port`）啟動。
  - LiDAR、D455 有現成的驅動。LiDAR 用 YDLIDAR 官方的 `ydlidar_ros2_driver`，Jazzy 沒有 apt 套件，機器人 image 從原始碼建（固定 commit）；每顆一個 node，`/lidar_up/scan`、`/lidar_down/scan`，10 Hz（`hardware/sensors/ydlidar_tmini_plus`）。它的 SDK 開序列埠時不上鎖，所以由 `six_leg_bringup` 的 `driver_port.py`（node `lidar_port`）先鎖住序列埠（flock，跟 `hw_transport::SerialPort` 一樣）再啟動驅動，結束了 2 s 後重開；`devices` 的 `r` 讓它停掉驅動、放開序列埠，給 `tmini_ui.py` 用。D455 用 Intel 的 `realsense2_camera`（Jazzy 有 apt 套件），每台一個 node，`/camera_front/...`、`/camera_back/...`，depth 和 color 848×480、30 Hz，依相機序號分前後（`hardware/sensors/realsense_d455`）；同樣由 `driver_port.py`（node `camera_port`）啟動，`r` 停掉驅動給 `realsense-viewer` 用；驅動啟動後 30 s 內沒有 `color/camera_info`，`driver_port` 重開它（相機啟動時沒回應，驅動不會自己結束）；收到後就不再檢查。
- **時間同步不靠集中：** IMU 在 controller_manager 的迴圈裡跟關節狀態同一個週期讀；D455 有硬體時間戳記；LiDAR 每圈 6–12 Hz，差幾 ms 沒有影響。真的要更準時，用 GPS 的 PPS 或觸發線。
- **序列埠的固定名稱：** 感測器的 `ttyUSB*`、`ttyACM*` 由 `robot.sh usb_names` 固定成 `/dev/six_leg/<名稱>`（udev 的 symlink）。
  - 序號在插著的裝置裡唯一，就用 VID:PID 加序號認，插哪個孔都行；否則用插的 USB 孔認。便宜的 USB 轉序列晶片常常序號都一樣（IMU 和 LiDAR 轉接板的 CP2102 都是 0001），同款的要全部插著再命名。CP2101–CP2104 的序號可以重寫（`robot_image/hardware/udev/cp210x_serial.py`，只改序號，VID/PID 不動），寫成各自不同的就能用序號認，不用綁 USB 孔。
  - 每台電腦各自命名，紀錄在 `docker/usb_names/<主機名稱>.json`（進 git），規則裝在主機的 `/etc/udev/rules.d/99-six-leg.rules`（要 sudo）。工具本身是通用的 `robot_image/hardware/udev/usb_names.py`，`robot.sh usb_names` 給它這台的資料夾名稱（`six_leg`）和紀錄的位置。機器人的 container 掛著 `/dev`，看得到這些名稱。
  - D455 不是序列埠，driver 用相機序號分前後；USB2CAN 也照這個命名成 `can_<肢>`（5.6）。
- **D455 各接 AIPC 一個 10 Gbps 的孔**，不經過 hub。
- **感測器 hub 一定要有外接電源：** LiDAR 開機瞬間每顆 0.84–1.0 A、運轉 0.34–0.48 A（原廠建議每顆 5 V 1 A），加上 4 顆 ToF，要 4 A 以上；或者 LiDAR 改由機身的 5 V 供電。也要 Multi-TT：ToF 和 USB2CAN 一樣可能是 full-speed 裝置。
- **Mega 的接法**（`hardware/boards/mega_hub`）：GPS 模組板只拉出 UART，GPS（上）接 Serial2（D16、D17），GPS（下）接 Serial1（D18、D19），都是硬體 UART。Mega 是 5 V 邏輯、GPS 是 3.3 V，Mega 的 TX 經 1.5 kΩ / 2.2 kΩ 分壓接 GPS 的 R。Mega、GPS、紅外線都由 Mega 的 USB 5 V 供電，約 0.3–0.4 A。
- **GPS 天線離 USB 3 遠一點：** USB 3 的線和 hub 有寬頻雜訊，可能干擾 GPS（1575 MHz）。
- AIPC（PN54）約有 6 個 USB：前面 2 個 10 Gbps Type-A 加 1 個 Type-C，後面 1 個 USB4、1 個 10 Gbps Type-A、1 個 USB 2.0（依型號），上面用掉 4 個。

已知的限制：

| 感測器 | 限制 | 對策 |
|---|---|---|
| T-mini Plus | 只有 2D。機身傾斜時掃描平面跟著傾斜；爬樓梯時定位會失效 | 用 IMU 補償，傾斜過大的資料丟掉；樓梯段改用里程計，到達後重新定位 |
| T-mini Plus | 保護棚的支柱遮住固定角度 | 濾波時遮掉 |
| D455 | 約 0.5 m 以內量不到 | 由 SEN0581 補 |
| SEN0581 | 100×100 像素、約 1.5 m 以內；紅外線式 | 室外強光下要實測 |
| CMP10A | 出廠 9600 baud、10 Hz | 設成 230400 baud、200 Hz 存進模組，實測 200.5 Hz（`hardware/sensors/cmp10a_imu_hardware`） |
| CMP10A | 陀螺儀靜止約 5 s 後輸出剛好 0（模組重新估偏差），設定關不掉 | 站著時本來就是 0；慢轉 2.8 °/s 實測不會被吃掉 |
| CMP10A | 磁力計靠近大馬達 | 不用它判斷方向 |
| GP2Y0A02YK0F | 量程 20–150 cm，20 cm 以內讀值會反折 | 不能量腳底離地距離；需要時改用短量程型號 |
| GP2Y0A02YK0F | 類比線從腳踝穿過整條肢體到身體，旁邊是 48 V 的馬達電源線 | 絞線或遮罩線、地線單獨拉回 Mega、輸入端 RC 濾波；雜訊太大時改成每肢腳踝一顆 MCU、送上該肢的 CAN（`hardware/sensors/gp2y0a02_ir`） |
| MAX-M10S | 精度為公尺等級，沒有方向資訊 | 方向由移動軌跡或定位建圖取得 |
| 整體 | 沒有 3D LiDAR，機身兩側沒有高程資料 | 規劃時避免在樓梯上側移 |

功能對應：

| 功能 | 做法 |
|---|---|
| 平衡、平地行走 | RL，只用 IMU 和馬達回授 |
| 爬樓梯 | 爬樓梯 policy（RL）加上高程取樣；地形感知用深度相機和 ToF 偵測前方的樓梯，動作選擇（演算法）切到爬樓梯 policy |
| 導航 | 2D LiDAR 定位建圖加路徑規劃，輸出速度指令 |
| 避障 | LiDAR 和深度資料建代價地圖，區域規劃 |
| 安全 | 傾角過大、落差、近物、馬達過熱、通訊中斷時限制速度或進入阻尼模式 |

模擬的分工：

- Isaac Lab 只模擬 IMU 和射線取樣的高程，不計算相機畫面。
- Isaac Sim 加上 LiDAR、深度相機、IMU，用來測試定位、導航、高程圖接上 policy 之後的整體表現。
- GPS、ToF、紅外線用簡單的方式模擬：真實位置加雜訊、射線測距。

## 11. Repo 結構

機器人軟體分三層 image：`ros_jazzy_base_image` → `ros2_control_image`（ros2_control、`mit_controller`、開發板抽象層 `hw_transport`、通用 bringup）→ 機器人 image（`robot_image/`）。通用的規則見 [ros2_control_image](https://github.com/jcjcjc0705/ros2_control_image)。

```
six_leg_robot/
├── docs/                    架構、scene.usd 檢查表、測試架步驟
├── robot/                   = ROS 套件 six_leg_description：urdf、meshes、config；模擬、訓練、實機共用這一份
│                            （config/actuators.yaml：每個關節的馬達、模型包、減速比）
├── robot_image/             機器人 image：只讀寫硬體，不含功能
│   ├── Dockerfile           FROM ghcr.io/jcjcjc0705/ros2_control_image
│   ├── hardware/            開發板、馬達、感測器、模擬後端，每種一個資料夾（母版在 hardware_library）；
│   │                        udev/ 是感測器序列埠的固定名稱（主機用的工具，不是 ROS 套件，每台電腦一份紀錄）
│   └── six_leg_bringup/     哪個關節接哪顆馬達、哪條匯流排、轉接器序號（5.6）；controller；launch；`joint_tui`（經 ros2_control 的操作介面）；
│                            `state_monitor`（馬達、IMU 和 LiDAR 的 diagnostics）、`foxglove/` 的 Foxglove 版面
├── docker/                  啟動：compose/ 每個服務一個檔（robot、sim、both、dev），scripts/ 每個一支 script
│                            （robot.sh、mock.sh、isaac.sh、sim.sh、both.sh、dev.sh），
│                            robot.env 是目前接線的關節和 ROS domain，dev/ 是 dev image（機器人 image 加 onnxruntime）
├── experiments/             指令序列（CSV）和 policy（ONNX）、錄製，`ros2 run six_leg_control experiment` 讀寫這裡
├── six_leg_core/            純 Python：MIT 公式、運動學、翻面對應、觀測定義
├── actuator_model/          馬達模型：理想模型、NSSM 訓練和匯出、模型包（含 ONNX，export_onnx.py）
├── bench/                   測試架：模擬測試架、閉迴路檢查；之後加實驗腳本、記錄、看門狗
├── sim_isaac/               scene.usda、scene_gate.usda（make_scene.py 產生）、等指令節點 step_gate.py、範例
├── sim_isaaclab/            Isaac Lab：機器人設定（six_leg_lab）、模型包的致動器、RL 環境、訓練和匯出的腳本；之後加測試架複製品
├── ros2_ws/src/             功能層，執行時 bind mount 進機器人 container，不進 image
│   ├── six_leg_control/     指令來源（已建立）：序列播放、ONNX policy、一起開始（5.7）；之後加鍵盤控制 UI
│   ├── six_leg_orientation/ 翻面對應層、正立機身的座標系
│   ├── six_leg_safety/      行為層的安全：傾角、落差、近物
│   ├── six_leg_estimation/  狀態估測
│   ├── six_leg_perception/  高程圖、樓梯偵測
│   ├── six_leg_navigation/  定位建圖和導航的設定
│   └── six_leg_behavior/    任務流程
├── tools/                   產生翻面對應表、檢查對稱性
└── tests/                   six_leg_core 的單元測試
```

原本規劃在 `ros2_ws` 的 `six_leg_msgs`（MIT 指令由 `mit_msgs` 提供）、`six_leg_hw` 和 `six_leg_sensors`（改為 `robot_image/hardware/` 的資料夾）、`six_leg_actuator_sim`（改為 `hardware/sim/`）、`six_leg_bringup`（移到 `robot_image/`）都不再需要。保命的安全（通訊逾時進阻尼、過溫、位置超出範圍）在機器人層的 plugin 裡；功能層的 `six_leg_safety` 只管行為。

依賴規則：

- `six_leg_core` 不 import 其他任何一層，只依賴 numpy。
- 只有 `sim_isaac` 和 `sim_isaaclab` import Isaac；只有 `ros2_ws` 和 `robot_image` import ROS；只有 `actuator_model` 和 `sim_isaaclab`（Isaac Lab 本身就是 PyTorch）import PyTorch。
- 功能層要的 Python 函式庫（例如 onnxruntime）裝在 dev image（`docker/dev/Dockerfile`），不裝進機器人 image。
- `robot_image` 裡沒有任何功能或演算法，對外只有 topic、action 和 service。
- `six_leg_core` 和 `actuator_model` 做成可安裝的套件，要裝進三個 Python 環境：ROS 用的系統 Python、Isaac 自帶的 Python、訓練用的環境。

| 進 git | 不進 git |
|---|---|
| URDF、網格、設定檔、程式、文件 | `robot.usd` |
| `scene.usd` | 測試架的原始資料、訓練結果 |
| 匯出的馬達模型包 | colcon 的 build、install、log |

## 12. 實作階段

| 階段 | 內容 | 前提 |
|---|---|---|
| 1 | 設定檔、`six_leg_core`、理想馬達模型、場景、模型在外面時的執行方式（等指令節點，6.1）、抬腳測試 | 機構圖 |
| 2 | 測試架實驗、訓練 NSSM | 馬達到貨 |
| 3 | Isaac Lab：測試架複製品、BC 和 RL 的環境、訓練（8.1） | 階段 1、2 |
| 4 | policy 節點、CAN 節點、翻面對應層、安全層 | 實機 |
| 5 | 感測器、狀態估測、高程圖、導航、任務流程 | 階段 4 |

安全層從階段 1 就要有最基本的版本，之後逐步增加規則。階段 4 之後進入 8.2 的循環：比對、調模型、重新訓練。

目前進度（2026-10-13）：`actuator_model/` 已經寫好，包含理想致動器、NSSM 的訓練和匯出、模型包。真實測試架還沒有，所以用 `bench/synthetic_bench.py` 模擬一個測試架來驗證流程。用法和結果見 `actuator_model/README.md`。

目前進度（2026-11-16）：階段 4 的機器人層先做好了。`robot_image/` 可以建出機器人 image：整台（6 肢 24 顆 DM、4 個輪子）在 mock 硬體上 100 Hz 跑起來；測試台（lf 的 J2、J3 和輪子）在實機上以 `docker compose --env-file bench.env up -d robot` 跑起來。bringup 的 `joints` 參數只列出已接線的關節，組裝到一半也能跑。`hardware/` 裡 USB2CAN、DM、OID 輪子、Isaac Sim 後端可用，夾爪和所有感測器是空的資料夾，各有 README 寫要做什麼。Isaac Sim：`docker compose --env-file isaac.env up -d robot` 接上 host 上的 Isaac Sim 5.1（test04.usd），以 six_leg_test 的站姿和增益送指令，機身從垮下的 z −0.42 m 升到 −0.13 m 並維持。

目前進度（2026-11-18）：測試台改用 48 V（GPS-3303 串聯）。兩顆 10010 和輪子實測正常：`/joint_states` 100 Hz；10010 以 kp 20、kd 1 緩慢移動 0.3 rad，停住時誤差 −0.043／−0.030 rad（24 V 時 0.03–0.07 rad）；輪子指令 3 rad/s，平均 2.98 rad/s；OID 回報匯流排 47–48 V，沒有故障。以 SIGINT 結束後兩顆 10010 都回報失能、無故障。轉速：兩顆 10010 空載以 kp 20、kd 4 加速度前饋追梯形軌跡（加減速 30 rad/s²，在 ±11 rad 之間），5／10.47／13／15 rad/s 正反兩個方向都追到，實測與指令差 ≤ 0.04 rad/s，追蹤落後 ≤ 0.27 rad；等速時的力矩約 1.0（5 rad/s）到 1.7–2.2 N·m（15 rad/s），都是減速箱摩擦。帶負載的轉速沒有測：GPS-3303 串聯最多 144 W，10010 額定點（40 N·m、100 rpm）的機械功率就約 420 W。這些動作的加減速慢，沒有看到回生把電壓推高；OID 的電壓讀數只有整數精度，也不是每個週期都更新，量不到瞬間的尖峰。

目前進度（2026-11-18，lockstep）：
- 在 domain 42、不開視窗的 Isaac 上，用 `isaacsim.ros2.sim_control` 從 container 推進 test04（物理步和 frame 都設 200 Hz）。
- 完整的 lockstep 迴圈約 0.10–0.11 倍即時；PD 在外面算時機器人站得起來，4310 的 J4 要加上 armature 才不會抖（數字見 6.1）。
- 測試腳本放在 `sim_isaac/lockstep_tests/`。

目前進度（2026-11-18，2 倍 graph tick）：
- 照 isaac_motor_control 的做法，物理 200 Hz、frame 400 Hz（`scene_tick2x.usda`）、按 Play、外面算 PD。
- 0.24 倍即時，是 sim_control 推進的 2.3 倍；沒有多出延遲；先開程式或先按 Play 都一樣；結果可以重現（數字見 6.1）。
- 模型在外面時改用這個方式。

目前進度（2026-11-19，等指令節點）：
- 用 PhysX 每一步之前的時機，做了等指令節點的測試版；外面跑 NSSM、機構、輪子、RL policy 的代用品。
- 物理 200 Hz 時，frame 40 Hz 以下就能跑到 1.00 倍，開不開視窗都是；每一步約 1.5 ms，沒有逾時（數字見 6.1）。
- 正式版要做成 script node 寫進場景。

目前進度（2026-11-19，指令來源和兩台電腦）：
- `six_leg_control`：序列播放（`command_player`）、ONNX policy（`policy_runner`）、一起開始（`experiment_start`）。`ros2 run six_leg_control experiment` 在每份 stack 旁邊各跑一份。
- `sim.sh`：只有 `/sim` 那份，給模擬那台用；`both.sh` 的 mirror 可以關掉（`MIRROR=false`）。
- 啟動前會在 ROS domain 上檢查有沒有另一份 stack（另一台電腦也算）；沒有標籤的機器人 container 算另一種模式。
- 在同一台電腦上、兩份 mock stack 實測：兩份在開始時間後 0.1 ms 開始，關節狀態對齊在 1 ms 內；拒絕開始的檢查有效；代用 policy 每步約 1.9 ms（數字見 5.7）。
- Isaac 的 odom 角速度是世界座標（實測）。

目前進度（2026-11-19，等指令節點正式版、錄製）：
- `make_scene.py --gate` 產生 `scene_gate.usda`：
  - 等指令節點以 ScriptNode 寫進場景。
  - 場景原本的關節路徑關掉。
  - armature 由 `actuators.yaml` 和模型包算出。
- 馬達模型節點跟模擬那份 stack 一起啟動，每步跑 ONNX 模型包。模型包加了 `dm10010-ideal`、`dm4310-ideal` 和 `model.onnx`。
- 不開視窗和開視窗都是 1.00 倍，每一步都有回覆，機器人站得住（數字見 6.1）。
- `experiment record`、`compare`：每次開始各錄一份，事後對齊比較（6.4）。

目前進度（2026-11-19，joint_tui）：
- `six_leg_bringup` 加了 `joint_tui`（機器人 image：`robot.sh` 進去後 `ros2 run six_leg_bringup joint_tui`，模擬那份 `sim.sh exec` 進去，自動是 `/sim`）：列出 stack 讀到的每顆馬達，經 ros2_control 控制，stack 不用停、不佔 USB2CAN；只監看時不開指令 topic，接手前檢查有沒有別的程式在送。`dm_tui.py` 留給 debug 模式讀寫暫存器。
- 在模擬那份（28 個關節）測過：種類標示正確；接手後每秒 50 則、每則整肢；左前腳 J4 的目標移 0.2 rad，跟著走到；左前輪 2.00 rad/s；交還後送一次阻尼就停；有序列來源在等時拒絕接手。

目前進度（2026-11-19，整隻左前腳上測試架）：
- 左前腳整隻接上測試架：J1–J3 三顆 DM-J10010、J4 一顆 DM-J4310，加上輪子，24 V，都空載固定，沒裝皮帶。ID 照 5.6 設好（J1 1／0x11、J4 4／0x14），存進 flash，斷電重開後確認。
- `robot.sh` 以整隻腳啟動：四顆 DM 的 Master ID 檢查都過，4310 讀到 PMAX/VMAX/TMAX 12.5 rad／30 rad/s／10 N·m，`/joint_states` 100 Hz，0 故障。
- 每個關節輪流在原位附近做 ±0.1 rad、0.2 Hz 的正弦（kp 從 0 漸增）：
  - 10010 用 kp 10 時三顆都推不動（出力 1.1 N·m）；kp 30 時動了 0.076–0.145 rad（指令 0.2 rad），追蹤誤差 rms 約 0.047 rad，出力 2.2–3.0 N·m，是卡住、推開、衝過頭的走法（指令最快 0.13 rad/s，實際衝到 0.6–0.75 rad/s）。減速箱的靜摩擦約 2–3 N·m，J3 最緊。
  - 4310 用 kp 6 時動了 0.16 rad，誤差 rms 0.018 rad，出力 0.17 N·m：`damiao_hardware` 控制 4310 可用。
  - 輪子 2 rad/s 量到 1.95。
- 四顆的 TIMEOUT 都還是 0，4310 的欠壓保護是 15 V（手冊建議 20 V），都還沒改。
- `dm_motor.py` 的 `set_can_id` 修了兩個問題：改 ID 後馬達用新 ID 回覆，舊的寫法會誤報失敗；同時存檔時存檔指令送到舊 ID。

目前進度（2026-11-19，實機和模擬分開）：
- 實機和模擬各用一個 ROS domain（`ROS_DOMAIN_ID`、`SIM_DOMAIN_ID`），平常互相看不到；場景改到模擬的 domain（預設 2）。
- `experiment pair`（`pair_bridge`）：虛實對照時只轉開始時間和 ready。
- `robot.sh`（或 `mock.sh`）和 `sim.sh` 可以在同一台電腦上同時跑，錄製也分 domain；在同一台電腦上預演過（5.7）。
- `pair` 不轉 `/cmd_vel`；手動控制之後寫一個鍵盤操作的 UI（5.7）。

目前進度（2026-11-19，policy 跟著物理步跑）：
- `policy_runner` 加了 `clock:=steps`，馬達模型節點加了 `/isaac/step_policy`：模擬那份的 policy 每 4 個物理步用那一步的狀態和 IMU 算一次，指令就在那一步套用（6.1）。
- `ros2 run six_leg_control experiment` 的模擬那份自動用它；1.00 倍速，沒有跳步。
- 設計原則 7：機器人自己就能跑，桌機只開 Isaac 和訓練。

目前進度（2026-11-19，模擬的 IMU）：
- IMU 改由等指令節點的機身狀態算，100 Hz，經 ros2_control（`IsaacSimImu`、`imu_sensor_broadcaster`）發成 stack 的 `<namespace>/imu`，跟實機的 IMU 之後走同一條路。
- `policy_runner` 在模擬那份預設讀它，不再用 `/isaac/odom` 代替（即時場景還可以用 `experiment policy … --realtime`）。
- 實測數值、和它新舊的限制見 6.1。

目前進度（2026-11-20，左手和夾爪上測試架）：
- 同一組馬達（3 顆 DM-J10010、1 顆 DM-J4310）改當左手：Master ID 改成 0x51–0x54 並存進 flash，`docker/robot.env` 改成左手的關節，USB2CAN 用 `port_arm_l` 指定。之後當腳時再改回 0x11–0x14。
- 終端電阻實測：每顆 10010 內建一顆 120 Ω；4310 和夾爪都沒有。
  - USB2CAN 的終端開著時整條是 30 Ω，接上夾爪就掉幀：讀暫存器只有 62–80% 有回覆，夾爪也沒回應。
  - 關掉 USB2CAN 的終端後是 42 Ω，五個裝置各 50/50。
- 夾爪的地址從 1 改成 5（經夾爪的 USB，撥碼 2 OFF）。回授固定從 0x0A 送出。
- `wheeltec_gripper_hardware` 完成：
  - 位置控制的 plugin 和 `gripper_tui.py`。
  - bringup 的 `gripper_controller`，只有實機和 mock 有；`joint_tui` 可以操作夾爪。
  - test04 把夾爪當成一個剛體，所以夾爪的關節（`arm_l_gripper`，夾爪馬達的角度）加在 bringup 的 xacro。
- 實機測試：
  - stack 同時跑左手四顆 DM 和夾爪，`/joint_states` 100 Hz。
  - 從 ROS 依序送 573°、286°、1764°、859°、20°，都到位，誤差 0.2–1.4°。
  - `joint_tui` 的全開、全閉、步距移動都正常。
  - mock 的整台（兩隻手的夾爪）也跑過。
- 夾爪韌體的實測特性（細節見 `wheeltec_gripper_hardware` 的 README）：位置指令是相對移動，目標讀不到；上電和停止會把目標歸零；指令約 100 ms 後才開始動；停止後「到位」不可靠。

目前進度（2026-11-20，空載辨識）：
- `six_leg_control` 加了 `bench_noload` 和 `bench_analysis`（用法見它的 README）。指令經 mit_controller、`damiao_hardware`，跟實機一樣是 100 Hz（7.4）；每收到一筆 `joint_states` 就算出並送出下一筆指令，跟 policy 一樣。
  - 五種實驗：延遲、靜摩擦、轉速、正弦、自由振盪。
  - kp 從 0 漸增；超出行程或速度上限、故障、60 °C 就切到阻尼。
  - 記錄在 `experiments/bench/`，不進 git。
- 測試台：左手的四顆馬達，空載、各自固定，**24 V**。10010 在 24 V 的空載極速是 7.8 rad/s（48 V 是 15.6），所以轉速只量到 7 rad/s。4310 本來就是 24 V 版。
- 延遲（10010 和 4310 都一樣，31 次步階每次都相同）：
  - 用第 k 筆狀態算出的指令，從第 k+3 筆回授開始看得到。
  - 原因：第 k 筆的狀態是上一個週期送指令時馬達回的，已經舊了約 10 ms；指令下一個週期才寫出去；馬達的回覆是收到指令當下、還沒套用前的狀態。
  - 所以從量到狀態到指令生效約 20 ms，等於 4 個 5 ms 物理步（13）。`joint_states` 送到節點要 0.7 ms，節點送出指令再 0.5 ms，100 Hz 沒有漏掉任何一筆。
- 轉子慣量（輸出軸端，kg·m²）：

  | | 驅動器辨識（0x0C × 10²） | 回授扭矩對角加速度的最小平方法 |
  |---|---|---|
  | J1 base_arm_l（10010） | 0.0518 | 0.041–0.050 |
  | J2 arm_l1_l2（10010） | 0.0523 | 0.044–0.047 |
  | J3 arm_l2_l3（10010） | 0.0502 | 0.048 |
  | J4 arm_l3_gripper_l（4310） | 0.00184 | 0.0017–0.0018 |

  - 最小平方法比驅動器的值低 5–20%，同一顆跑兩次可以差 10%。用驅動器的值：10010 跟 test04 的 0.0512 一致；4310 的 0.00184 填進了模型包（見下）。
  - 驅動器也辨識了扭矩常數：10010 輸出軸端 2.65–2.67 N·m/A，4310 0.94 N·m/A。
- 摩擦（輸出軸端，N·m）：

  | | 靜摩擦（起動前）+ / − | 轉動時 | 隨轉速 |
  |---|---|---|---|
  | J1 | 2.28 / 2.08 | 0.99 | 0.5–7 rad/s 之間幾乎不變 |
  | J2 | 2.04 / 2.59 | 1.04 | 同上 |
  | J3 | 2.17 / 2.33 | 1.00 | 同上 |
  | J4（4310） | 0.14 / 0.13 | 0.098 + 0.0058 × 轉速 | 18 rad/s 時 0.20 |

  - 10010 起動要 2–2.6 N·m，轉起來只要約 1 N·m。
  - 靜止時回授扭矩是要求的 0.98 倍（四顆都是），回授的扭矩可以信。
- 自由振盪不能拿來算 J：
  - kd 很小時，振盪頻率給出的剛性只有 kp 的 0.46–0.53 倍。
  - 用 J = kp / ω² 會算出兩倍的慣量（10010 0.084、4310 0.0035）。
  - 回授扭矩跟運動一致（扣掉 J × 角加速度剩下的正好是摩擦），所以是驅動器實際出的力比 kp·(q*−q) 小。原因見 12，2026-11-24。7.3 改用最小平方法。
- 正弦實驗在 10010 的 4–5 Hz 會接近 kp 80 的共振（6.4 Hz），J1、J3 的速度衝到 7 rad/s，被看門狗中止；設定改成 kd 3、最高 4 Hz 後跑完。
- 填進模擬：
  - 4310 的轉子慣量 0.00184 寫進 `ideal.py` 的 `DATASHEETS`，重新匯出 `dm4310-ideal` 和它的 `model.onnx`。
  - `scene_gate.usda` 用 `make_scene.py --gate` 重建：六個 J4（四隻腳、兩個手腕）的 armature 從 0.00129 變成 0.00313，其他關節不變。
  - `robot/config/actuators.yaml` 加上 `policy_delay_steps: 4`，馬達模型節點的預設值改從這裡讀；重建 robot image 後，節點公告的是 4。
  - 還沒用 Isaac Sim 跑過：開 `scene_gate.usda` 站起來，看 J4 還抖不抖、4 步延遲下 policy 跟著物理步跑正不正常。
- 還沒做：冷機和熱機的比較（這次全程 29–30 °C）；48 V 下 7–15 rad/s 的摩擦和高速的扭矩，等 48→24 V 的降壓模組到了，10010 才能跟 4310 一起接 48 V。

目前進度（2026-11-20，實機的 policy 跟著 joint_states）：
- `policy_runner` 加了 `clock:=states`，改成預設：每兩筆 `joint_states` 一收到就算、就送，用同一個控制週期的 IMU（時間戳記相同，最多等 2 ms）。實機的延遲因此固定在兩個控制週期（20 ms），跟模擬那份的 `policy_delay_steps` 4 一致。`clock:=wall` 留著，`experiment policy … --realtime`（即時場景）明確用它。
- 在 mock（domain 41，28 個關節的隨機權重代用品，IMU 由測試程式照每筆 `joint_states` 的時間戳記發出）比較兩種：
  - `states`：500 步都是每兩筆算一次，沒有跳過、都有同週期的 IMU；指令在狀態的時間戳記後 0.9–5.8 ms 送出（中位數 3.8 ms），沒有一步落在下一個週期的最後 0.5 ms 內。
  - `wall` 跑兩次：一次都在 7.0–8.0 ms 送出，另一次都在 5.5–6.2 ms，一次執行裡相位固定、每次不同。這兩次都還趕得上，但第一次離週期邊界只剩 2 ms；policy 一步 3.3 ms，計時器的相位再晚約 2 ms，整次就是 30 ms。

目前進度（2026-11-24，終端電阻）：
- 遠端的終端定在 J3 的 10010（5.6）：10010 內建的 120 Ω 可以用電源頭（XT60）下方的撥動開關關掉，J1、J2 關掉、J3 開著，加上 USB2CAN 的，整條兩顆。
- 測試架（左手，J3 開著終端）100 Hz 跑 2 分鐘，直接經 USB2CAN：每週期四顆 DM 各一筆 MIT（在起點附近 ±0.2 rad、0.5 Hz 擺動）和一筆夾爪查詢。四顆 DM 各 12000/12000，每週期都有回覆；夾爪也是 12000/12000，其中 126 筆（約 1%）晚到下一個週期才收到，沒有遺失。這是測試架的線長，機器人上的線長還要再測（13）。
- 4310 找不到可以開終端的地方：手冊（V1.3，2026-09-14）沒提到，外觀圖上只有兩個 XT30(2+2) 和一個 GH1.25，暫存器表（0x00–0x25）也沒有這個設定。輪子驅動（OID-MINI-CAN）也沒有內建終端電阻。

目前進度（2026-11-24，驅動器在加速時少給扭矩）：
- 方法：直接經 USB2CAN，對一顆馬達每 1 ms 送一幀（MIT 指令，或不下指令的狀態查詢），位置、速度、回授扭矩都是 1 kHz。J2（10010）和 J4（4310）各做三種：
  - 目標步階後的自由振盪：MIT 用 100 Hz（中間穿插查詢）或 1 kHz 送，各三種步階大小，kd 很小。
  - kp = kd = 0 的前饋扭矩脈衝：先 +P 再 −P，兩段的角加速度 a1、a2 得到 J = 2P / (a1 − a2)，摩擦抵掉。
  - 小於靜摩擦的前饋扭矩維持 1.5 s：轉子不動，看回授扭矩怎麼到要求值。
  - 資料在 `experiments/bench/20261124-14*_{ringfast,torquepulse,torquehold}_*`。
- 結果：

  | | 4310 | 10010 |
  |---|---|---|
  | 振盪的剛性 ÷ kp | 0.55–0.59 | 0.58–0.60 |
  | 前饋脈衝的 J ÷ 暫存器的 J | 1.71–1.82 | 1.71–1.78 |
  | 轉子不動時，回授扭矩 ÷ 要求 | 50 ms 內到 0.9–1.05 | 20 ms 內到 0.85–1.16（解析度 0.1 N·m） |

  - 跟 MIT 的頻率（100 Hz 或 1 kHz）、步階大小都無關。兩幀之間扭矩也跟著位置變，驅動器是連續算 MIT 公式，不是一幀算一次。
  - 前饋脈衝扣掉的摩擦：4310 0.08–0.12、10010 0.95–1.10 N·m，跟 2026-11-20 的一致。
- 結論：轉子在加速時，驅動器實際出的扭矩少了約 0.75 × 暫存器的 J × 角加速度；不加速時（轉子不動、等速，2026-11-20）照指令。
  - 從指令到運動看，等於慣量是暫存器值的 1.75 倍：4310 約 0.0032、10010 約 0.090 kg·m²。振盪的剛性只有 kp 的 1 / 1.75 ≈ 0.57 也是同一件事。
  - 回授扭矩扣掉暫存器的 J × 角加速度，剩下的正好是摩擦，所以轉子本身的慣量就是暫存器的值，少的是扭矩。
- 機制：電流環（PI，頻寬 I_BW，暫存器 0x18，出廠 1000）沒有補償反電動勢。加速時反電動勢一直上升，積分追不上，就留下跟加速度成正比的電流誤差。
  - 改 I_BW（只寫 RAM，沒存進 flash，測完寫回 1000）跑同樣的前饋脈衝，多出來的慣量跟 I_BW 成反比：

    | I_BW | 4310：有效 J ÷ 暫存器 | 10010：有效 J ÷ 暫存器 |
    |---|---|---|
    | 500 | 2.42–2.61 | |
    | 1000 | 1.71–1.82 | 1.71–1.78 |
    | 2000 | 1.36–1.39 | 1.34–1.35 |
    | 4000 | 1.20–1.21 | 1.14–1.17 |

  - 有效 J ≈ 暫存器的 J ×（1 + c / I_BW），c 是 4310 約 750、10010 約 620–740。
  - I_BW 2000、4000 時，保持不動的速度和回授扭矩雜訊跟 1000 一樣，溫度也沒有變化。大扭矩、高速、48 V 下還沒試。
  - 資料是 `experiments/bench/20261124-144*_torquepulse_*_ibw*`。
- 回授扭矩比實際扭矩晚，大約是 8 ms 的一階濾波加 2 ms 延遲：轉子不動時要 20–50 ms 才到要求值，振盪時落後角加速度約 10 ms。拿回授扭矩當瞬時扭矩用（例如訓練馬達模型的目標）要考慮這點。
- 理想 MIT 模型現在用暫存器的 J，在模擬裡會高估馬達對指令的反應（剛性、前饋扭矩）。
- 測試架四顆的 I_BW 改成 2000 並存進 flash（5.6）。存之前讀過全部可寫的暫存器，RAM 裡只有 I_BW 跟之前存的設定不同。之後測試架上的結果都是 2000 下的：從指令看慣量約是暫存器值的 1.35 倍，振盪的剛性約 kp 的 0.74 倍。

目前進度（2026-11-24，I_BW 2000 重測空載辨識）：
- 四個關節重跑 `bench_noload all`（經 stack，100 Hz），再直接經 USB2CAN 做 1 kHz 的自由振盪和前饋脈衝。線圈 27–28 °C（2026-11-20 是 29–30 °C）。

  | | I_BW 1000（2026-11-20、24） | I_BW 2000 |
  |---|---|---|
  | 延遲（步階後第幾筆狀態看得到） | 3 筆 | 3 筆 |
  | 靜止時回授扭矩 ÷ 要求 | 0.976–0.981 | 0.971–0.984 |
  | 10010 靜摩擦（起動前） | 2.0–2.6 N·m | 2.1–2.6 N·m |
  | 10010 轉動時的摩擦 | 0.99–1.04 N·m | 1.04–1.11 N·m |
  | 4310 摩擦 | 0.098 + 0.0058 × 轉速 | 0.096 + 0.0054 × 轉速 |
  | 追得上的最高轉速（24 V） | 4310 18、10010 7 rad/s | 同左 |
  | 回授扭矩的最小平方法 J（正弦） | J1 0.041–0.050、J2 0.044–0.047、J3 0.048、J4 0.0017–0.0018 | J1 0.038–0.047、J2 0.034–0.047、J3 0.041–0.049、J4 0.0015–0.0017 |
  | 振盪的剛性 ÷ kp（1 kHz） | 0.55–0.60 | 0.74–0.78 |
  | 振盪的剛性 ÷ kp（`bench_noload`，100 Hz） | 0.46–0.53 | 0.63–0.66 |
  | 前饋脈衝的 J ÷ 暫存器的 J | 1.71–1.82 | 1.32–1.39 |

- 變的只有跟加速度有關的項目。摩擦、延遲、靜止時的扭矩、最高轉速都在原本的範圍內；10010 轉動時的摩擦高了約 0.05 N·m，可能是溫度低了 2 °C。
- I_BW 2000 下從指令看的慣量（前饋脈衝）：J1 0.068–0.070、J2 0.070、J3 0.068–0.069（10010，暫存器 0.050–0.052 的 1.32–1.37 倍），J4 0.0025（4310，1.36–1.39 倍）。
- 回授扭矩的最小平方法比暫存器低 5–25%。回授扭矩比實際晚約 10 ms，會讓這個方法偏低；轉子本身的慣量用暫存器的值。
- `bench_noload` 的 ringdown 用 100 Hz 的轉折點算頻率，比 1 kHz 的結果低約 0.1；比例要看 1 kHz 的。
- 填進模擬：
  - `ideal.py` 的 `DATASHEETS` 改用 I_BW 2000 下從指令看的慣量：dm10010 0.069、dm4310 0.0025。重新匯出 `dm10010-ideal`、`dm4310-ideal` 和它們的 `model.onnx`（ONNX 跟 PyTorch 一致）。
  - `scene_gate.usda` 用 `make_scene.py --gate` 重建，只有 armature 變了：J1 0.0641 → 0.0819（6 個）、皮帶關節 0.9912 → 1.3182（12 個）、J4 0.00313 → 0.00379（6 個），輪子不變。
  - 模型包經 volume 掛進容器，不用重建 image。`tests` 的單元測試都過。
- Isaac Sim 站立測試（`scene_gate.usda` 的 domain 42 副本、`sim.sh` 整台、`stand.py` 的站姿和增益 20 s；Isaac 不開視窗，由腳本開檔、按 Play）：

  | | 機身高度（最後 0.5 s） | 腳的 J4 最快 | 手腕最快 | 等指令節點 |
  |---|---|---|---|---|
  | 新的 armature，第 1 次 | −0.1240 m | 0.006 rad/s | 0.015 rad/s | 1.00 倍速，0 步沒回覆 |
  | 舊的 armature（J1 0.0641、皮帶 0.9912、J4 0.00313） | −0.1285 m | 0.005 | 0.019 | 同上 |
  | 新的 armature，第 2 次 | −0.1264 m | 0.005 | 0.011 | 同上 |

  - 站得起來、不抖，跟舊的 armature 沒有差別。機身每次差幾 mm，看站起的過程：輪子沒有指令，只有阻尼，會被推著滾。
  - 比 6.1 之前記的 −0.10 m 低約 2 cm，新舊 armature 都是，不是這次改的：是 `/isaac/odom` 的起點不同（見下一筆）。
  - 手腕（目標 −180°）有時停在離目標 0.2–0.85 rad 的地方，新舊都會：夾爪撐在地上（見下一筆）。
  - 有一次重開 Isaac 時，它在載入擴充套件時就當掉（還沒開場景）；等前一個 Isaac 完全結束再開就正常。
- 同一個場景用隨機權重的代用 policy 跑 `clock:=steps`、延遲 4 步（6.1）：沒有跳步，1.00 倍速；重算的 MIT 扭矩只有取第 j−4 步的指令時跟送進 Isaac 的一致，所以延遲正好 4 步。

目前進度（2026-11-24，I_BW 檢查和 `dm_bench.py`）：
- `damiao_hardware` 加了 `current_loop_bandwidth` 參數，bringup 給 2000（5.6）。測試架上：四顆都是 2000 時只在每顆的啟動訊息帶出「I_BW 2000」；把 J3 的 RAM 先改成 1000 再啟動，plugin 警告「was 1000; set to 2000 in RAM」，四顆照常使能，停掉後讀回是 2000。
- 今天的 1 kHz 量測整理成 `damiao_hardware/tools/dm_bench.py`：`bus`（100 Hz 的匯流排回覆）、`ringdown`、`pulse`、`hold`、`analyze`；直接接 USB2CAN（port 要先空出來），依極對數自動選 10010 或 4310 的參數，`--current-loop-bandwidth` 可以暫時改 I_BW（只寫 RAM，測完寫回）。
- 用它重跑的結果跟前面一致：J4 pulse 在 I_BW 2000 是 1.36–1.44 倍、1000 是 1.72–1.87 倍（測完寫回 2000）；J2 ringdown 的剛性 0.76–0.78 kp，kp / ω² 是 0.067–0.069（pulse 是 0.070）；hold 20 ms 內到要求值；bus 五個裝置各 1000/1000。

目前進度（2026-11-24，站姿的兩個問題）：
- 方法：`scene_gate.usda`（domain 42 副本）和即時場景 `scene.usda` 各用 `stand.py` 的站姿站 30 s，錄最後 3 s 每個關節的角度和扭矩（`scene_gate.usda` 是馬達模型節點送進 Isaac 的扭矩），再用 URDF 的正向運動學從關節角算機身離地多高。
- **機身高度差 2 cm 是 `/isaac/odom` 的起點，不是站姿。**
  - 兩邊的關節角差不多（J2 下垂 0.16–0.21 rad、J3 0.04–0.07 rad，都正好是扭矩 ÷ kp），沒有關節碰到扭矩上限。
  - 正向運動學：base_link 離輪子著地點 0.422 m（`scene_gate.usda`）和 0.418 m（即時場景），幾乎一樣。
  - odom 的 z 卻是 −0.126 和 −0.105；垮在地上、還沒站起來時也差 1.5 cm（−0.412 和 −0.397）。odom 的位置是相對它第一次算的位置，兩個場景開始算的時候機身高度不同（換算是離地 0.548 和 0.523 m）。
  - 所以不同場景之間不要比 odom 的 z；要比高度就用關節角算。
- **手腕停不到目標，是夾爪撐在地上。**
  - `stand.py` 的站姿六肢都是 J2 = J3 = −45°：夾爪關節在機身下 0.37 m，輪子底在 0.42 m，夾爪碰到地。手臂 J2 的扭矩（33–37 N·m）跟腳一樣大，兩隻手也在撐機身。
  - 只靠重力，夾爪（1.87 kg，質心離手腕軸 2.5 cm）給手腕最多 0.47 N·m；量到的是 1.5–3 N·m，是地面的力。4310 只到 3 N·m、kp 10，被地面推開 0.15–1.3 rad，看落地的過程，兩個場景都會。
  - 手臂抬到 J2 = J3 = −20°（夾爪離地）：手腕誤差 0、扭矩約 0；前腳的 J2 改成撐 77–80 N·m，機身前傾 6°。
- **輪子在站起來時會滾**（兩個場景都是，機身移動 7–22 cm）。`scene_gate.usda` 裡輪子的速度環在外面顯式算，kd 1.0 已經是極限：kd 要小於 2 × 轉子慣量 ÷ 物理步 = 2 × 0.0025 ÷ 0.005 = 1.0，改成 50 就發散（輪子衝到 105 rad/s）。把它拆成「kd × 目標轉速」的扭矩加上 kd 的阻尼（阻尼由 PhysX 隱式算）就穩定，kd 50 試過（只在容器裡測試，沒有改進 repo）。實機的輪子驅動多硬還不知道（13）。

目前進度（2026-11-24，Isaac Lab 環境）：
- 安裝：Isaac Lab 2.3.2 接桌機的 Isaac Sim 5.1，放在 conda 環境 `isaaclab`（`~/Desktop/IsaacLab`）。照官方腳本裝完還要補 `flatdict` 和核心的 `isaaclab`、把 `tensordict` 換成 0.8.3（`sim_isaaclab/README.md`）。官方的 Go2 任務跑得起來。
- **安裝時把 Isaac Sim 自己的套件刪掉了。** 這個 conda 環境的 PYTHONPATH 上有 Isaac Sim 的 `pip_prebundle` 資料夾、排在自己的套件前面，pip 換版本時移除的是 Isaac Sim 那份：numpy、psutil、typing_extensions、packaging、torch、torchvision、torchaudio。Isaac Sim 因此載入不了 ScriptNode，`scene_gate.usda` 的等指令節點沒有執行。用 Isaac Sim 自己的 pip 照原版本裝回原資料夾後恢復；`sim_isaaclab/scripts/check_isaac_sim.py` 會檢查，每次在這個環境 pip install 之後要跑。
- `sim_isaaclab/`（6.2）：`six_leg_lab`（機器人、致動器、環境、PPO 設定、匯出的描述）和腳本（`make_usd.py`、`check_env.py`、`train.py`、`play.py`、`export_policy.py`）。
  - `check_env.py`：PhysX 裡的 armature 跟 `scene_gate.usda` 一樣；零動作站 4 s 沒有倒，機身離地 0.429 m（Isaac Sim 站起來是 0.422 m）。
  - `SixLeg-Velocity-Flat-v0`（站姿 `six`）訓練 1500 回合，約 21 分鐘：線速度追蹤 0.91、角速度 0.44（滿分 1、0.5），幾乎沒有倒下。
  - 匯出成 `experiments/six_leg_flat_2026-11-24_17-11-57_1499.onnx`，`policy_runner` 直接讀得懂。
- **在 Isaac Sim 跑（sim-to-sim）：** `scene_gate.usda`、`experiment policy`，跟著物理步、延遲 4 步，沒有跳步、1.00 倍速、沒有倒下（最大傾斜 8°）。照 `/cmd_vel`：前進 0.5 m/s 量到 0.42，原地轉 0.5 rad/s 量到 0.17，後退 0.3 m/s 量到 0.06，停住時慢慢自轉 0.10 rad/s。前進轉移得過去，轉彎和後退沒有。

目前進度（2026-11-24，Isaac Lab 和 Isaac Sim 用同一台機器人）：
- 原本兩邊的差別：Isaac Lab 用 `robot/` 的 URDF 轉的 USD，輪子碰撞是 STL 的凸包（有輪轂馬達線材的凸起，滾一圈碰一下）、求解器迭代 4 / 0、地面摩擦 1.0 乘上機器人 0.6–1.2；Isaac Sim 是 test04.usd，輪子是半徑 53 mm 的球、32 / 1、整個場景沒有材質（PhysX 預設 0.5，取平均）。`robot/` 和 test04 的 URDF、網格完全相同（29 個連桿、28 個關節的質量、慣量、位置、限位，網格的 md5）。
- 改成同一台：Isaac Lab 直接引用 test04.usd 的機器人，物理設定和摩擦照它。Isaac Lab 的 `check_env.py`：armature、kp 都跟 Isaac Sim 一樣，零動作站著離地 0.425 m（Isaac Sim 0.422 m）。
- `make_scene.py` 把 test04 的 `/colliders` 關掉。那是 URDF 匯入器放碰撞原型的地方，連桿引用它；它本身也在 PhysX 裡，是 29 個疊在世界原點的靜態碰撞體（x −0.26–0.35 m、y ±0.36 m，頂面 z 0.126 m，射線打得到）。匯入器用碰撞群組讓它跟 `/test04` 互不碰撞，所以機器人不受影響（關掉前後垮下和站起的高度都一樣），但射線、深度相機和場景裡的其他物體會碰到它。Isaac Lab 只引用機器人，沒有這份。關掉後連桿的 29 個碰撞體都還在。
- 逐項排除（舊 policy `17-11-57`，同一個指令表，`eval_commands.py` 對 sim-to-sim）：

  | | 前進 0.5 m/s | 原地轉 0.5 rad/s | 後退 0.3 m/s |
  |---|---|---|---|
  | Isaac Lab，同一台機器人、摩擦 0.5（GPU） | 0.57 | 0.46 | −0.29 |
  | 同上，CPU 物理 | 0.58 | 0.46 | −0.30 |
  | 同上，先垮下再站起來（跟 Isaac Sim 一樣，垮到 0.136 m） | 0.57 | 0.46 | −0.29 |
  | 同上，摩擦 0.25 | 0.65 | 0.45 | −0.34 |
  | 同上，4 台各自抽摩擦（訓練的範圍）、關節偏離站姿 ±10% | 0.55 | 0.46 | −0.28 |
  | Isaac Sim（四次） | 0.40–0.44 | 0.17–0.32 | −0.06 – −0.17 |
  | Isaac Sim，關掉 `/colliders` | 0.37 | 0.19 | −0.12 |

  - CPU 和 GPU 的 PhysX 結果一樣；Isaac Lab 對起始姿勢、摩擦、擾動都不敏感，差距不在這些。
  - Isaac Sim 裡 policy 拿到的觀測：用 IMU 算的跟用 `step_state` 的真實狀態照 Isaac Lab 定義算的，每一項都完全相同（1383 步），ONNX 算出的動作跟送出的也完全相同。觀測和動作的路徑沒有問題。
- **原因：Isaac Sim 的輪子扭矩沒有上限。**
  - 站著時兩邊輪子的目標轉速都約 15 rad/s。Isaac Lab 的輪子只轉到 4.5 rad/s，扭矩頂在 2.5 N·m、被地面擋住；Isaac Sim 的轉到 16 rad/s。
  - 等指令節點用 `set_dof_actuation_forces` 寫扭矩，PhysX 的關節力上限（drive 的 maxForce）只管 drive，不管這個扭矩。實測：機器人浮在空中、沒有重力，四個輪子各加 1、2.5、5、10 N·m，加速度都正好是每 N·m 590 rad/s²，maxForce 設 2.5 或 1e9 都一樣。
  - 馬達模型節點的輪子模型沒有截扭矩，所以 Isaac Sim 的輪子有 40% 的步超過 2.5 N·m，最多到幾十 N·m；Isaac Lab 的 `WheelActuator` 則照 USD 的 effort 截在 2.5。模型包驅動的關節不受影響，它們的扭矩本來就由模型包限。
  - 修正：`actuators.yaml` 的輪子模型加上 `torque_limit: 2.5`（URDF 的 effort），馬達模型節點照它截，Isaac Lab 也從這裡讀（5.2）。重建了 robot image，也同步到 hardware_library 母版。
- 修正後，policy 沒改：

  | policy | 場景 | 前進 0.5 m/s | 原地轉 0.5 rad/s | 後退 0.3 m/s |
  |---|---|---|---|---|
  | `17-11-57`（舊機器人上訓練） | Isaac Lab | 0.57 | 0.46 | −0.29 |
  | | Isaac Sim | 0.54 | 0.45 | −0.26 |
  | `20-02-41`（同一台機器人上重訓） | Isaac Lab | 0.39 | 0.45 | −0.28 |
  | | Isaac Sim（三次） | 0.36–0.39 | 0.44–0.45 | −0.28 – −0.29 |

  - 新 policy 兩邊每 5 s 的輪子轉速差不到 0.4 rad/s，目標轉速幾乎一樣。sim-to-sim 轉移得過去。
  - 新 policy 在 Isaac Lab 訓練 1500 回合（約 65 分鐘，同時在跑 Isaac Sim 的測試）：線速度追蹤 0.90、角速度 0.44，沒有倒下。
  - 前進只到 0.39 m/s：輪子的目標轉速到 30 rad/s，扭矩大多頂在上限，機身蹲到 0.31 m。這是獎勵和指令範圍還沒調（13），不是兩個模擬的差。

目前進度（2026-11-24，輪子扭矩上限之後重跑站立）：
- 方法跟「站姿的兩個問題」一樣：`scene_gate.usda`（domain 42 副本）用 `stand.py` 的站姿站 30 s，錄最後 3 s。用新的 robot image（輪子截在 2.5 N·m），`/colliders` 關掉和開著各跑一次。
- 結果跟之前一樣：
  - 站得起來、不抖：最後 0.5 s 關節最大速度 J1 0.002、皮帶關節 0.005、腳的 J4 0.005、手腕 0.03 rad/s。
  - odom 的 z −0.131 和 −0.134 m（之前 −0.123 – −0.137）；腳的 J2 下垂 0.16–0.19 rad、J3 0.04–0.06 rad。
  - 機身被推著滾 8.7 和 2.9 cm（之前 7–18 cm）。
  - 手腕還是被撐在地上的夾爪推開 0.8–1.3 rad，扭矩頂在 3 N·m；站姿的問題（13）沒有變。
- 站立時輪子沒有指令，輪子模型的目標轉速是 0，只有被推著滾得比 2.5 rad/s 快時煞車扭矩才會被截；這兩次看不出差別。
- `/colliders` 開或關結果一樣（垮下時的 odom z −0.417 和 −0.412），符合它跟機器人互不碰撞。

目前進度（2026-11-25，RL 對馬達模型的容忍度）：
- 問題：馬達的 NSSM 模型還沒訓練，模擬用的是理想模型包。在模擬裡訓練的 policy，遇到跟模擬不一樣的馬達還走不走得動。
- 方法：
  - 步態：test_six_leg 的四種 rule-based 步態（六足 tripod、四足 crawl 縮成 0.4 m、四足滑行 1 m/s、四足 trot），由 `export_gaits.py` 匯出成參考軌跡，在 Isaac Lab 模仿（6.2）。policy 輸出對參考的修正量，跟部署的 policy 一樣送 MIT 指令。
  - 三組馬達模型（5.2）：ideal（現在用的）、slow（I_BW 1000 的轉子慣量，自己多 10 ms 延遲）、lossy（測試台量到的減速箱摩擦，扭矩和轉速少 15%）。
  - 每個步態用 ideal、slow、lossy 和 mixed（4096 個環境平均分給三組）各訓練一次，各 1000 回合、約 30 分鐘。trot 的 ideal 換 seed 多訓練一次。
  - 每個 policy 分別在三組馬達上從軌跡開頭走到結束（`eval_gait.py`）：32 台，沒有觀測雜訊和隨機化，摩擦 0.5。對照組不用 policy，只照參考走（開迴路）。
- 結果：前進距離佔規劃的 %／主要階段（走、滑行、小跑）機身離軌跡的平均距離。每一格都是 32 台全部走完，沒有一台倒下。

  | 步態 | 訓練用的馬達 | 在 ideal 上 | 在 slow 上 | 在 lossy 上 |
  |---|---|---|---|---|
  | 六足 tripod | 開迴路（沒有 policy） | 1% / 76 cm | 2% / 74 cm | 1% / 76 cm |
  |  | ideal | 98% / 3 cm | 100% / 2 cm | 90% / 9 cm |
  |  | mixed | 94% / 5 cm | 97% / 3 cm | 84% / 12 cm |
  |  | slow | 97% / 3 cm | 99% / 3 cm | 80% / 15 cm |
  |  | lossy | 96% / 3 cm | 98% / 2 cm | 82% / 14 cm |
  | 四足 crawl | 開迴路（沒有 policy） | -44% / 36 cm | -40% / 34 cm | -27% / 30 cm |
  |  | ideal | 101% / 7 cm | 106% / 7 cm | 100% / 6 cm |
  |  | mixed | 98% / 11 cm | 101% / 11 cm | 97% / 9 cm |
  |  | slow | 119% / 14 cm | 124% / 15 cm | 117% / 15 cm |
  |  | lossy | 70% / 8 cm | 73% / 8 cm | 67% / 7 cm |
  | 四足滑行 | 開迴路（沒有 policy） | 93% / 35 cm | 93% / 34 cm | 92% / 35 cm |
  |  | ideal | 103% / 31 cm | 103% / 33 cm | 103% / 28 cm |
  |  | mixed | 104% / 26 cm | 104% / 27 cm | 103% / 18 cm |
  |  | slow | 102% / 7 cm | 102% / 8 cm | 101% / 6 cm |
  |  | lossy | 102% / 9 cm | 102% / 9 cm | 101% / 13 cm |
  | 四足 trot | 開迴路（沒有 policy） | -16% / 66 cm | -14% / 65 cm | -11% / 62 cm |
  |  | ideal（seed 42） | 16% / 45 cm | 17% / 44 cm | 9% / 49 cm |
  |  | ideal（seed 7） | 23% / 33 cm | 25% / 33 cm | 14% / 38 cm |
  |  | mixed | 117% / 25 cm | 118% / 25 cm | 99% / 16 cm |
  |  | slow | 133% / 20 cm | 134% / 21 cm | 96% / 9 cm |
  |  | lossy | 73% / 23 cm | 63% / 24 cm | 58% / 28 cm |

- 結論：
  - **policy 對馬達模型有容忍度。** 同一個 policy 換三組馬達，tripod（ideal 和 slow 之間）、crawl、滑行的前進距離差 0–7 個百分點，偏離多半差幾 cm。差別主要出在不同次的訓練之間（表格的列），不在馬達之間（欄）。
  - **tripod 在 lossy 上一律少走 8–17 個百分點**，不論用哪一組訓練，用 lossy 訓練也一樣。這是減速箱的摩擦和少掉的扭矩讓它推不了那麼快，是馬達本身的限制，不是 policy 不耐。
  - **trot 的數字不是對馬達的容忍度。** policy 看不到自己偏離軌跡多少，訓練也沒收斂，結果看停在哪個 checkpoint（下一段）。
  - 開迴路幾乎走不到：tripod 1–2%，crawl 和 trot 倒退，滑行 92–93% 但落後 34–35 cm。policy 補上的是 rule-based 步態原本依機身位姿做的回授。
- 過程中修的：
  - 滑行步態的參考：規劃器的機身路徑沒有滑行的距離（整台在滾，它的座標系跟著走），`export_gaits.py` 補上滑行速度的積分。
  - 隨機起點時，輪子模型的目標轉速從參考開始。原本歸 0，巡航途中開始的回合會先急煞。
  - 滑行的觀測加上 0.1、0.2 s 後的輪子轉速和機身速度（輪子晚 0.08 s 加上控制迴路的 4 步才反應）；輪子修正量 2 rad/s、熵係數 0.001。原本 5 rad/s、0.005 時探索的雜訊越練越大（0.6 → 1.0），四次都沒學會。開迴路試過：輪子指令提前 0.1 s 再多 1 rad/s，落後就從 0.47 m 降到 0.14 m。
- 限制：多數只訓練一次（2026-11-26 補了 seed）；只有平地；三組馬達是假設，不是量出來的；輪子模型三組都一樣；獎勵用了模擬的真實機身位置，觀測裡卻沒有（trot 因此一直漂，下一段）。Isaac Sim 和 `policy_runner` 播參考軌跡見 2026-11-26 那段。

目前進度（2026-11-25，訓練範圍外的馬達、trot 為什麼漂）：
- 問題：
  - 上一段的三組馬達都拿來訓練過，所以 mixed 在它們上面的分數，說明不了 policy 遇到沒看過的馬達會怎樣。
  - trot 只用 ideal 訓練時，為什麼學不會往前走。
- 訓練範圍外的馬達：5.2 的 held-out 四組，只拿來跑，不拿來訓練。上一段的每個 policy 在這四組上各走一次全程，方法一樣（`eval_gait.py --motors`）。
  - worst：slow 和 lossy 疊在一起。
  - late：自己多 20 ms 延遲，加上控制迴圈共 40 ms。
  - weak：扭矩和轉速少 30%，摩擦是測試台的 1.5 倍。
  - extreme：weak 加 late，轉子慣量 1.6 倍。
- 結果：前進距離佔規劃的 % ／ 主要階段機身離軌跡的平均距離。前三欄是上一段的結果，後四欄沒有訓練過。每一格都是 32 台全部走完，沒有一台倒下。trot 的後三列見下面。

  | 步態 | 訓練用的馬達 | ideal | slow | lossy | worst | late | weak | extreme |
  |---|---|---|---|---|---|---|---|---|
  | 六足 tripod | 開迴路 | 1% / 76 cm | 2% / 74 cm | 1% / 76 cm | 2% / 75 cm | 2% / 74 cm | 1% / 76 cm | 3% / 74 cm |
  |  | ideal | 98% / 3 cm | 100% / 2 cm | 90% / 9 cm | 91% / 8 cm | 102% / 4 cm | 86% / 13 cm | 90% / 9 cm |
  |  | mixed | 94% / 5 cm | 97% / 3 cm | 84% / 12 cm | 86% / 11 cm | 98% / 3 cm | 78% / 17 cm | 81% / 14 cm |
  |  | slow | 97% / 3 cm | 99% / 3 cm | 80% / 15 cm | 81% / 15 cm | 100% / 3 cm | 73% / 20 cm | 77% / 17 cm |
  |  | lossy | 96% / 3 cm | 98% / 2 cm | 82% / 14 cm | 85% / 11 cm | 100% / 3 cm | 76% / 18 cm | 81% / 15 cm |
  | 四足 crawl | 開迴路 | -44% / 36 cm | -40% / 34 cm | -27% / 30 cm | -22% / 29 cm | -36% / 33 cm | -20% / 28 cm | -11% / 26 cm |
  |  | ideal | 101% / 7 cm | 106% / 7 cm | 100% / 6 cm | 103% / 7 cm | 111% / 8 cm | 100% / 6 cm | 105% / 7 cm |
  |  | mixed | 98% / 11 cm | 101% / 11 cm | 97% / 9 cm | 99% / 10 cm | 107% / 11 cm | 94% / 10 cm | 100% / 10 cm |
  |  | slow | 119% / 14 cm | 124% / 15 cm | 117% / 15 cm | 122% / 15 cm | 131% / 17 cm | 119% / 14 cm | 128% / 16 cm |
  |  | lossy | 70% / 8 cm | 73% / 8 cm | 67% / 7 cm | 70% / 7 cm | 79% / 8 cm | 65% / 8 cm | 69% / 7 cm |
  | 四足滑行 | 開迴路 | 93% / 35 cm | 93% / 34 cm | 92% / 35 cm | 93% / 35 cm | 94% / 30 cm | 92% / 36 cm | 92% / 35 cm |
  |  | ideal | 103% / 31 cm | 103% / 33 cm | 103% / 28 cm | 103% / 30 cm | 103% / 37 cm | 102% / 26 cm | 103% / 29 cm |
  |  | mixed | 104% / 26 cm | 104% / 27 cm | 103% / 18 cm | 104% / 20 cm | 105% / 29 cm | 103% / 16 cm | 103% / 17 cm |
  |  | slow | 102% / 7 cm | 102% / 8 cm | 101% / 6 cm | 101% / 7 cm | 102% / 12 cm | 101% / 4 cm | 101% / 6 cm |
  |  | lossy | 102% / 9 cm | 102% / 9 cm | 101% / 13 cm | 101% / 14 cm | 103% / 11 cm | 100% / 13 cm | 101% / 14 cm |
  | 四足 trot | 開迴路 | -16% / 66 cm | -14% / 65 cm | -11% / 62 cm | -10% / 61 cm | -13% / 64 cm | -11% / 61 cm | -9% / 59 cm |
  |  | ideal（seed 7） | 23% / 33 cm | 25% / 33 cm | 14% / 38 cm | 15% / 38 cm | 27% / 30 cm | 10% / 41 cm | 11% / 39 cm |
  |  | mixed | 117% / 25 cm | 118% / 25 cm | 99% / 16 cm | 99% / 17 cm | 127% / 29 cm | 86% / 14 cm | 87% / 14 cm |
  |  | slow | 133% / 20 cm | 134% / 21 cm | 96% / 9 cm | 99% / 9 cm | 136% / 23 cm | 77% / 14 cm | 80% / 14 cm |
  |  | lossy | 73% / 23 cm | 63% / 24 cm | 58% / 28 cm | 58% / 29 cm | 74% / 22 cm | 54% / 31 cm | 53% / 32 cm |
  |  | ideal，熵 0.001 | 130% / 18 cm | 133% / 20 cm | 117% / 11 cm | 117% / 11 cm | 140% / 23 cm | 106% / 6 cm | 107% / 6 cm |
  |  | ideal，看得到軌跡（pose） | 99% / 5 cm | 99% / 5 cm | 97% / 6 cm | 97% / 6 cm | 99% / 5 cm | 96% / 7 cm | 96% / 7 cm |
  |  | mixed，看得到軌跡（pose） | 99% / 3 cm | 99% / 3 cm | 98% / 3 cm | 98% / 3 cm | 99% / 3 cm | 98% / 4 cm | 98% / 4 cm |

- 結論（訓練範圍外的馬達）：
  - **四組沒看過的馬達都撐得住。** tripod、crawl、滑行的每個 policy 在沒看過的馬達上，表現都跟在訓練過的馬達上差不多：
    - worst 跟 lossy 差 0–5 個百分點。
    - late（40 ms）讓 tripod 多走 3–4 個百分點，crawl 多走 9–12 個百分點（跟在 ideal 上比）；滑行的前進距離不受影響。
    - weak 讓 tripod 比在 lossy 上再少 4–7 個百分點，跟 lossy 一樣是扭矩不夠，不是 policy 不耐；crawl 和滑行不受影響。
    - extreme 上 tripod 跟在 lossy 上差 0–3 個百分點；crawl 跟在 late 上一樣多走一些（多出的延遲）；滑行不受影響。
  - **mixed 跟只用 ideal 訓練的差不多。** 這一次 tripod 是 ideal 訓練的在七組馬達上都走得最遠，但多跑兩個 seed 後，兩者平均只差 2–3 個百分點，範圍重疊（2026-11-26）。各列之間的差（例如滑行的偏離，ideal、mixed 16–37 cm，slow、lossy 4–14 cm）在每一組馬達上都一樣，是不同次訓練的差別。
- trot：
  - **探索的雜訊越練越大，訓練沒收斂，跟用哪組馬達無關。** 熵係數 0.005 時，五次 trot 訓練的雜訊都從 0.5 漲到 0.78–0.92；tripod 和 crawl 會降回 0.44–0.60。同一次訓練每 200 回合的 checkpoint 在 ideal 上差很多，最後一個是好是壞看運氣：

    | trot 的訓練（在 ideal 上跑） | 200 | 400 | 600 | 800 | 999 |
    |---|---|---|---|---|---|
    | ideal（seed 42） | 63% / 18 cm | 64% / 17 cm | 90% / 13 cm | 86% / 13 cm | 16% / 45 cm |
    | ideal（seed 7） | 130% / 25 cm | 75% / 16 cm | 63% / 30 cm | 43% / 31 cm | 23% / 33 cm |
    | mixed | 63% / 19 cm | 62% / 25 cm | 82% / 38 cm | 127% / 13 cm | 117% / 25 cm |
    | slow | 5% / 47 cm | 102% / 7 cm | 99% / 9 cm | 55% / 21 cm | 133% / 20 cm |
    | lossy | -11% / 60 cm | 84% / 16 cm | 77% / 21 cm | 77% / 18 cm | 73% / 23 cm |

    熵係數改成 0.001（跟滑行一樣，`GAIT_ENTROPY`）就收斂了，雜訊降到 0.24。
  - **收斂了還是漂。** 熵 0.001 的 ideal policy 在 ideal 上走到 130%，機身離軌跡 18 cm（表格「ideal，熵 0.001」）。逐秒看：
    - 小跑開始前已經往前飄了 9 cm，大多在舉手臂時。
    - 小跑時比軌跡快兩成（0.06 對 0.05 m/s）。
    - 小跑的 22 s 裡朝向轉了 28°。
  - **原因：policy 看不到自己離軌跡多遠、朝哪裡。** 觀測裡沒有機身位置和 yaw，所以位置和朝向的獎勵它只能學個平均。
    - 訓練時 75% 的回合從軌跡中間開始，偏 0.4 m 就結束，累積的漂移看不出來。
    - trot 只有兩隻腳著地、滑得多，所以最明顯。馬達越弱滑得越少（weak 上 106%），所以上一段的 trot 看起來對馬達很敏感。
  - **讓 policy 看到軌跡在哪就好了**（`-Pose` 任務，6.2）。觀測多三個數：軌跡減機身的位置（機身朝向的座標）和朝向誤差，加 ±2 cm／±0.02 rad 的雜訊。
    - 只用 ideal 訓練的，在七組馬達上都走 96–99%，偏 5–7 cm，extreme 也一樣。
    - mixed 訓練的是 98–99%，偏 3–4 cm。
  - 所以上一段 trot「只用 ideal 訓練就學不會」是訓練不穩加上看不到漂移，不是馬達模型的問題。
- 過程中修的：`train.py` 的 `--experiment_name` 沒有作用（Isaac Lab 的 `update_rsl_rl_cfg` 不處理它），要另外存的實驗改用 Hydra 的 `agent.experiment_name=…`。`-Pose` 任務本來就存在自己的實驗資料夾。
- 限制：
  - `-Pose` 在實機上要有狀態估測給的機身位置和朝向（13）；估測的誤差能容忍多少見下一段。
  - trot 熵 0.001、不看軌跡的只訓練一次；`-Pose` 的多跑了兩個 seed（下一段）。
  - held-out 四組一樣是假設。

目前進度（2026-11-26，位姿估測的誤差、每個步態都看軌跡、Isaac Sim、多個 seed）：
- 問題（上一段留下的）：
  1. `-Pose` 的 policy 到實機上要靠狀態估測的位姿，估測不準時會怎樣。
  2. 其他三個步態也要看軌跡嗎。
  3. 步態 policy 換到部署的那一套（`policy_runner`、馬達模型節點、Isaac Sim 的等指令節點）還走得一樣嗎。
  4. 表格裡的結論大多只有一個 seed。
- 評估多了航向誤差（主要階段機身朝向的平均絕對值，度）。下面的表寫成「前進距離 ／ 機身離軌跡」，有航向誤差時再加上。

**1. 位姿估測的誤差**（`eval_gait.py --est_*`，`gait.TrackErrorEstimate`）
- 估測從真實的移動推算：
  - 比例誤差：估測走了 1 + s 倍那麼遠。
  - 航向漂移：每台隨機正負；漂掉的航向也會讓推算的位置轉向。
  - 加高斯雜訊，晚幾個 policy 步，每幾步才更新一次。
  - 每次重設時從真實位姿開始。
- trot（ideal 馬達）：

  | 估測的誤差 | ideal 訓練 | mixed 訓練 |
  |---|---|---|
  | 沒有 | 99% / 4.5 cm / 1° | 99% / 2.9 cm / 2° |
  | 雜訊 2 cm、2° | 99% / 4.5 cm / 1° | 98% / 2.9 cm / 2° |
  | 雜訊 10 cm、10° | 99% / 5.0 cm / 1° | 98% / 3.6 cm / 2° |
  | 晚 40 ms | 99% / 4.4 cm / 1° | 99% / 2.8 cm / 2° |
  | 晚 200 ms | 100% / 3.8 cm / 1° | 99% / 2.2 cm / 2° |
  | 晚 500 ms | 101% / 2.8 cm / 1° | 100% / 1.7 cm / 2° |
  | 10 Hz 更新 | 99% / 4.4 cm / 1° | 99% / 2.8 cm / 2° |
  | 2 Hz 更新 | 100% / 3.7 cm / 1° | 99% / 2.1 cm / 2° |
  | 比例 +5% | 95% / 6.3 cm / 1° | 94% / 4.6 cm / 2° |
  | 比例 +10% | 91% / 7.9 cm / 1° | 90% / 6.4 cm / 2° |
  | 比例 +20% | 84% / 10.8 cm / 0° | 82% / 9.6 cm / 2° |
  | 比例 −10% | 109% / 2.3 cm / 1° | 109% / 3.6 cm / 2° |
  | 航向漂 0.5°/s | 96% / 10.0 cm / 13° | 96% / 5.7 cm / 11° |
  | 航向漂 1°/s | 89% / 14.2 cm / 25° | 87% / 9.5 cm / 22° |
  | 航向漂 2°/s | 65% / 23.3 cm / 49° | 64% / 22.2 cm / 46° |
  | 航向漂 5°/s | 56% / 41.4 cm / 102° | 43% / 58.2 cm / 97° |
  | 比例 5%、漂 0.5°/s、雜訊 1 cm 1°、晚 20 ms | 92% / 10.6 cm / 13° | 91% / 7.2 cm / 11° |
  | 比例 10%、漂 1°/s、雜訊 3 cm 3°、晚 100 ms、5 Hz | 83% / 14.9 cm / 25° | 75% / 13.1 cm / 23° |

  不看軌跡的 trot（熵 0.001）是 130% / 17.8 cm / 11°。
- hexapod（ideal 訓練，ideal 馬達）：
  - 沒有誤差是 100% / 0.5 cm / 0°。
  - 雜訊 10 cm、10°：100% / 1.2 cm / 1°。
  - 晚 500 ms：102% / 4.1 cm / 0°。
  - 2 Hz：101% / 2.2 cm / 0°。
  - 比例 +10%：92% / 4.9 cm / 0°。
  - 航向漂 0.5°/s：99% / 6.7 cm / 1°。
  - 航向漂 1°/s：98% / 10.9 cm / 2°。
  - 上表最後兩種組合：96% / 6.8 cm / 1°、93% / 10.4 cm / 2°。
- 結論：
  - **估測可以慢、可以吵。** 雜訊到 10 cm、10°，晚到 0.5 s，2 Hz 更新，都差不到 1.5 cm。晚一點反而貼得更近：policy 平常落後軌跡幾公分，看到的位置比實際還落後，就走快一點。
  - **估測不能漂。** policy 照估測走，估測錯多少機器人就錯多少：
    - 比例誤差一比一變成走錯的距離。
    - trot 會跟著漂掉的航向轉，0.5°/s 時航向就跟不看軌跡一樣差。
    - tripod 的航向本身穩，不跟著轉，改成往側邊偏，1°/s 時偏 11 cm。
  - 所以實機的狀態估測要的是一整段步態（25–45 s）裡絕對位置準到幾個百分比、航向準到幾度，頻率和延遲不重要。trot 的漂移來自腳打滑，只靠腿和輪的里程計會被同樣的打滑帶偏（13）。

**2. 每個步態都看軌跡**（`-Pose`，seed 42，七組馬達各走一次全程）

  | 步態 | 訓練 | 觀測 | ideal | slow | lossy | worst | late | weak | extreme |
  |---|---|---|---|---|---|---|---|---|---|
  | 六足 tripod | ideal | 不看 | 98% / 2.8 cm | 100% / 1.6 cm | 90% / 9.2 cm | 91% / 7.6 cm | 102% / 3.9 cm | 86% / 12.8 cm | 90% / 8.9 cm |
  | 六足 tripod | ideal | 看軌跡 | 100% / 0.5 cm | 101% / 1.5 cm | 96% / 5.9 cm | 97% / 5.1 cm | 101% / 2.4 cm | 95% / 8.4 cm | 96% / 6.7 cm |
  | 六足 tripod | mixed | 不看 | 94% / 4.8 cm | 97% / 3.1 cm | 84% / 12.2 cm | 86% / 10.6 cm | 98% / 3.2 cm | 78% / 17.2 cm | 81% / 14.0 cm |
  | 六足 tripod | mixed | 看軌跡 | 100% / 0.5 cm | 100% / 0.7 cm | 99% / 2.1 cm | 99% / 1.7 cm | 100% / 1.0 cm | 99% / 3.0 cm | 99% / 2.3 cm |
  | 四足 crawl | ideal | 不看 | 101% / 6.5 cm | 106% / 7.2 cm | 100% / 6.5 cm | 103% / 6.8 cm | 111% / 8.2 cm | 100% / 6.4 cm | 105% / 6.9 cm |
  | 四足 crawl | ideal | 看軌跡 | 89% / 3.1 cm | 91% / 2.9 cm | 93% / 2.8 cm | 95% / 2.7 cm | 91% / 2.7 cm | 97% / 2.8 cm | 102% / 2.9 cm |
  | 四足 crawl | mixed | 不看 | 98% / 10.9 cm | 101% / 11.1 cm | 97% / 9.4 cm | 99% / 10.4 cm | 107% / 10.6 cm | 94% / 9.6 cm | 100% / 9.9 cm |
  | 四足 crawl | mixed | 看軌跡 | 86% / 3.7 cm | 88% / 3.3 cm | 90% / 3.0 cm | 92% / 2.7 cm | 89% / 3.2 cm | 91% / 2.9 cm | 94% / 2.4 cm |
  | 四足滑行 | ideal | 不看 | 103% / 31.0 cm | 103% / 32.9 cm | 103% / 28.3 cm | 103% / 30.1 cm | 103% / 36.8 cm | 102% / 26.4 cm | 103% / 28.5 cm |
  | 四足滑行 | ideal | 看軌跡 | 100% / 1.5 cm | 100% / 1.9 cm | 100% / 1.5 cm | 100% / 1.6 cm | 100% / 2.4 cm | 100% / 1.5 cm | 100% / 1.6 cm |
  | 四足滑行 | mixed | 不看 | 104% / 26.4 cm | 104% / 27.4 cm | 103% / 18.1 cm | 104% / 19.8 cm | 105% / 29.4 cm | 103% / 15.5 cm | 103% / 17.3 cm |
  | 四足滑行 | mixed | 看軌跡 | 102% / 9.2 cm | 102% / 9.2 cm | 102% / 9.2 cm | 102% / 9.5 cm | 102% / 9.4 cm | 102% / 9.0 cm | 102% / 9.4 cm |
  | 四足 trot | ideal | 不看 | 130% / 17.8 cm |  |  | 117% / 11.1 cm |  |  |  |
  | 四足 trot | ideal | 看軌跡 | 99% / 4.5 cm | 99% / 4.8 cm | 97% / 6.2 cm | 97% / 6.5 cm | 99% / 4.7 cm | 96% / 6.9 cm | 96% / 7.4 cm |
  | 四足 trot | mixed | 看軌跡 | 99% / 2.9 cm | 99% / 3.0 cm | 98% / 3.3 cm | 98% / 3.4 cm | 99% / 3.1 cm | 98% / 3.6 cm | 98% / 3.6 cm |

- 結論：
  - **四個步態看了軌跡都更準。**
    - 滑行最明顯：ideal 訓練的離軌跡從 26–37 cm 降到 1.5–2.4 cm。
    - crawl 的航向從 8–20° 降到 1–2°，離軌跡從 6–11 cm 降到 2.4–3.7 cm。
    - tripod 從 1.6–17 cm 降到 0.5–8.4 cm。
  - **看了軌跡，換馬達的影響小很多。** 例如 tripod 用 mixed 訓練的，在七組馬達上都是 99–100%、0.5–3.0 cm；不看的時候 weak 上只走 78%。
  - crawl 看了軌跡以後，前進距離是 86–102%。終點落後軌跡 1–5 cm，規劃距離只有 0.35 m，所以百分比看起來大。
  - 滑行用 mixed 訓練的那一次偏 9 cm，ideal 是 1.5 cm；多跑兩個 seed 後看得出是不同次訓練的差別（第 4 點）。

**3. 在 Isaac Sim 跑**（部署的那一套）
- 做法：
  - `export_policy.py` 把步態 policy 連同軌跡匯出成 ONNX。描述從那次訓練的 `params/env.yaml` 讀，軌跡放在 `six_leg.track`。
  - `policy_runner` 照著播：第 n 步用第 n 列，動作是對下一列的修正；`-Pose` 的 policy 用等指令節點那一步的機身狀態（`pose_source:=steps`）。
  - Isaac Sim 是 `scene_gate.usda`，`clock:=steps`，站 5 s 後開始跑軌跡。
  - `track_report` 從 `/isaac/step_state` 照 `eval_gait.py` 的定義量。
  - worst 用 `make_scene.py --actuators` 產生的場景（armature 跟著模型包），馬達模型節點用 worst 的包。
- 先對照（`policy.py` 加 ONNX 對 Isaac Lab）：同樣的狀態下，觀測、動作和關節目標的差最大 1.2e-6（trot pose、roll、tripod 各 600–1200 步）。
- 結果（Isaac Lab ／ Isaac Sim）：

  | policy | 馬達 | Isaac Lab | Isaac Sim |
  |---|---|---|---|
  | 六足 tripod，ideal，不看 | ideal | 98% / 2.8 cm / 0° | 100% / 3.4 cm / 1° |
  | 六足 tripod，ideal，不看 | worst | 91% / 7.6 cm / 1° | 95% / 4.9 cm / 1° |
  | 六足 tripod，ideal，看軌跡 | ideal | 100% / 0.5 cm / 0° | 100% / 1.2 cm / 1° |
  | 六足 tripod，ideal，看軌跡 | worst | 97% / 5.1 cm / 1° | 97% / 5.0 cm / 2° |
  | 六足 tripod，mixed，不看 | ideal | 94% / 4.8 cm / 2° | 96% / 4.0 cm / 1° |
  | 六足 tripod，mixed，不看 | worst | 86% / 10.6 cm / 1° | 89% / 7.9 cm / 1° |
  | 六足 tripod，mixed，看軌跡 | ideal | 100% / 0.5 cm / 1° | 100% / 0.9 cm / 1° |
  | 六足 tripod，mixed，看軌跡 | worst | 99% / 1.7 cm / 0° | 99% / 2.2 cm / 1° |
  | 四足 crawl，ideal，不看 | ideal | 101% / 6.5 cm / 8° | 113% / 9.2 cm / 8° |
  | 四足 crawl，ideal，不看 | worst | 103% / 6.8 cm / 10° | 120% / 11.9 cm / 11° |
  | 四足 crawl，ideal，看軌跡 | ideal | 89% / 3.1 cm / 1° | 90% / 2.0 cm / 1° |
  | 四足 crawl，ideal，看軌跡 | worst | 95% / 2.7 cm / 1° | 97% / 1.6 cm / 1° |
  | 四足 crawl，mixed，不看 | ideal | 98% / 10.9 cm / 20° | 107% / 13.4 cm / 21° |
  | 四足 crawl，mixed，不看 | worst | 99% / 10.4 cm / 18° | 113% / 14.5 cm / 20° |
  | 四足 crawl，mixed，看軌跡 | ideal | 86% / 3.7 cm / 2° | 87% / 2.9 cm / 2° |
  | 四足 crawl，mixed，看軌跡 | worst | 92% / 2.7 cm / 1° | 93% / 1.7 cm / 1° |
  | 四足滑行，ideal，不看 | ideal | 103% / 31.0 cm / 7° | 104% / 36.1 cm / 8° |
  | 四足滑行，ideal，不看 | worst | 103% / 30.1 cm / 7° | 104% / 37.8 cm / 8° |
  | 四足滑行，ideal，看軌跡 | ideal | 100% / 1.5 cm / 0° | 100% / 2.6 cm / 1° |
  | 四足滑行，ideal，看軌跡 | worst | 100% / 1.6 cm / 0° | 100% / 2.7 cm / 0° |
  | 四足滑行，mixed，不看 | ideal | 104% / 26.4 cm / 7° | 105% / 18.4 cm / 7° |
  | 四足滑行，mixed，不看 | worst | 104% / 19.8 cm / 7° | 105% / 18.5 cm / 7° |
  | 四足滑行，mixed，看軌跡 | ideal | 102% / 9.2 cm / 2° | 102% / 9.7 cm / 2° |
  | 四足滑行，mixed，看軌跡 | worst | 102% / 9.5 cm / 1° | 102% / 10.1 cm / 1° |
  | 四足 trot，ideal，不看（熵 0.001） | ideal | 130% / 17.8 cm / 11° | 132% / 21.0 cm / 12° |
  | 四足 trot，ideal，不看（熵 0.001） | worst | 117% / 11.1 cm / 12° | 122% / 16.8 cm / 13° |
  | 四足 trot，ideal，看軌跡 | ideal | 99% / 4.5 cm | 99% / 4.7 cm / 0° |
  | 四足 trot，ideal，看軌跡 | worst | 97% / 6.5 cm | 97% / 6.6 cm / 1° |
  | 四足 trot，mixed，看軌跡 | ideal | 99% / 2.9 cm | 98% / 2.3 cm / 1° |
  | 四足 trot，mixed，看軌跡 | worst | 98% / 3.4 cm | 98% / 3.1 cm / 1° |

- 結論：
  - **每個 policy 在 Isaac Sim 都走完，數字跟 Isaac Lab 差不多。**
    - 看軌跡的 policy：差 0–2 個百分點、1.1 cm 以內。
    - 不看軌跡的 policy 會漂，漂的方向和大小兩邊一樣（例如 crawl mixed 的航向，Isaac Lab 18–20°，Isaac Sim 20–21°）。
    - worst 的影響兩邊也一樣：tripod 少走、滑行和 trot pose 幾乎不變。
  - **唯一看得出的差在起點。** Isaac Sim 的機器人從垮下用 PD 站起來，軌跡開始時機身只有 0.39 m（軌跡 0.455 m）；第一秒站起來時往前挪 5–8 cm，Isaac Lab 是 2.5 cm。
    - crawl 規劃只走 0.35 m，所以不看軌跡的 crawl 在 Isaac Sim 多走 9–17 個百分點。
    - 逐秒看，兩邊的路徑除了這一段平移以外幾乎重合（航向也是）。
    - 站 10 s 再開始時挪 4.9 cm，多走的降到 6 個百分點。
    - 看軌跡的 policy 會自己拉回來。
  - 等指令節點多數 0.85–0.96 倍速（同時在訓練；GPU 最忙時 0.2 倍，steps 時鐘下只是變慢），沒有一步沒回覆；policy 一步中位數 0.9–1.0 ms。

**4. 多個 seed**（7 和 123，加上原本的 42）
- 範圍：
  - 看軌跡的四個步態，ideal 和 mixed 訓練都跑。
  - 不看軌跡的只跑 tripod：上一段「ideal 最好、mixed 沒有比較耐」講的就是它。
- 每次 1000 回合，七組馬達各走一次全程。190 次評估全部走完，沒有一台倒下。
- 三個 seed 的平均（最小–最大）：

  | 步態 | 觀測 | 訓練 | ideal | lossy | weak | extreme |
  |---|---|---|---|---|---|---|
  | 六足 tripod | 看軌跡 | ideal | 100%（100–101）／ 1.1 cm（0.5–1.4） | 96%（96–97）／ 5.4 cm（4.9–5.9） | 95%（94–95）／ 7.9 cm（7.2–8.4） | 96%（96–96）／ 6.3 cm（5.7–6.7） |
  | 六足 tripod | 看軌跡 | mixed | 100%（100–101）／ 0.9 cm（0.5–1.2） | 99%（99–100）／ 1.9 cm（1.7–2.1） | 99%（99–99）／ 2.8 cm（2.6–3.0） | 99%（99–100）／ 2.1 cm（1.8–2.3） |
  | 六足 tripod | 不看 | ideal | 96%（95–98）／ 5.0 cm（2.8–8.9） | 84%（81–90）／ 12.9 cm（9.2–15.4） | 79%（74–86）／ 17.1 cm（12.8–19.4） | 83%（78–90）／ 13.7 cm（8.9–16.3） |
  | 六足 tripod | 不看 | mixed | 96%（94–100）／ 5.2 cm（2.0–8.7） | 86%（84–88）／ 11.5 cm（9.7–12.4） | 81%（78–84）／ 15.5 cm（14.2–17.2） | 86%（81–89）／ 11.7 cm（10.2–14.0） |
  | 四足 crawl | 看軌跡 | ideal | 89%（88–91）／ 2.4 cm（1.8–3.1） | 94%（93–96）／ 2.0 cm（1.2–2.8） | 96%（94–97）／ 2.1 cm（1.3–2.8） | 100%（97–102）／ 2.3 cm（1.6–2.9） |
  | 四足 crawl | 看軌跡 | mixed | 90%（86–96）／ 2.6 cm（1.5–3.7） | 93%（89–100）／ 2.3 cm（1.1–3.0） | 94%（89–100）／ 2.4 cm（1.3–3.1） | 97%（94–103）／ 2.0 cm（1.4–2.4） |
  | 四足滑行 | 看軌跡 | ideal | 101%（100–101）／ 5.3 cm（1.5–8.9） | 101%（100–101）／ 5.3 cm（1.5–7.7） | 101%（100–102）／ 5.3 cm（1.5–7.8） | 101%（100–102）／ 5.5 cm（1.6–7.7） |
  | 四足滑行 | 看軌跡 | mixed | 101%（100–102）／ 5.0 cm（2.3–9.2） | 101%（100–102）／ 4.9 cm（2.1–9.2） | 101%（100–102）／ 4.7 cm（1.9–9.0） | 101%（100–102）／ 5.0 cm（2.2–9.4） |
  | 四足 trot | 看軌跡 | ideal | 96%（91–99）／ 4.9 cm（2.9–7.3） | 95%（91–97）／ 6.0 cm（4.1–7.7） | 94%（90–96）／ 6.6 cm（4.9–8.0） | 94%（90–96）／ 6.8 cm（5.0–7.9） |
  | 四足 trot | 看軌跡 | mixed | 98%（97–99）／ 4.2 cm（2.9–4.9） | 98%（96–99）／ 4.5 cm（3.3–5.4） | 97%（96–99）／ 4.7 cm（3.6–5.5） | 97%（95–98）／ 4.6 cm（3.6–5.5） |

- 結論：
  - **不同次訓練之間的差可以很大。** 例如：
    - 不看軌跡的 tripod，在 weak 上走 74–86%。
    - 看軌跡的滑行，離軌跡 1.5–8.9 cm。
    - 所以只訓練一次時，列之間差幾個百分點、幾公分，不能拿來比訓練方式。
  - **看軌跡時，tripod 用 mixed 訓練比較耐。**
    - lossy、weak、extreme 上，mixed 的三個 seed 都是 99–100%、1.7–3.0 cm。
    - ideal 的三個都是 94–97%、4.9–8.4 cm。
    - 兩邊的範圍不重疊。
  - trot 也是 mixed 稍好，三個 seed 之間也比較一致：平均 97–98% 對 94–96%，範圍 95–99% 對 90–99%。
  - crawl 和滑行，兩種訓練一樣。滑行 mixed 那次偏 9 cm 是 seed 的差別：ideal 訓練的三個 seed 是 1.5–8.9 cm，mixed 是 1.9–9.5 cm。
  - **不看軌跡時，tripod 用 ideal 和 mixed 訓練差不多。** mixed 在弱馬達上平均多 2–3 個百分點，範圍重疊。上一段「ideal 在每一欄都走得最遠」是 seed 42 剛好如此。

- 改了什麼：
  - `eval_gait.py`：航向誤差、訓練的 seed、`--est_*`。
  - `six_leg_lab/policy_spec.py`：`gait_policy_spec`。`gait.py` 的輪速觀測縮放改從這裡讀，數值不變。
  - `export_policy.py`：步態任務。
  - `six_leg_control`：
    - `policy.py`：軌跡、`gait_reference`、`track_error`、對軌跡的修正。
    - `policy_runner`：軌跡、`pose_source`、`on_end`、公告 `track_start` 和 `track_step`。
    - `steps.py`：保留每一步的機身狀態。
    - `track_report`：新的節點；`setup.py` 加了 entry point，`ros2 run` 要重新 build 才有，`python3 -m six_leg_control.track_report` 現在就能用。
  - `sim_isaac/make_scene.py`：`--actuators`。
  - 速度任務的匯出不變：重匯出 `2026-11-24_20-02-41` 的 metadata 跟原本的檔案完全相同。
- 限制：
  - 估測誤差是假設的模型；真的估測（漂移和打滑有關、有時會跳）還沒有。
  - Isaac Sim 的起點不同（上面）；Isaac Sim 只用了 ideal 和 worst。
  - Isaac Sim 停止時偶爾會出現一次 rclpy 收訊息的例外（20 多次裡 1 次，軌跡已結束），不影響結果。

目前進度（2026-11-26，左手接上 48→24 V 降壓模組）：
- 接法：左手的三顆 10010 接電源，4310 經 48→24 V DC-DC。降壓輸出用電錶量是 23.9 V。
  - 模組輸出端本身有兩顆 470 µF／35 V，共 940 µF，已經超過 5.6 建議的 470 µF，不用另外加。
  - 板上有 24／12 V 的輸出跳線，現在在 24 V。
  - 模組有鋁底板，比裸板大；裝上前臂後要秤重加進 URDF（5.6）。
- 唯讀檢查：
  - 四顆 DM 和夾爪都有回應。ID 照 5.6（CAN 1–4，Master 0x51–0x54，夾爪 5），失能和阻尼時故障碼都是 0。
  - DM 讀不到電壓：VBus 暫存器在這批韌體一律回 0。從保護值推得出範圍：10010 的 UV／OV 是 15／54 V，4310 是 15／32 V，沒有報過壓或欠壓，所以 4310 吃到的是 15–32 V。
- 負載測試：robot stack 在 ROS domain 41 上跑。
  - 每個關節輪流在原位附近 ±0.1 rad、0.2 Hz 擺動，kp 從 0 漸增，10010 用 kp 30，4310 用 kp 6，其他關節阻尼：

    | 關節 | 動了多少（指令 0.2 rad） | 追蹤誤差 rms | 最大出力 |
    |---|---|---|---|
    | J1 10010 | 0.174 rad | 0.045 rad | 2.8 N·m |
    | J2 10010 | 0.155 rad | 0.043 rad | 2.9 N·m |
    | J3 10010 | 0.144 rad | 0.046 rad | 2.7 N·m |
    | J4 4310 | 0.160 rad | 0.023 rad | 0.17 N·m |

  - 夾爪完整閉合、張開各 3 次，每次 1.8 s 到位，差 0.02 rad 以內。
  - J4 以 0.5 Hz 擺動，同時夾爪閉合再張開（24 V 那條線負載最大的時候）：J4 照樣跟得上（rms 0.031 rad），夾爪照樣到位。
  - 全程 `/joint_states` 100 Hz，最大間隔 12 ms；沒有故障碼，plugin 沒有逾時。溫度：馬達 28–29 °C，驅動器 29–36 °C，測試前後一樣。
- 結論：降壓模組在這些負載下撐得住，4310 和夾爪照常運作。
- 10010 接 48 V 的高轉速摩擦（四顆都空載、輸出空著；電源是 3 A 的電供）：
  - 做法：每顆輪流在 −10 和 +10 rad 之間來回，5／7／9／11／13／15 rad/s，加減速 30 rad/s²。
    - 減速要的扭矩（0.05 × 30 = 1.5 N·m）比減速箱摩擦小，所以不會回生到 48 V；電供吸收不了回生。
    - kp 30、kd 1.5，加速度前饋。
    - 等速段中間 60% 的平均扭矩就是摩擦。
  - 結果：三顆都追到 15 rad/s，沒有故障，溫度 35–36 °C。正／反方向的摩擦（N·m）：

    | 轉速 | J1 | J2 | J3 |
    |---|---|---|---|
    | 5 rad/s | 0.84／0.86 | 0.83／0.94 | 0.88／0.96 |
    | 7 | 0.84／0.92 | 0.83／0.92 | 0.89／0.99 |
    | 9 | 0.84／0.95 | 0.86／0.95 | 0.92／1.01 |
    | 11 | 0.92／1.01 | 0.96／1.00 | 0.97／1.07 |
    | 13 | 1.05／1.12 | 1.15／1.18 | 1.08／1.16 |
    | 15 | 1.40／1.23 | 1.39／1.72 | 1.60／1.50 |

  - 9 rad/s 以下約 0.85–1.0 N·m，跟 24 V 的「轉起來以後約 1.0 N·m」一致；反方向多約 0.08 N·m。
  - 11 rad/s 起變大，15 rad/s 是 1.2–1.7 N·m。
  - 15 rad/s 的扭矩抖動大：標準差 0.9–1.5 N·m，9 rad/s 以下是 0.1–0.3。這裡已經貼近 48 V 的空載極速 15.6 rad/s，電流環快飽和，這一列比較不準。
  - 11-18 另外兩顆在 15 rad/s 量到 1.7–2.2 N·m。
- 4310 的急加速和急停（大扭矩，空載），夾爪接在 24 V 上：
  - 做法：速度控制（kp 0），轉速誤差乘 kd，最多 7 N·m。
    - 急加速到 2、4、6…18 rad/s，轉 0.6 s，再急停，正反各一次。
    - 每一級後檢查 4310 的故障碼，並讓夾爪動一次。
  - 結果：每一級都做完。實際最高轉速是指令的約 1.15 倍，18 rad/s 那級衝到 20.7 rad/s（空載極速約 20.9）。
    - 急停 30–70 ms 停下（含指令延遲和 10 ms 的取樣）。
    - 取樣到的最大扭矩 0.4–3.3 N·m：峰值只有幾 ms，100 Hz 的狀態抓不到，實際更大。
    - 4310 全程維持使能，沒有跳過壓，所以 24 V 那條線沒到 32 V；夾爪每一級後都照常動。
  - 20.7 rad/s 時轉子的動能約 0.54 J。全部回到 940 µF 的話會到約 40 V，但 OV 沒跳，表示至少六成變成損耗（線圈、摩擦）或被驅動器自己吃掉。峰值到底幾伏要用示波器量，電錶太慢。
- 還沒測的：4310 持續的大扭矩（要卡住輸出軸做堵轉）、帶負載的發熱（13）。

## 13. 還沒驗證和還沒決定的事項

還沒驗證：

- 兩台電腦的情況，目前只在同一台電腦上測過：
  - 實際的時鐘偏差（chrony，有線和 Wi-Fi）。
  - `ROS_STATIC_PEERS` 搭配 container 的 UDPv4 設定能不能找到對方，`experiment pair` 跨兩台電腦接兩個 domain。
  - 跨機器的衝突檢查。
- NSSM 模型包放進迴路裡跑：目前只用理想模型包跑過迴路。synthetic_demo 的 NSSM 只在匯出時跟 PyTorch 比對過，那是假的致動器。
- 由人操作 GUI 的流程（開檔、按 Yes、Play）用 `scene_gate.usda` 跑一次。測試是用腳本代替人開檔、按 Play；ScriptNode 是用設定值允許的，沒有真的出現 Warning 對話框。
- 模型包還沒有延遲參數（5.3）。馬達本身的延遲在 100 Hz 的回授裡分不出來（12，2026-11-20：指令生效後的第一個回授就看得到大半的扭矩）；要更細，得用比 100 Hz 快的記錄。
- 真的 policy 匯出成 ONNX 後，觀測的慣例跟 Isaac Lab 是否一致：重力方向的符號、四元數的順序、關節順序、`last_action` 是 clip 前還是 clip 後。
- AIPC（PN54）跑得動全部的執行程式嗎：policy、兩顆 D455 的高程圖、定位建圖和導航、狀態估測一起跑時的 CPU 負載和延遲（設計原則 7）。
- 實機上的 `policy_runner` 還沒接實機的 IMU（`cmp10a_imu_hardware`）跑過。
- 實機的 policy 跟著 `joint_states` 跑（`clock:=states`）時，一步要在約 8 ms 內算完並送出，才趕得上 controller 的下一個週期；桌機上 28 個關節的隨機權重代用品，從狀態的時間戳記到送出中位數 4.6 ms、最慢 6.4 ms（12，2026-11-20）。AIPC 上、加上感知一起跑時還沒量；`policy_runner` 每 500 步會報告有幾步可能太晚。Isaac Lab 的環境（`sim_isaaclab`）現在照 `actuators.yaml` 固定延遲 4 步；要不要改成每次重置在一個範圍內隨機（`robot_cfg(delay=(min, max))` 已經支援），還沒決定。
- 序列（`command_player`）在模擬那份還是照電腦的時鐘、經 controller 送，同樣會被 frame 打散；要比對開迴路的反應，它也要改成跟著物理步跑（同一個 `/isaac/step_policy`）。
- 真的 policy（更大的網路）跟著物理步跑時，每 4 步多出來的等待還在不在 frame 的餘裕裡（現在每步等 1.12 ms）。
- 等指令節點換成真的模型之後還能不能一倍：訓練好的 NSSM（可能更大）、真的 policy、更多模擬感測器（現在每步 1.5 ms／5 ms，frame 40 Hz 估計還有 10–20% 餘裕）。
- 場景比較複雜時（感測器、地形、多台機器人），開視窗的 frame 開銷會多多少（現在開視窗只多約 1.6 ms）。
- 物理步放大（例如 100 Hz）能快多少、準確度掉多少。
- 外面的模型換成 NSSM 後，算一次要多久；要在下一個 tick 之前算完（現在 PD 只要 0.11 ms）。
- Isaac 用內建的 ROS 函式庫、container 用系統版本時，會不會出現 Fast DDS 的 `sequence size exceeds remaining buffer`（訊息解不開、被丟掉）。dynamic model 簡報的車子專案看得到。
- PhysX 能不能在模擬中即時套用新的 `armature`（kp、kd 改變時，5.4）。
- 把 Isaac 的關節設到實機的角度：沒有對應的 ROS service，用 drive 帶過去再放開夠不夠準。
- 模型在外面、模擬比即時慢時，要讓 policy 閉迴路跑，controller 和 policy 都要跟著模擬時間（`/clock`）走。
- drive 阻尼近似靜摩擦的效果夠不夠（5.2）。不夠時再考慮 PhysX 的 `physxJoint:jointFriction`：它只有一個無單位的係數，上限是係數 ×（關節傳遞的力 + 力矩），跟負載成正比，表達不了減速箱那種「不論負載，起動約要 1.8 N·m」的摩擦。
- 皮帶在編碼器之後，它的拉伸和背隙能不能從資料學到；要不要在關節端加編碼器。
- 馬達回授的電流扭矩重複性是否夠好。要看測試架的資料。
- 扭矩計的頻寬，以及它和 CAN 記錄的時間同步。
- 馬達模型的流程只在模擬測試架上驗證過。真實馬達的資料能不能擬合到同樣的程度還不知道。
- 訓練出來的 J 是否正確，沒有被網路學走。
- 翻面對應表是否正確。機構完成後在模擬裡把機器人翻面，跑同一個測試，結果應與正立相同。
- IMU 的實際輸出頻率；SEN0581 在室外的表現。
- 遠端終端在 J3（5.6）：J3 之後沒有終端的線，腳約 0.3–0.4 m、手約 0.5–0.6 m，超過 CAN 標準在 1 Mbps 下的 30 cm。機器人上用實際長度的線、100 Hz 連續跑幾分鐘，動到 J3、J4 讓線跟著彎，統計每個裝置沒回覆的次數；有掉幀就改成末端外接 120 Ω（5.6）。
- 輪子的模型（5.2、`actuators.yaml` 的 `wheels`）：OID 驅動器的速度環多硬、停住時會不會像位置控制一樣把輪子定住，還沒在實機量；現在的 kd 1.0 是暫定值，也是外面顯式算的上限；扭矩上限 2.5 N·m 用的是 URDF 的 effort，也還沒量。要更硬時，速度環改走阻尼通道（12，2026-11-24，站姿的兩個問題），停住的部分可能還要加位置項。
- Isaac Lab 的獎勵和指令範圍還沒調：同一台機器人上重訓的 policy 前進只到 0.39 m/s（指令 0.5），輪子扭矩大多頂在上限（12，2026-11-24，同一台機器人）。測試架的複製品（6.2）還沒建。
- 對馬達模型的容忍度（12，2026-11-25）：
  - 看軌跡的四個步態（ideal、mixed 訓練）和不看軌跡的 tripod 各跑了三個 seed：不同次訓練之間的差可以到 12 個百分點、7 cm（12，2026-11-26）。其他列（slow、lossy 訓練、不看軌跡的 crawl 和滑行）還是只有一次。
  - 步態 policy 用狀態估測的位姿（8），但狀態估測還沒有。
    - trot 的漂移來自腳打滑，只靠腿和輪的里程計估位置會被同樣的打滑帶偏，可能要加相機（D455）的視覺里程計或定位。
    - 做好後要量它在一整段步態裡漂多少。
  - 真的馬達模型（NSSM）出來後，要加進評估。
  - lossy 的摩擦用 tanh 平滑，起動只到約 1.1 N·m（量到的是 1.8），也撐不住靜止的負載。
- 步態 policy 在 Isaac Sim 的起點跟 Isaac Lab 不一樣（12，2026-11-26）：機器人從垮下用 PD 站起來（`stand_time` 5 s），軌跡開始時比軌跡低 4–6 cm，第一秒站起來時往前挪 5–8 cm。距離短的步態（crawl 0.35 m）看得出來。要完全照 Isaac Lab 的起點比，要能把機身和關節直接設到軌跡起點的狀態（6.1 的起始姿勢，還沒驗證）。
- URDF 的六節 J3–J4 連桿現在還加著每顆 129 g 的降壓模組，整台多 0.77 kg；降壓模組放在身體（5.6），秤重後要改加到 `base_link`。模擬由產生的那一層覆寫 test04 的質量，零動作站的高度不變（0.425 m）。
  - 新的機構圖畫好後，照實際位置更新 URDF、重新匯出 test04。
  - 在那之前訓練的 policy 都沒有這 0.77 kg（2026-11-26 以前的全部）。
- 站姿：`stand.py`（test04）的站姿讓兩隻手的夾爪也撐在地上，手腕的 4310 被地面推離目標（12，2026-11-24）。真的站姿和 policy 的初始姿勢要不要讓手臂離地，還沒決定。
- 6 個 USB2CAN 接在同一個 hub、每條 100 Hz 時，延遲和掉幀是否正常；各轉接器的序號是否都不同；USB2CAN 和 ToF（A010）是不是 full-speed 裝置，買到的兩個 hub 是不是 Multi-TT（`lsusb -t`、`lsusb -v`）。
- Arduino Mega（`mega_hub`）：韌體讀兩顆 GPS（NAV-PVT 5 Hz）和六顆紅外線（100 Hz），標時間後經 USB 送給 AIPC，實測 0 錯誤；ROS 2 node 發布 NavSatFix（5 Hz）、Range（100 Hz）。GPS 還沒在室外定位過；紅外線還沒校正，A2、A3 有沒有對調還沒確認。
- DM-J4310-2EC（24 V 版）：空載的轉速、摩擦、慣量都量了（12，2026-11-20），到 18 rad/s 都追得上；急加速和急停到 20.7 rad/s 時沒有跳過壓（12，2026-11-26）；持續的大扭矩（堵轉）還沒測。轉子慣量（I_BW 2000 下從指令看的 0.0025 kg·m²）已填進模型包（5.5）。它的 OV 是 32 V（手冊建議值），UV 讀到 15 V，手冊建議 20 V，還沒改。
- DM-J10010 減速箱：靜摩擦 2.0–2.6 N·m，轉起來以後只剩約 1.0 N·m，0.5–7 rad/s 之間幾乎不隨轉速變（空載、24 V，12，2026-11-20）；48 V 時 9 rad/s 以下約 0.85–1.0 N·m，11 rad/s 起變大，15 rad/s 是 1.2–1.7 N·m（12，2026-11-26；11-18 另外兩顆是 1.7–2.2）。馬達模型的阻尼通道（5.2）表達得了「起動難、轉起來輕」嗎；裝上皮帶後，關節端的 kp 到馬達端要除以 (60/14)² ≈ 18.4，小誤差時出的力夠不夠推開這段靜摩擦。
- DM 驅動器在加速時少給的扭矩（12，2026-11-24）：電流環沒補反電動勢，從指令看等於慣量是暫存器值的（1 + c / I_BW）倍；I_BW 改成 2000 後約 1.35 倍（5.6）。
  - I_BW 2000：48 V、空載時，10010 到 15 rad/s、4310 急加速和急停都穩定（12，2026-11-26）；10010 在 15 rad/s 貼近電壓上限時扭矩抖動變大。帶負載的大扭矩還沒試。
  - 帶負載的發熱：之前 DM-8009 在測試架上帶負載 3–5 分鐘就過熱（出廠設定）。10010、4310 撐固定負載時，扭矩和溫度隨時間怎麼變（能連續出多少扭矩），I_BW 1000 和 2000 有沒有差，都還沒量。模擬和 RL 要用這個限制。
  - 量到的是 24 V、空載；10010 接 48 V 後要再量一次。
  - 理想 MIT 模型和 `scene_gate.usda` 已改用 I_BW 2000 下從指令看的慣量（5.4、5.5）。站立在 Isaac Sim 跑過，穩、不抖（12，2026-11-24）；四個步態的 policy 也在 Isaac Sim 跑過，跟 Isaac Lab 一致（12，2026-11-26）。之後 I_BW 改了，要用 `dm_bench.py pulse` 重量這兩個值。
- 每個關節的方向（`mechanical_reduction` 的正負）和零點（`offset`）：bringup 裡現在全是 1 和 0，機構組好後逐一量。
- 皮帶關節的減速比：J2、J3 的 `mechanical_reduction` 現在是 1，因為測試台上是沒裝皮帶的裸馬達。裝上皮帶後要改成 60/14，否則回報的關節角是真實的 4.29 倍，關節端的增益也會原封不動送到馬達（kd 20 會被 MIT 協定的上限截成 5）。要做成開關，不靠手改。裝好後數齒確認是 60T:14T 的同步皮帶。

還沒決定：

- 驗證 policy 的頻率和場合。Isaac Lab 的常見設定是 policy 50 Hz。
- 腳踝的紅外線測距要量什麼。若是腳底離地距離，目前的型號不適用。
- 觀測定義要寫成 numpy 和 PyTorch 通用，還是兩份實作加一致性測試。
- BC 老師的用法：模仿老師動作的損失，還是追蹤參考步態的獎勵（8.1）。
- 等指令節點的正式版：做成 script node，由 `make_scene.py` 寫進場景（程式本身只有一份，放在 repo 裡）。setup 時也要設定時間軸，並關掉場景原本的指令路徑（6.1）。
- 馬達模型「準確到一定程度」的標準。可能的指標：
  - 測試架上沒拿來訓練的資料，扭矩誤差多少。
  - 接上已知負載重播時，位置誤差多少。
  - 在幾個工作點線性化，比較極點和時間常數跟物理推算是否一致（Dynamics-model 的 CCF 和 Jacobian 做法，dynamic model 簡報 p.26–38）。
- 皮帶的共振要不要在場景裡把馬達轉子做成獨立的物體（6.5）。
- 示範資料從哪裡來（模擬裡的步態程式、實機，或兩者）；policy 的動作空間要不要加上 kp、kd。

## 14. 名詞

| 名詞 | 意思 |
|---|---|
| MIT 模式 | 一種馬達指令格式：主控端送 q*、q̇*、kp、kd、τ_ff，由馬達驅動器高速計算 PD |
| NSSM | 神經狀態空間模型。用神經網路表示「狀態怎麼更新、輸出怎麼由狀態決定」的離散時間模型 |
| armature | 模擬器裡加在關節上的等效慣量：轉子慣量加上步內反應那一項 |
| 步內反應比例 | 驅動器的 PD 在一個物理步之內就完成的反應所占的比例，0 到 1 |
| 顯式、隱式 | 顯式：用這一步開始時的狀態計算力。隱式：把力和這一步結束時的狀態一起解，步長大也穩定 |
| 高程圖 | 以格點記錄地面高度的地圖 |
| 正立編號 | 假設機器人正立時的關節和感測器編號。翻面時由對應層換算成實際的編號 |
| 馬達模型 | DM 的馬達和內建減速箱，到輸出軸為止：狀態加 MIT 指令 → 輸出軸扭矩（5.2） |
| 整機模型 | 輸出軸之後的一切：姿勢、狀態加每顆馬達的扭矩 → 整機怎麼動（6.5） |
| lockstep | 模擬器暫停，由外面每算完一步才推進一步；不保證即時 |
| 2 倍 graph tick | ROS graph 每個物理步跑兩次：一次發出狀態，一次寫入外面算好的指令，下一個物理步就用上；不用暫停（6.1） |
| 指令來源 | 產生 MIT 指令的程式：序列播放或 policy。每份 stack 旁邊各跑一份，一起開始，指令不經過網路（5.7） |
| 開迴路、閉迴路比對 | 開迴路：兩邊收到逐筆相同的指令，比反應，用來調模型。閉迴路：兩邊跑同一個 policy、各讀自己的狀態，看表現有沒有轉移過去 |
| 等指令節點 | 場景裡的一段程式，在每個物理步之前發出狀態、等外面回覆同一步的扭矩再讓物理走；frame 的開銷由好幾步分攤（6.1） |
| simulation_interfaces | ROS 2 控制模擬器的標準介面（推進、暫停、設定物體狀態）。Isaac 由 `isaacsim.ros2.sim_control` 提供 |
| 逆動力學 | 由量到的 q、q̇、q̈ 和機構模型，算出產生這個動作需要的關節扭矩 |
| BC（behavior cloning） | 用示範資料、以監督式學習學出 policy |

## 15. 參考資料

- [YDLIDAR T-mini Plus 規格書](https://cdn.soselectronic.com/productdata/6e/cf/9b94bb2f/t-mini-plus.pdf)
- [DFRobot SEN0581 說明頁](https://wiki.dfrobot.com/sen0581/)
- [Yahboom 10 軸 IMU 模組](https://github.com/YahboomTechnology/10-axis_IMU_Module)
- [dynamic model 簡報（SCREAM Lab）](https://docs.google.com/presentation/d/1X_OWqUYJeHAVcku8fjZbxD2bRT5ANGOgSYGVLFK2i7g/edit?usp=sharing)：馬達的狀態空間和 CCF（p.1–38）、Isaac 的延遲和 2 倍 graph tick（p.39–53）、輪子對齊和 PhysX 摩擦（p.98–110）
- [isaac_motor_control](https://github.com/jcjcjc0705/isaac_motor_control)：`actuator_model` 的前身；2 倍 graph tick、延遲檢查、激勵訊號的安全規劃
- [Dynamics-model](https://github.com/jcjcjc0705/Dynamics-model)：線性和非線性 NSSM、CCF 正則化、用 Jacobian 還原矩陣
