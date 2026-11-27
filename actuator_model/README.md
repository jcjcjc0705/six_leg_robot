# actuator_model：馬達模型辨識

用測試架的資料訓練一個馬達模型：輸入 MIT 指令和關節狀態，輸出關節扭矩。訓練結果匯出成
「模型包」，Isaac Sim 和 Isaac Lab 載入同一份。

模型是串接式神經狀態空間模型（cascaded NSSM），外加兩個跟加速度有關的參數（轉子慣量、
步內反應比例），這兩個參數交給模擬器當 armature。

整套流程目前只在模擬測試架（`bench/synthetic_bench.py`）上驗證過，還沒有接過真實硬體。

## 流程總覽

```
測試架（目前是 bench/synthetic_bench.py）
        |
        v  results/<experiment>/data/train.csv, test.csv
plot_data.py          檢查資料涵蓋範圍、馬達回授的重複性
        |
        v
train.py              訓練 cascaded NSSM、轉子慣量、步內反應比例
        |
        v  results/<experiment>/models/*.pth, scalers/*.json, runs/
visualize_model.py    預測扭矩與量測比對
        |
        v
export_package.py     匯出模型包，並確認逐步執行與訓練時一致
        |
        v  actuator_model/models/<actuator>/
bench/closed_loop_check.py   接上已知負載閉迴路重播，跟記錄的運動比對
```

## 環境

需要 PyTorch，依賴列在 `requirements.txt`。現有的 conda 環境 `motor-control` 可以直接用。

**所有指令都從 repo 根目錄執行**，因為 config 裡的路徑是相對路徑：

```bash
conda activate motor-control
cd six_leg_robot
```

## 所有參數都在 config.py

所有腳本都**不接受命令列參數**。要調整設定，請編輯 `actuator_model/config.py`。
`ExperimentConfig` 是 frozen dataclass，需要臨時變體請用 `dataclasses.replace`。

| 分組 | 代表參數 | 說明 |
|---|---|---|
| 路徑 | `experiment`, `actuator` | 輸出落在 `results/<experiment>/`；模型包落在 `actuator_model/models/<actuator>/` |
| 回合結構 | `dt`, `command_hold_steps`, `episode_len`, `burn_in_steps` | 一列 = 模擬器的一個物理步（5 ms） |
| CSV 欄位 | `command_cols`, `state_cols`, `motor_torque_col`, `sensor_torque_col` | |
| 致動器 | `torque_limit`, `nominal_kp`, `nominal_kd`, `inertia_init`, `within_step_init` | 關節端 SI 單位 |
| 模型 | `state_dim`, `hidden_dim`, `history_window` | |
| 訓練 | `batch_size`, `learning_rate`, `epochs`, `device` | |
| 激勵 | `signal_mix`, `signal_ranges`, `cmd_amplitude` | 激勵的是 MIT 的目標角度 |
| 負載 | `load_inertias`, `brake_levels` | 每個回合抽一組 |
| 模擬測試架 | `syn_*` | 只描述假的致動器，訓練不讀這些 |
| 可視化 | `viz_train_episodes`, `viz_test_episodes`, `inspect_episode_id` | |

預設的 `experiment` 和 `actuator` 都叫 `synthetic_demo`，表示來源是模擬測試架。
錄真實馬達時兩個都要改名。

## 操作步驟

### 1. 產生資料

```bash
python -m bench.synthetic_bench
```

寫出 `train.csv` 和 `test.csv`，會覆寫既有檔案。測試集用訓練集沒有的訊號種類
（`SMOOTH_NOISE`）。

### 2. 檢查資料

```bash
python -m actuator_model.plot_data
```

對 `data/` 下每一份 CSV 印出涵蓋範圍，並輸出 `<檔名>_analysis.png`。右下角那張圖是
馬達回授的檢查：等速時把回授扭矩對扭矩計畫出來。點落在一條細線上，代表回授的重複性夠好；
散成一片就代表回授不可靠，不適合拿來當 A 段的標準答案。

### 3. 訓練

```bash
python -m actuator_model.train
tensorboard --logdir results/<experiment>/runs
```

預設 60 個 epoch，在 CPU 上約 5 分鐘。這個模型很小、又是逐步迴圈，實測 CPU 比 GPU 快。

### 4. 檢視預測

```bash
python -m actuator_model.visualize_model
```

印出訓練集和測試集的 RMSE（模型對理想 MIT），並對 `viz_*_episodes` 指定的回合各畫一張圖。

### 5. 匯出模型包

```bash
python -m actuator_model.export_package
```

匯出後會把一個回合逐列餵給模型包，跟訓練時整段滾動的結果比對。兩者不一致就不會回報成功。

### 6. 閉迴路檢查

```bash
python -m bench.closed_loop_check
```

把模型包接上資料裡記錄的負載（慣量、磁煞），用 200 Hz、扭矩在一步內固定的方式
重播測試集，再跟記錄的位置和速度比對。扭矩誤差小不代表能拿來模擬：模型在模擬器裡會吃到
自己造成的狀態，誤差會累積，所以要看這一步的結果。

### 還沒有訓練資料時

```bash
python -m actuator_model.ideal
```

匯出理想 MIT 致動器的模型包：MIT 公式加扭矩上限和扭矩-轉速限制，沒有摩擦和損失，結果偏樂觀。

- `config.py` 的那一個：`<actuator>-ideal`。
- `ideal.py` 裡 `DATASHEETS` 的每顆馬達各一個：`dm10010-ideal`、`dm4310-ideal`。
  - 數字取自規格書，扭矩上限用額定值。
  - 模型訓練好以前，模擬就用這兩個（`robot/config/actuators.yaml`）。

```bash
python -m actuator_model.hypotheses
```

寫出「真的馬達可能跟理想不一樣」的假設模型包，給測試 policy 對馬達模型的容忍度用（sim_isaaclab 的步態任務）。每顆馬達各一個，都是理想致動器加上下面的改動。拿來訓練的兩組：

- `<馬達>-slow`：驅動器比量到的慢。轉子慣量用 I_BW 1000 下的值（× 1.75 / 1.35），再加 2 個物理步（10 ms）自己的延遲（100 Hz 回授分不出來的範圍）。
- `<馬達>-lossy`：減速箱摩擦照測試台量到的，扭矩和轉速少 15%（電池壓降、發熱）。
  - DM-J10010：Stribeck 曲線，靜止 1.8 N·m 降到庫倫 0.5 N·m，加上 0.095 N·m·s/rad。5 rad/s 時約 1.0 N·m、15 rad/s 時約 1.9 N·m，跟測試台一樣。
  - 摩擦的方向用 tanh 平滑（10010 用 0.3 rad/s），所以起動時最多只到約 1.1 N·m，也撐不住靜止的負載。
  - DM-J4310：沒有量過，照額定扭矩比例（3 / 40）縮小。

另外四組只拿來跑、不拿來訓練（package.json 標 `held_out: true`），看 policy 遇到訓練範圍外的馬達會怎樣：

- `<馬達>-worst`：slow 和 lossy 疊在一起。兩者各自都訓練過，但沒有一起出現過。
- `<馬達>-late`：理想致動器加 4 步（20 ms）自己的延遲，加上控制迴圈共 40 ms，超過 slow 的 30 ms。
- `<馬達>-weak`：比 lossy 更差：扭矩和轉速少 30%，摩擦 1.5 倍。
- `<馬達>-extreme`：全部超出範圍：weak 的扭矩和摩擦、late 的延遲，轉子慣量 1.6 倍。

`IdealActuator` 的摩擦參數預設是 0，原本的 `-ideal` 模型包不受影響。

### 7. 給 Isaac Sim 用：ONNX

```bash
python -m actuator_model.export_onnx      # 需要 onnx（requirements.txt）
```

把 `models/` 底下每一個模型包匯出成 `model.onnx`，放在同一個資料夾。Isaac Sim 的馬達模型節點用它，所以機器人 image 不需要 PyTorch。

- **內容：** 模型的單步，以關節為批次，輸入、輸出跟下面的介面一樣（在馬達的輸出軸端）。
- **狀態：** 理想模型沒有狀態，所以給它一個大小 1、原樣傳過去的狀態。
- **metadata：** 包的 J、步內比例、dt、扭矩上限、延遲，寫在 `six_leg.actuator` 裡。
- **檢查：** 匯出後用沒見過的輸入跟 PyTorch 比對，誤差太大就失敗。
- **重跑：** 每次匯出新的模型包後重跑一次。

### 測試

```bash
python -m unittest discover tests
```

## 資料格式

一列是一個物理步（`dt`）。

| 欄位 | 說明 |
|---|---|
| `time` | 從收集開始起算的秒數 |
| `episode_id` | 回合編號。每個回合要剛好 `episode_len` 列，否則會被丟掉 |
| `signal_type` | 激勵訊號種類，用來分層切分驗證集 |
| `cmd_pos`, `cmd_vel`, `cmd_kp`, `cmd_kd`, `cmd_tau_ff` | 時刻 t_k 送出的 MIT 指令 |
| `pos`, `vel` | 時刻 t_k 的關節位置和速度 |
| `tau_motor` | 馬達回授的電流換算扭矩 |
| `tau_sensor` | 扭矩計讀值 |
| `load_inertia` | 扭矩計負載側的慣量（磁煞轉子、聯軸器；空載時沒有） |
| `brake_torque` | 該回合的磁煞設定 |

**兩個扭矩欄位是區間平均，不是瞬時值。** 第 k 列的 `tau_motor` 和 `tau_sensor` 是
(t_k, t_k+1] 這段時間內的平均，也就是「第 k 列的指令和狀態所造成的扭矩」。真實測試架的
記錄程式要照這個方式重新取樣：扭矩計和馬達回授用比 `dt` 快的頻率記錄，再對每一列的區間
取平均。這個定義跟模擬器的用法一致（模擬器在 t_k 算出扭矩，施加到 t_k+1），訓練時的
加速度項也是照這個定義推導的，不能改成瞬時值。

所有量都是關節端的 SI 單位。`load_inertia`、`brake_torque` 不是模型的
輸入，模型不能看到負載；它們只用在閉迴路檢查。

## 模型

```
u = [q*−q, q̇*−q̇, q̇, kp, kd, τ_ff, τ_MIT]，再堆疊過去 history_window 列

u ──▶ [A：電氣段] ──▶ 回授扭矩的殘差 ──(detach)──┐
│                                                 ├──▶ [B：機械段] ──▶ 輸出扭矩的殘差
└─────────────────────────────────────────────────┘
```

- **τ_MIT** 是理想 MIT 公式的結果（截在 `torque_limit`）。兩段預測的都是相對於 τ_MIT 的
  殘差，輸出層初始為零，所以還沒訓練的模型就等於理想 MIT 致動器。
- **A 段**的標準答案是馬達回授的扭矩，**B 段**是扭矩計。B 段多看到 A 段的預測，但不回傳
  梯度，兩段各自訓練。
- 單段是離散時間的狀態空間模型：`y = g(x) + D·u`，`x ← (1−a)·x + a·f(x, u)`，
  `a` 是可學習的洩漏率。

### 兩個跟加速度有關的參數

這一列的加速度要等這一列模擬完才知道，網路沒辦法提供，所以另外用兩個純量表示，訓練時
乘上事後算出的加速度：

```
預測的回授扭矩   = τ_MIT + A 的殘差 − 步內比例 × R × 加速度
預測的扭矩計讀值 = τ_MIT + B 的殘差 − 步內比例 × R × 加速度 − 轉子慣量 × 加速度
R = kd·dt/2 + kp·dt²/6
```

- **轉子慣量**：馬達轉子換算到關節端的慣量。
- **步內反應比例**（0 到 1）：驅動器的 PD 迴路比 `dt` 快得多，一列之內速度一變它就跟著
  反應，所以一列的平均扭矩已經包含對這一列加速度的反應。沒有延遲的理想驅動器是 1，
  電流環的延遲會讓它變小。少了這一項，網路就得自己去猜加速度，等於去學測試架的負載。

兩者在模擬器裡合成 armature，由物理引擎放進質量裡一起解：

```
armature = 轉子慣量 + 步內比例 × (kd·dt/2 + kp·dt²/6)
```

armature 跟該關節的 kp、kd 有關，而且只在模型包自己的 `dt` 下成立。

## 模型包

```
actuator_model/models/<actuator>/
├── weights.pt      權重和正規化常數
├── package.json    重建模型的參數、轉子慣量、步內比例、訓練資訊
└── model.onnx      同一個模型的單步，給 Isaac Sim 的馬達模型節點（export_onnx.py）
```

兩個檔案必須成對使用。載入的一方要能 import `actuator_model`。

```python
from actuator_model.package import load_package

package = load_package("actuator_model/models/<actuator>", device="cuda")
state = package.module.initial_state(count)          # 環境重置時呼叫
armature = package.armature(kp, kd)                  # 設成該關節的 armature

# 每個物理步呼叫一次；所有引數都是 [count] 的張量，關節端 SI 單位
tau_output, tau_motor, state = package.module(
    cmd_pos, cmd_vel, kp, kd, tau_ff, pos, vel, state)
```

- `tau_output` 施加到關節上。
- `tau_motor` 是預期的馬達回授，實機上可以跟真的回授比對。
- 理想致動器和訓練出來的模型是同一個介面，可以直接互換。

## 在模擬測試架上的結果

模擬的致動器刻意做得不理想：回授扭矩有比例誤差且會飽和、電流環有延遲、指令晚一列生效、
減速機有摩擦。預設設定下（480 個回合，負載慣量 0.02、0.1、0.5 kg·m² 混合）：

| 項目 | 結果 |
|---|---|
| 驗證集 R² | 99.8% |
| 轉子慣量 | 由 0.008 學到 0.0103（真值 0.012） |
| 步內反應比例 | 0.46 |
| 測試集扭矩計 RMSE | 模型 0.37 N·m，理想 MIT 4.18 N·m |
| 閉迴路位置 RMSE | 模型 0.0074 rad，理想 MIT 0.0344 rad |
| 匯出後逐列執行與訓練的差距 | 9.5e-7 N·m |

對沒看過的負載慣量（0.05、0.25、1.0、1.4 kg·m²），扭矩 RMSE 在 0.25–0.56 N·m 之間，
跟鄰近看過的慣量相當；閉迴路位置誤差是理想 MIT 的 1/4 到 1/6。

只用輕負載（0.02 kg·m²）訓練時，換到 0.5 kg·m² 扭矩 RMSE 是 0.73 N·m，混合訓練後
降到 0.56 N·m。原因是輕負載的資料裡扭矩很少長時間飽和（1.7% 的列），重負載下卻有 11%
以上。所以 `load_inertias` 要涵蓋關節在機器人上實際帶的慣量。

這些數字只說明流程是通的、參數找得回來。真實馬達的結果要等真實資料。

## 換成真實測試架

1. 寫一支記錄程式，輸出上面「資料格式」的 CSV，取代 `bench/synthetic_bench.py`。空載的部分已經有
   `six_leg_control` 的 `bench_noload`（走 ros2_control，每列記下指令和回授），加上扭矩計和磁煞時
   從它擴充。
   激勵訊號用 `signals.py` 的 `build_training_schedule` 和 `render_command` 產生，
   兩邊的排程才會一樣。
2. 在 `config.py` 設定 `experiment`、`actuator`、`torque_limit`、`nominal_kp`、
   `nominal_kd`、`inertia_init`，以及實際有的 `load_inertias`、`brake_levels`。
3. `syn_brake_speed` 是閉迴路檢查裡磁煞從靜止到滿扭矩的過渡轉速，要改成符合實際的磁煞。
4. 皮帶關節接著皮帶一起錄，所有量用關節端表示，學出來的慣量就是關節端的值。
5. 訓練後把學到的轉子慣量跟驅動器辨識的值（暫存器 0x0C × 減速比²）、以及空載實驗的最小平方法
   （`six_leg_control` 的 `bench_analysis`）比對。這兩個是轉子本身的慣量。DM 驅動器的電流環沒補
   反電動勢，轉子加速時少給扭矩，所以從指令看（自由振盪的 kp / ω²、前饋扭矩脈衝）慣量是它們的
   （1 + c / I_BW）倍：出廠的 I_BW 1000 時約 1.75 倍，機器人用的 2000 約 1.35 倍
   （docs/ARCHITECTURE.md 5.6、12，2026-11-24）。從指令學出來的 J 落在哪一個，
   要看扭矩是用哪一種量的。

## 注意事項

- **模型只在訓練用的 `dt` 下成立。** 換物理步長要重新取樣資料、重新訓練。
- **一列的扭矩是區間平均。** 改成瞬時值的話，步內反應那一項就不成立。
- **每個回合從零狀態開始滾動**，前 `burn_in_steps` 列不算誤差。模擬器裡環境重置時要
  呼叫 `initial_state`。
- **每一輪換一個 `experiment` 名稱**，之前的輸出才不會被覆寫。
- **`results/` 和 `synthetic_demo*` 的模型包在 .gitignore 內。** 真實馬達的模型包會
  進 git。
- **訓練預設不保證位元級可重現。** 需要嚴格重現時把 `deterministic` 設為 `True`。
