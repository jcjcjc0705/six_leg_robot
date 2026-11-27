# six_leg_control：指令來源

同一份指令來源，在每一份 robot stack 旁邊各跑一份：實機或 mock 在 `/`，Isaac 的複製品在 `/sim`。兩台電腦（實機在 AIPC、模擬在桌機）也一樣，各跑各的。實機和模擬各在自己的 ROS domain，平常互相看不到；虛實對照時 `pair_bridge` 只轉「什麼時候開始」，指令本身不經過網路（`docs/ARCHITECTURE.md` 5.7）。

平常在 dev container 裡（`docker/scripts/dev.sh` 進去，先用 `r` 建置）用 `ros2 run six_leg_control experiment` 啟動（`experiment_cli.py`，下面簡寫成 `experiment`）。它在兩個 ROS domain 找這台電腦的 stack（每份 stack 的 `stack_info` 在 `/six_leg/stacks` 留的資訊），替每份各開一個節點，各在自己的 domain：

```bash
ros2 run six_leg_control experiment play examples/stance_sway.csv     # 每台參與的電腦都執行
ros2 run six_leg_control experiment start                             # 任一台執行一次：1 秒後一起開始
```

| 節點 | 做什麼 |
|---|---|
| `experiment` | 上面這些的入口（`experiment_cli.py`）：在兩個 domain 找這台電腦的 stack（`/six_leg/stacks`），替每份 stack 各開一個來源、錄製程序，Ctrl-C 一起停；`play`、`policy`、`start`、`status`、`stop`、`record`、`pair`、`compare` |
| `command_player` | 播放指令序列檔（開迴路）。每一份 stack 收到的指令逐筆相同，用來比對反應、調模型 |
| `policy_runner` | 執行 ONNX policy（閉迴路）。每一份讀自己 stack 的狀態，所以指令會慢慢不同，用來看 policy 在模擬和實機上表現一不一樣 |
| `experiment_start` | 列出網域上所有指令來源，送出開始時間 |
| `experiment_recorder` | 每次開始錄一個 bag（只錄這台的 stack），所有來源結束後停止（`experiment record`）。有 Isaac 那份時，`experiment.json` 也記下模擬用的模型（`/isaac/models`：模型包和 sha256） |
| `experiment_compare` | 把實機（`/joint_states`）和模擬（`/sim/joint_states`）依開始時間對齊，逐關節比較（`experiment compare`） |
| `track_report` | 只在桌機：步態 policy 在 Isaac Sim 跑完它的軌跡時，從等指令節點每一步的機身狀態算出跟 Isaac Lab `eval_gait.py` 一樣的數字（見下面「步態 policy」） |
| `pair_bridge` | 虛實對照時把實機和模擬的 ROS domain 接起來（`experiment pair`）：`/experiment/ready`、`/experiment/start` 雙向，其他都不轉，包括 `/cmd_vel`。轉過的訊息標 `relayed`，不會再轉回去 |
| `bench_noload` | 測試架的空載辨識：對一個 DM 關節送激勵、記錄每一筆回授（見下面「空載辨識」） |
| `bench_analysis` | 從 `bench_noload` 的記錄算出延遲、摩擦、轉子慣量 |

## 開始的方式

1. 每個來源啟動後，向自己的 controller_manager 查詢有哪些 controller、各有哪些關節。所以測試台和整台都能用，不用另外列關節。
2. 準備好後，每秒在 `/experiment/ready` 廣播一次：節點、電腦、檔案名稱和 sha256、狀態。
3. `experiment_start` 收集這些廣播，列成一張表，然後在 `/experiment/start` 送出開始時間 T（現在加 1 秒）。實機和模擬在不同的 domain，所以要先開著 `experiment pair`，另一邊的來源才收得到；來源以「電腦 + 節點名稱」區分。
4. 每個來源用自己的時鐘等到 T，一起開始。

**兩台電腦的時鐘要對齊**（chrony）。`experiment_start` 會顯示每個來源的「時鐘偏差加網路延遲」，超過 5 ms 會提醒。開始時間已經過了 20 ms 以上才收到的話，來源會拒絕開始。

**不強制版本一致。** 兩邊可以跑不同的檔案，例如比較兩個模型或兩個 policy。`experiment_start` 會提醒檔案不同，錄下的資料裡也有每個來源的 sha256。

## 錄製和比對

```bash
ros2 run six_leg_control experiment record                    # 每台參與的電腦都開著，Ctrl-C 停止
ros2 run six_leg_control experiment compare                   # 最新的錄製，以及另一台複製過來、同一個實驗編號的錄製
ros2 run six_leg_control experiment compare <名稱> --window 3 8   # 只比開始後 3–8 秒
```

錄製：
- 每次 start 錄一份，存在 `experiments/recordings/<實驗編號>_<電腦>/`，裡面有：
  - bag（mcap）。
  - `experiment.json`：開始時間，以及每個來源的檔案、sha256 和最後的狀態。
- 錄的內容：
  - 這台 stack 的 `joint_states`、`dynamic_joint_states`、MIT 和輪子的指令、imu、tf。
  - 有 Isaac 那份時，再加上 Isaac 的指令、step_state、step_command、IMU（`/isaac/imu`）和 odom。
  - 以及 `/experiment/*` 和 `/cmd_vel`。
- 永遠有一個暫停中的 `ros2 bag record` 在等，topic 都已經找好，收到 start 才恢復錄製，所以不會漏掉開頭。
- 所有來源都結束（holding、done、stopped、refused）1 秒後停止；最長 10 分鐘。
- 檔案的擁有者是你，不是 root。

比對：
- 兩邊的 `joint_states` 以開始時間對齊，各用自己電腦的接收時間，假設兩台時鐘已經同步。
- 重新取樣成 1 kHz 後，逐關節計算：
  - q rms、q max：位置差。
  - dq rms：速度差。
  - lag：延遲。先扣掉兩邊各自的平均再找，所以重力造成的下垂算偏差、不算延遲。
- 位置先 unwrap，因為 Isaac 的輪子角度每 2π 會繞回去。
- 輸出到第一份錄製的資料夾：`compare_<編號>.csv`、`aligned_<編號>.csv`（100 Hz）、`compare_<編號>.png`（差最多的 6 個關節）。

## 開始前的安全檢查

每次開始時，以下情況會拒絕開始，並在 `/experiment/ready` 回報原因：

- 最近 0.5 s 沒有 `joint_states`。
- 有別的節點也在送同一個 controller 的指令，例如 mirror_commands（MIRROR=true）或另一個來源。
- 第一筆指令在目前狀態下要求的扭矩，`kp·(q*−q) + kd·(q̇*−q̇) + τ_ff`，有任一個關節超過 `max_start_torque`（預設 5 N·m）。序列檔要從目前姿勢附近開始，或讓 kp 從 0 漸增。policy 可以設 `stand_time`。

停止（Ctrl-C 或 `experiment stop`）後就不再送指令，controller 在 0.5 s 後切到阻尼。

## 空載辨識（`bench_noload`、`bench_analysis`）

測試架上一顆馬達的輸出軸空著（沒有負載）時量得到的東西（`docs/ARCHITECTURE.md` 7.3）。指令經 mit_controller、`damiao_hardware`，跟實機一樣是 100 Hz（7.4）；每收到一筆 `joint_states` 就算出並送出下一筆，跟 policy 一樣。在 dev container 裡、robot stack 旁邊執行：

```bash
docker exec -it -u "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_HOME=/tmp/six_leg_ros six_leg_dev bash
source $ROS_UNDERLAY/setup.bash && source /workspaces/install/setup.bash
ros2 run six_leg_control bench_noload all arm_l3_gripper_l       # 或 latency / breakaway / speed / sine / ringdown
ros2 run six_leg_control bench_analysis /experiments/bench/<檔名>.csv
```

stack 不在預設的 ROS domain 時，`docker exec` 加上 `-e ROS_DOMAIN_ID=<號碼>`。以你的 uid 執行，記錄的檔案才是你的。

| 實驗 | 做法 | 得到 |
|---|---|---|
| `latency` | 小的目標步階（10010 被摩擦擋住、不會轉） | 用第 k 筆狀態算的指令，第幾筆回授看得到 |
| `breakaway` | 目標以固定速率慢慢移開再回來，只用 kp 當彈簧 | 每次滑動前的扭矩（靜摩擦）、慢速滑動時的扭矩 |
| `speed` | 一串轉速的梯形運動，正反兩個方向，最多一圈 | 每個轉速的摩擦扭矩、追不追得上 |
| `sine` | 一串頻率的正弦目標 | 轉子慣量和摩擦：回授扭矩 = J × 角加速度 + Tc × sign(轉速) + b × 轉速 的最小平方法 |
| `ringdown` | 目標步階，kd 很小 | 振盪時驅動器實際給的剛性 ÷ kp（DM 在出廠的 I_BW 1000 時約 0.57，改成 2000 後約 0.74：電流環沒補反電動勢，轉子加速時少給扭矩，見 ARCHITECTURE 12，2026-11-24；不能拿 kp / ω² 當轉子慣量） |

- 關節依名稱判斷馬達：每肢的 J4 是 4310，其他是 10010；`--motor` 可以指定。參數在 `bench_noload.py` 的 `PROFILES`，10010 的是照測試台的 24 V 訂的（空載極速 7.8 rad/s；48 V 時轉速可以到約 15）。
- 輸出軸要能在起點的正方向轉一整圈；其他關節只給阻尼。
- 安全：kp 從 0 漸增；超出行程、超過速度上限、故障、溫度到 60 °C 就切到阻尼並結束；`joint_states` 停了指令也跟著停，controller 0.5 s 後切到阻尼。
- 記錄：`/experiments/bench/<時間>_<實驗>_<關節>.csv`，第一行是設定的 JSON，每列是一筆回授和用它算出的指令。`bench_analysis` 在旁邊寫出 `.json`（數字）和 `.png`（整段的圖）。
- kp、kd 照 MIT 協定的量化換算成馬達實際收到的值（12 bit、無條件捨去，kp 10 實際是 9.89）。
- 2026-11-20 左手四顆的結果見 `docs/ARCHITECTURE.md` 12。
- 100 Hz 看不到一個週期裡面的事。要 1 kHz 的記錄（從指令看的慣量、回授扭矩的延遲、匯流排的回覆率），停掉 stack 後用 `damiao_hardware` 的 `dm_bench.py`，它直接接 USB2CAN（見該 package 的 README）。

## 指令序列檔（CSV）

```
# 註解
t,leg_lf1_lf2.q,leg_lf1_lf2.kp,leg_lf1_lf2.kd,leg_lf2_lf3.q,...,leg_lf_wheel.v
0,0,0,1,0,...,0
0.01,...
```

- `t`：從開始算起的秒數，從 0 開始遞增。每一列維持到下一列（零階保持）。
- DM 關節：`<關節>.q`（rad）、`.kp`、`.kd` 必填；`.dq`（rad/s）和 `.tau`（N·m）可省略，省略時是 0。單位是關節端的 SI 單位，跟 `mit_msgs/MitCommand` 一樣。
- 輪子：`<關節>.v`（rad/s）。
- stack 有的關節，檔案裡都要有。檔案有、stack 沒有的關節會被略過，例如整台的檔案在測試台上播。
- 參數：
  - `rate`：送出的頻率，預設 200 Hz。
  - `on_end`：序列播完之後怎麼做。`hold`（預設）保持最後一列；`stop` 停止送出。
  - 播完之後，可以再收一次 start，從頭播。
- 範例：`experiments/examples/make_examples.py`。

## ONNX policy

一個輸入（觀測，`[1, N]` float32），一個輸出（動作，`[1, M]`）。

觀測和動作的定義放在模型的 metadata `six_leg.policy`（JSON）。模型沒有這個 metadata 時，改讀旁邊同名的 `.json`。訓練端匯出時寫進去。

```json
{
  "rate_hz": 50,
  "default_joint_pos": {"leg_lf1_lf2": -0.785},
  "observation": [
    {"term": "base_ang_vel", "scale": 0.25},
    {"term": "projected_gravity"},
    {"term": "velocity_commands"},
    {"term": "joint_pos_rel"},
    {"term": "joint_vel_rel", "scale": 0.05},
    {"term": "last_action"}
  ],
  "action": {"joints": ["..."], "scale": 0.25, "kp": 200.0, "kd": 20.0,
             "wheels": ["..."], "wheel_scale": 10.0}
}
```

觀測項目的名稱跟 Isaac Lab 一樣：

| 名稱 | 內容 |
|---|---|
| `base_ang_vel` | IMU 的角速度，機身座標 |
| `projected_gravity` | 重力在機身座標中的方向 |
| `velocity_commands` | `/cmd_vel` 的 vx、vy、wz；超過 0.5 s 沒更新就當成 0 |
| `joint_pos_rel` | q 減去 default |
| `joint_vel_rel` | q̇ |
| `last_action` | 上一步的原始輸出 |

- 每一項都可以加 `scale` 和 `clip`，先 clip 再乘 scale。
- `joints` 預設是 `action.joints`。

動作：

- 先輸出關節，再輸出輪子。
- 關節：q* = default + scale × a，q̇* = 0，τ_ff = 0，kp 和 kd 固定（ARCHITECTURE 8）。
- 輪子：轉速 = wheel_scale × a。

policy 的關節必須跟 stack 的關節完全相同，所以整台的 policy 不能在測試台上跑。

IMU 的來源：

- 預設（`imu_source:=imu`）：stack 的 `sensor_msgs/Imu`，topic 是 `imu`（實機 `/imu`，模擬那份 `/sim/imu`），由 `imu_sensor_broadcaster` 發。
  - 模擬：IMU 來自 `scene_gate.usda` 的等指令節點，100 Hz（`isaac_sim_hardware` 的 `imu_model_node.py`）。
  - 實機：要等 CMP10A 的驅動。
  - 含 NaN 的訊息當成沒有 IMU：模擬的 IMU 在 Isaac 沒在跑時會發 NaN。
- 即時場景 `scene.usda` 沒有 IMU：`experiment policy … --realtime` 改用 `/isaac/odom` 的機身姿態（`imu_source:=odom`），policy 照電腦時鐘跑（`clock:=wall`）。
  - 它的角速度是世界座標，runner 會先轉成機身座標（`odom_angular_frame` 預設 `world`）。
  - 實測（2026-11-19）：機身繞 x 轉 90°、繞世界 z 以 1 rad/s 轉動時，odom 回報 (0, 0, 1)；機身座標應該是 (0, 1, 0)。

policy 什麼時候算（`clock`）：

- `states`（預設，實機）：跟著這份 stack 的 `joint_states`。每 n 筆一收到就算、就送，n 是 policy 的週期除以 `joint_states` 的週期（100 Hz、50 Hz 時是 2，開始時從時間戳記算出，不是整數倍就拒絕開始）。
  - 用同一個控制週期的 IMU：等時間戳記跟那筆 `joint_states` 相同的 IMU，最多 `imu_wait`（這個模式預設 0.002 s），等不到就用最新的。
  - 指令趕在 controller 的下一個週期前送到，所以從量到狀態到生效固定兩個週期（100 Hz 時 20 ms，`docs/ARCHITECTURE.md` 12 的實測），跟模擬那份的 `policy_delay_steps` 一樣。
  - 每 500 步報告：從狀態的時間戳記到送出的時間、有幾步可能太晚（超過一個週期減 0.5 ms）、跳過幾筆狀態、幾步沒等到同週期的 IMU。
  - 實測（mock，28 個關節的代用品）：中位數 3.8 ms 送出，沒有一步太晚。
- `wall`：照電腦的時鐘，每 1/rate 秒用最新的狀態算一次，指令經 controller 送出。它跟 controller 週期的相位是碰運氣，一次執行裡大致固定：落在週期邊界附近時，那一整次的延遲是 30 ms，不是 20 ms。`ros2 run six_leg_control experiment` 在即時場景（沒有等指令節點）用它。
- `steps`（模擬那份，`ros2 run six_leg_control experiment` 自動設）：跟著 `scene_gate.usda` 等指令節點的物理步，每 `physics_hz / rate` 步（200 Hz、50 Hz 時是 4 步）用那一步的狀態和 IMU 算一次，跟 Isaac Lab 一樣（`steps.py`）。
  - 指令帶著步數發到 `/isaac/step_policy`，馬達模型節點等它到了才讓它該作用的那一步走；同一份指令也照常送給 controller。
  - 停止時送出結束訊號，馬達模型節點退回 controller 的指令。
  - `stand_time` 用模擬的時間算。等不到下一步超過 1 s（Isaac 暫停）就停止。
  - 參數：`step_prefix`（`/isaac`）、`physics_hz`（200）、`imu_wait`（等那一步的 IMU 最多幾秒，這個模式預設 0.01，等不到就用最新的）。
  - 指令從第 k + `policy_delay_steps` 步開始作用（馬達模型節點，`robot/config/actuators.yaml`，現在是 4）。
  - 實測：指令在那一步的狀態發出後約 1.1 ms 到，沒有跳步，等指令節點維持 1.00 倍速（`docs/ARCHITECTURE.md` 6.1）。

其他參數：

- `stand_time`：先在這段時間內，讓 kp 從 0 漸增到 policy 的 kp，同時把目標設在 default 姿勢，之後才開始執行 policy。
- `max_input_age`：運作中如果 `joint_states` 或 IMU 超過這個時間（預設 0.1 s）沒有更新，就停止送指令。

### 步態 policy

`sim_isaaclab` 的步態模仿 policy 照著一條參考軌跡走（test_six_leg 的步態），軌跡跟著 policy 一起放在 metadata 裡：

- `six_leg.policy` 多一段 `track`（步態名稱、列數、目標距離、各階段），動作多一個 `"reference": "track"`。
- `six_leg.track`：軌跡本身（base64 的 `.npz`：關節、輪子、機身位置和速度、每隻腳的擺動和負重，每個 policy 步一列）。
- `sim_isaaclab/scripts/export_policy.py --task SixLeg-Gait-…` 匯出，描述直接從那次訓練的 `params/env.yaml` 讀（觀測的順序、scale、站姿），所以跟訓練時一樣。

執行方式：

- policy 開始（`stand_time` 之後）時軌跡從第 0 列開始，第 n 步用第 n 列。
- 動作是對軌跡的修正：q* = q(n + 1) + scale × a，輪子轉速 = wheel(n + 1) + wheel_scale × a。
- 多兩個觀測：
  - `gait_reference`：軌跡的下一列（關節減 default、輪子、機身速度和高度、擺動、負重），有 `lookahead` 時再加更後面幾列的輪子和機身速度。
  - `track_error`（`-Pose` 任務的 policy 才有）：軌跡在機身前方和左方多遠、航向差多少。它需要機身的位置和航向：`pose_source:=steps` 用等指令節點那一步的機身狀態（模擬那份、`clock:=steps` 時的預設），`pose_source:=odom` 用 `pose_topic`（預設 `odom`）的 `nav_msgs/Odometry`。實機要等狀態估測；沒有位姿時拒絕開始。開始時的位姿就是軌跡的起點。
- 開始時在 `/experiment/ready` 公告 `track_start`（還有 `clock:=steps` 時的物理步數 `track_step`），錄下的資料可以跟軌跡對齊。
- 軌跡結束時（`on_end`）：`hold`（預設）停掉 policy、一直送軌跡的最後一列，狀態 `holding`；`stop` 不再送，狀態 `done`，controller 逾時後進阻尼。

在 Isaac Sim 量測（桌機，模擬的 domain）：先開 `track_report`，再照常 `experiment policy`、`start`。

```bash
ros2 run six_leg_control track_report /experiments/<policy>.onnx [--out report.json]
```

它等 `/sim` 的 `policy_runner` 公告 `track_step`，之後每 4 個物理步取一次機身和關節狀態，直到軌跡結束，然後報告完成與否、前進距離、xy 和高度誤差、航向誤差、關節誤差、最大傾角，定義跟 `eval_gait.py` 一樣。高度是離 `--ground_z`（test04 的地面，0）的高度。

onnxruntime 裝在機器人 image 裡：模擬的馬達模型節點也要用它。
