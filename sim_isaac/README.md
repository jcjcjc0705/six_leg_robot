# sim_isaac

Isaac Sim 那一邊的東西。機器人那一邊是 `robot_image/hardware/sim/isaac_sim_hardware`（`hardware:=isaac`），用法見根目錄 README 的「Isaac Sim」。

Isaac 由你自己開，程式端只跑 ROS，不碰 Isaac 的啟動、視窗和環境：
1. 用 `isaac-sim.selector.sh` 開 Isaac。ROS Bridge Extension 選 `isaacsim.ros2.bridge`。
2. File > Open → `sim_isaac/scene.usda` 或 `sim_isaac/scene_gate.usda`（見下）。
3. 跳出 ScriptNode Warning 時按 **Yes**，MitGains 或等指令節點才會執行。每次開 Isaac 都要按一次。
4. 按 Play。

| 場景 | PD 在哪裡算 | 用途 |
|---|---|---|
| `scene.usda` | PhysX drive（Isaac 裡） | 看動作、整合測試、mirror |
| `scene_gate.usda` | 外面的馬達模型（理想或 NSSM 的模型包），等指令節點每個物理步等它回覆 | 馬達模型在外面、即時：比對實機和模擬、驗證馬達模型（ARCHITECTURE.md 6.1） |

兩個場景都接同一份 bringup（`isaac.sh`、`sim.sh`、`both.sh`），機器人那邊不用改。`scene_gate.usda` 的馬達模型節點跟著 `hardware:=isaac` 一起啟動；沒有它時，等指令節點會改用阻尼繼續跑。Isaac 的終端機每 5 秒印一行 `[step_gate]` 的狀態（倍速、沒回覆的步數）。

| 檔案 | 內容 |
|---|---|
| `scene.usda` | 要開的場景。以 `test_six_leg/test04.usd` 為 sublayer，test04.usd 本身不動，只蓋過 ROS 2 graph 的設定：<br>- 5 個 topic 都加上 `/isaac` 前綴<br>- 兩個 joint state 訂閱只留最新一筆<br>- domain 固定 1，跟 container 一樣，不管 Isaac 是怎麼開的 |
| `make_scene.py` | 產生 `scene.usda`；加 `--gate` 產生 `scene_gate.usda`，加 `--tick2x` 產生 `scene_tick2x.usda`，加 `--lockstep` 產生 `scene_lockstep.usda`。test04.usd、`step_gate.py`、`robot/config/actuators.yaml` 或模型包改了以後重跑：`~/Desktop/isaac_sim_5.1/python.sh sim_isaac/make_scene.py [--gate]`。可以加 `--source` 換場景、`--domain` 換 domain |
| `scene_gate.usda` | 馬達模型在外面、即時的場景（`make_scene.py --gate`）：<br>- 物理 200 Hz、frame 40 Hz<br>- 等指令節點寫在場景裡<br>- 原本的關節路徑關掉<br>- drive 改成扭矩模式<br>- armature 由 `actuators.yaml` 和模型包算出 |
| `step_gate.py` | 等指令節點的程式，`make_scene.py --gate` 把它整段寫進 `scene_gate.usda`。改了這裡要重新產生場景 |
| `scene_lockstep.usda` | lockstep 用的場景（`make_scene.py --lockstep`）：物理步和 frame 都是 200 Hz，一個 frame 剛好一個物理步。開了之後不按 Play，由 ROS 推進（ARCHITECTURE.md 6.1） |
| `scene_tick2x.usda` | 模型在外面時用的場景（`make_scene.py --tick2x`）：物理 200 Hz、frame 400 Hz，ROS graph 每個物理步跑兩次。照常按 Play（ARCHITECTURE.md 6.1） |
| `lockstep_tests/` | 模型在外面時的實測腳本：2 倍 graph tick、sim_control 推進 |
| `stand.py` | 站姿範例（功能層）：以 six_leg_test 的站姿和增益對 6 肢送 `MitCommand`，每 2 秒印出 `/isaac/odom` 的機身高度與關節誤差。只用於模擬 |

- **不要直接開 `test04.usd`。** 它的 topic 沒有前綴，Isaac 發的 `/joint_states` 會跟機器人的 `joint_state_broadcaster` 撞在一起。在「兩者」模式下，還會混進實機的 `/joint_states`。
- **Isaac 不需要設任何環境變數。**
  - domain 已經寫在 `scene.usda` 裡。
  - Isaac 用一般使用者執行、container 是 root，兩邊的 shared memory 互相讀不到。會跟 Isaac 溝通的 container 都設成只用 UDP，所以 Isaac 維持預設就好。
- **lockstep 例外**（`scene_lockstep.usda`）：
  - `isaacsim.ros2.sim_control` 的 service 用 Isaac 行程的 `ROS_DOMAIN_ID`，沒設就是 0，不是場景裡寫的 domain。推進節點用 domain 0 呼叫它們，其他 topic 照樣在 domain 1，所以 Isaac 還是不用設環境變數。
  - 它要用 Isaac 內建的 ROS 函式庫，所以不要從已經 source 系統 ROS 2 的終端機開 Isaac。
  - 細節見 `docs/ARCHITECTURE.md` 6.1。

- **`scene_gate.usda` 跟 sim_control 一樣，在 Isaac 裡用內建的 rclpy**，所以不要從已經 source 系統 ROS 2 的終端機開 Isaac。用 `isaac-sim.selector.sh` 開就沒問題。
- **它會調整 Isaac 的主迴圈 rate limit**：Play 時設成 40 Hz，關掉場景時改回原值。
