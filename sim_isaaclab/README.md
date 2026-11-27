# sim_isaaclab

六足機器人在 Isaac Lab 裡的機器人、致動器和 RL 環境（`docs/ARCHITECTURE.md` 6.2、8）。不開畫面、多個環境平行，不經過 ROS：馬達模型包在行程內批次計算，跟 Isaac Sim 的馬達模型節點用同一份程式和權重。

## 安裝（一次）

Isaac Lab 2.3.2 接在桌機的 Isaac Sim 5.1（binary），放在自己的 conda 環境 `isaaclab`，不動 Isaac Sim 自帶的 Python：

```bash
git clone --depth 1 --branch v2.3.2 https://github.com/isaac-sim/IsaacLab.git ~/Desktop/IsaacLab
ln -s ~/Desktop/isaac_sim_5.1 ~/Desktop/IsaacLab/_isaac_sim
cd ~/Desktop/IsaacLab
conda create -y -n isaaclab --override-channels -c conda-forge python=3.11 importlib_metadata
./isaaclab.sh --conda isaaclab            # 環境已經在：只寫啟用時的環境變數（接上 Isaac Sim）
conda activate isaaclab
./isaaclab.sh --install rsl_rl
# 2026-11-24 照上面裝完要補的：
pip install "setuptools<81" && pip install --no-build-isolation flatdict==4.0.1 && pip install -e source/isaaclab
pip install tensordict==0.8.3 "packaging<24"      # rsl-rl-lib 3.1.2 拉進來的 tensordict 要新版 torch
pip install -e <repo>/sim_isaaclab                 # 本套件；numpy 要留在 1.x
```

- conda 環境用 conda-forge 建：預設的 Anaconda 頻道要先同意它的服務條款。
- `flatdict` 的安裝腳本要 `pkg_resources`，新版 setuptools 拿掉了，核心的 `isaaclab` 因此沒裝上。
- 驗證：`./isaaclab.sh -p scripts/reinforcement_learning/rsl_rl/train.py --task Isaac-Velocity-Flat-Unitree-Go2-v0 --headless --num_envs 64 --max_iterations 2`。

**在這個環境裡 pip install 會刪掉 Isaac Sim 自己的套件。** conda 環境把 Isaac Sim 的 `pip_prebundle` 資料夾放在 PYTHONPATH 上、排在自己的 site-packages 前面；pip 要換一個套件的版本時，移除的是它先找到的那份，也就是 Isaac Sim 的，新版裝進 conda 環境。Isaac Sim 自己跑的時候就少了那個套件。

- 2026-11-24 安裝時被移除了 numpy、psutil、typing_extensions、packaging、torch、torchvision、torchaudio，Isaac Sim 因此載入不了 ScriptNode，`scene_gate.usda` 的等指令節點沒有執行。用 Isaac Sim 自己的 pip 照原版本裝回原資料夾後恢復。
- 每次在這個環境 pip install 之後跑 `python3 sim_isaaclab/scripts/check_isaac_sim.py`：比對每個 `pip_prebundle` 原本打包的套件，缺了就印出照原版本裝回去的指令。
- 新的套件先看清楚 pip 要換掉哪些（`pip install --dry-run`），能用 `--no-deps` 就用。

## 使用

都在 repo 根目錄、`conda activate isaaclab` 之後：

```bash
python3 sim_isaaclab/scripts/make_usd.py                      # -> sim_isaaclab/usd/six_leg.usda（不進 git，見下）
python -u sim_isaaclab/scripts/check_env.py                   # 零動作站 4 s：關節、致動器、PhysX 裡的 armature 和力的上限、站姿
python sim_isaaclab/scripts/train.py --task SixLeg-Velocity-Flat-v0 --headless --num_envs 4096 --max_iterations 1500
python sim_isaaclab/scripts/play.py --task SixLeg-Velocity-Flat-Play-v0 --num_envs 16   # 開畫面看
python -u sim_isaaclab/scripts/eval_commands.py --task SixLeg-Velocity-Flat-v0   # 固定的速度指令表，跟 Isaac Sim 比
python sim_isaaclab/scripts/export_policy.py --task SixLeg-Velocity-Flat-v0   # -> experiments/<實驗>_<run>_<回合>.onnx

# 步態模仿（見下面的「步態任務」）
python3 sim_isaaclab/scripts/export_gaits.py                  # test_six_leg 的步態 -> sim_isaaclab/gaits/<步態>.npz（不進 git）
python sim_isaaclab/scripts/train.py --task SixLeg-Gait-Hexapod-Ideal-v0 --headless --num_envs 4096 --max_iterations 1500
python -u sim_isaaclab/scripts/eval_gait.py --gait walk_hexapod --trained ideal --motors slow   # 換一組馬達模型跑
python -u sim_isaaclab/scripts/eval_gait.py --gait trot_quadruped --trained ideal --pose --motors ideal --est_yaw_rate 1   # 位姿估測有誤差時
python sim_isaaclab/scripts/export_policy.py --task SixLeg-Gait-Trot-Ideal-Pose-v0   # 連軌跡一起匯出，給 policy_runner
```

- `train.py`、`play.py` 是 Isaac Lab 的 rsl_rl 腳本，先註冊這裡的任務，其他選項都一樣。紀錄在 `sim_isaaclab/logs/rsl_rl/<實驗>/<時間>/`。
- `check_env.py`、`eval_commands.py` 要用 `python -u`：Isaac Sim 關閉時直接結束程式，緩衝的輸出會丟掉。
- `eval_commands.py`：停 5 s、前進 0.5 m/s 10 s、原地轉 0.5 rad/s 6 s、後退 0.3 m/s 6 s、停 4 s，每段取後 60% 的平均。沒有觀測雜訊、沒有隨機化，摩擦是標稱值，跟 Isaac Sim 的 sim-to-sim 測試同一個指令表、同一種算法。
- 匯出的 ONNX 帶著 `six_leg.policy`，可以直接給 `experiment policy` 在 Isaac Sim（`scene_gate.usda`）或實機上跑（`six_leg_control` 的 README）。步態 policy 的描述從那次訓練的 `params/env.yaml` 讀（觀測的順序和 scale、站姿、動作的 scale），軌跡放在 `six_leg.track`；在 Isaac Sim 用 `six_leg_control` 的 `track_report` 量，數字跟 `eval_gait.py` 的定義一樣。

## 任務

| 任務 | 站姿 |
|---|---|
| `SixLeg-Velocity-Flat-v0`、`…-Play-v0` | `six`：六肢都 J2 = J3 = −45°、手腕 −180°（`sim_isaac/stand.py`），夾爪也著地 |
| `SixLeg-Velocity-Flat-ArmsUp-v0`、`…-Play-v0` | `arms_up`：腳同上，手臂舉起（70°、−40°、−30°，test04 四足步態的） |

平地、追速度指令（vx −1–1 m/s、vy −0.2–0.2 m/s、wz −1–1 rad/s，10 s 換一次）。

- **觀測（89）：** `base_ang_vel`（× 0.25）、`projected_gravity`、`velocity_commands`、`joint_pos_rel`（24 個關節）、`joint_vel_rel`（24 個關節和 4 個輪子，× 0.05）、`last_action`。
- **動作（28）：** 24 個關節的 q* = 站姿 + 0.25 × a（q̇* = 0、τ_ff = 0，kp 和 kd 是每個關節的名目值），然後 4 個輪子的轉速 = 10 × a rad/s。
- **頻率：** 物理 200 Hz（模型包的步長），policy 50 Hz。
- **獎勵：** 速度追蹤（線速度、角速度），懲罰垂直速度、橫滾和俯仰角速度、機身傾斜、關節扭矩和加速度、動作變化、結束。
- **隨機化：** 地面摩擦、機身質量、出生位置和朝向。
- **結束：** 機身碰地、傾斜超過 1 rad、20 s。
- 觀測和動作的定義、縮放在 `six_leg_lab/policy_spec.py`，環境和匯出共用。

### 步態任務

`SixLeg-Gait-<步態>-<馬達>-v0`（和 `…-Play-v0`）：照 test_six_leg 的 rule-based 步態（`six_leg_test/gaits.py`）走，看 RL 對馬達模型的容忍度。

- **步態：** `Hexapod`（六足 tripod，24.6 s、1.5 m）、`Crawl`（四足 crawl，縮成 0.4 m，44.5 s）、`Roll`（四足用輪子滑行 1 m/s，29.5 s、5 m）、`Trot`（四足對角小跑，45.5 s、1 m）。都從 `six` 站姿開始，包含放低機身、換腳位、舉手臂。
- **馬達：** `Ideal`、`Slow`、`Lossy`，各用 `actuator_model/models/<馬達>-<組>`（`robot_config.MOTOR_SETS`，`actuator_model/README.md`）；`Mixed` 是 4096 個環境平均分給三組（`MixedPackageActuator`，各自的延遲和 armature），policy 不知道自己用的是哪一組。紀錄在 `logs/rsl_rl/six_leg_gait_<步態>_<組>/`。`Worst`、`Late`、`Weak`、`Extreme`（`robot_config.HELD_OUT_SETS`）不拿來訓練，只有 `…-Play-v0`，給 `eval_gait.py --motors` 測訓練範圍外的馬達。
- **參考軌跡：** `export_gaits.py` 把每個步態的時間表照 50 Hz 取樣：24 個關節的目標角度、輪子轉速（著地時跟著小腿反轉、不在地上滾；滑行時照速度）、機身的位置和速度、每肢的擺動進度和負重。`gait_test` 依實際機身位姿做的修正（落點、手腕和輪子讓開）不在裡面，交給 policy。
- **動作（28）：** 修正量。q* = 參考角度 + 0.2 × a（q̇* = 0、τ_ff = 0、kp 和 kd 固定，跟部署的 policy 一樣），輪子轉速 = 參考 + 5 × a（`Roll` 是 2 × a：用 5 時光是探索就會把滑行的機身甩出軌跡）。
- **熵係數：** `Roll` 和 `Trot` 用 0.001（`GAIT_ENTROPY`），其他 0.005。用 0.005 時這兩個步態探索的雜訊越訓練越大，訓練不收斂。
- **觀測（129）：** `base_ang_vel`、`projected_gravity`、下一步的參考（關節、輪子、機身速度和高度、每肢的擺動和負重）、`joint_pos_rel`、`joint_vel_rel`、`last_action`。`Roll` 另外看 0.1 s 和 0.2 s 後的輪子轉速和機身速度（141）：輪子驅動晚 0.08 s 加上控制迴路的 4 步才反應，不提前加速的話機身會落後軌跡超過 0.4 m。
  - `…-Pose` 任務（`SixLegGaitEnvCfg.pose`，紀錄在 `six_leg_gait_<步態>_<組>_pose/`，`eval_gait.py --pose`）再多看軌跡在哪裡（`gait.track_error`，+3）：軌跡位置減機身位置（機身朝向的座標，x 向前、y 向左）和朝向誤差。沒有這一項，policy 看不到自己偏離軌跡多少。到實機上要靠狀態估測的位姿。
- **獎勵：** 追關節（手腕權重 0.1：撐地時會被地面推開）、機身位置、高度、速度、朝向；懲罰傾斜、扭矩、加速度、動作變化、結束。
- **開始：** 訓練時 75% 的回合從軌跡上隨機的時間開始（照參考設好機身和關節），後段一開始就練得到。
- **結束：** 走完、機身碰地、傾斜超過 35°、機身離軌跡 0.4 m 或高度差 0.15 m。
- **評估（`eval_gait.py`）：** 從軌跡開頭走到結束，沒有雜訊和隨機化，只有倒下會提早結束。報告走完的比例、走了規劃距離的幾成、機身離軌跡多遠、航向差幾度、關節誤差、最大傾斜，並附加到 `logs/gait_eval.jsonl`（含訓練的 seed）。
  - `--pose` 的 policy 可以改給「狀態估測」的位姿（`--est_*`，`gait.TrackErrorEstimate`）：從真實的移動推算，帶比例誤差（`--est_scale`：估測走了 1 + 這個倍數那麼遠）和航向漂移（`--est_yaw_rate` deg/s，每台隨機正負，漂掉的航向也會讓推算的位置轉向），加高斯雜訊（`--est_pos_noise` m、`--est_yaw_noise` deg），晚 `--est_delay` 個 policy 步，每 `--est_hold` 步才更新一次。每次重設時從真實位姿開始。
- 只給零動作（純 PD 照參考走）時，六足 tripod 每次走約 10 s 就偏離軌跡 0.4 m。
- `train.py` 的 `--seed` 可以換隨機種子（預設 42）。

### 步態任務的結果（2026-11-25～26，對馬達模型的容忍度）

四個步態 × 用 ideal、slow、lossy、mixed 訓練（各 1000 回合），每個 policy 在三組訓練過的馬達和四組 held-out 的馬達上各走一次全程。表格和細節在 `docs/ARCHITECTURE.md` 12（2026-11-25 的兩段、2026-11-26 的第一段）。

- 每一格都是 32 台全部走完，沒有一台倒下。
- 同一個 policy 換馬達，tripod、crawl、滑行的前進距離只差幾個百分點，沒訓練過的馬達（worst、late、weak、extreme）也一樣；差別主要在不同次的訓練之間。
- tripod 在扭矩少、摩擦大的馬達上少走：lossy 8–17、weak 12–24 個百分點，不論用哪一組訓練（馬達推不動那麼快）。
- 不看軌跡時，mixed 跟只用 ideal 訓練的差不多：tripod 三個 seed 平均，mixed 在弱馬達上多 2–3 個百分點，範圍重疊。
- trot 原本的結果很亂（9–136%），原因有兩個，都跟馬達模型無關：
  - 熵 0.005 時訓練不收斂，結果看停在哪個 checkpoint。
  - policy 看不到自己偏離軌跡多少，會一直漂。
- 改用熵 0.001、讓 policy 看到軌跡在哪（`-Pose`）以後，trot 只用 ideal 訓練就在七組馬達上都走 96–99%、偏 5–7 cm；用 mixed 訓練的是 98–99%、偏 3–4 cm。
- 四個步態看了軌跡都更準，換馬達的影響也小很多。
  - 滑行偏離從 16–37 cm 降到 1.5–9.5 cm，crawl 的航向誤差從 8–20° 降到 1–2°。
  - tripod 用 mixed 訓練的在七組馬達上都是 99–100%、0.5–3.0 cm，三個 seed 都一樣，比 ideal 訓練的耐。
- 不同次訓練（seed）之間可以差到 12 個百分點、7 cm，只訓練一次的比較要小心。
- 看軌跡時，給 policy 的位姿可以慢、可以吵：雜訊 10 cm／10°、晚 0.5 s、2 Hz 都不影響。但位置的比例誤差會一比一變成走錯的距離，trot 在航向漂 0.5°/s 時就跟不看軌跡一樣。
- 匯出到 Isaac Sim（`policy_runner`、等指令節點）跑，數字跟 Isaac Lab 差不多：看軌跡的差 0–2 個百分點、1.1 cm 以內。唯一的差在起點：Isaac Sim 要從垮下站起來，第一秒會往前挪幾公分。

## 機器人和致動器

- **跟 Isaac Sim 同一台機器人。** `make_usd.py` 寫的 `usd/six_leg.usda` 只引用 `test04.usd` 的 `/test04`（`sim_isaac/make_scene.py` 的來源場景），把它的 ROS graph 關掉。test04.usd 是 `robot/` 的 URDF（連桿、關節、網格都一樣）經 `test_six_leg/build_test04_usd.py` 匯入：輪子的碰撞是半徑 53 mm 的球（輪子 STL 的凸包有輪轂馬達線材的凸起），articulation 的求解器迭代 32 / 1。URDF 之後手動加上的質量（xacro 裡寫成 `${...}` 的，現在是每肢 DC-DC 的 129 g）由 `make_usd.py` 蓋過 test04 的，`make_scene.py` 也一樣。
- **跟 Isaac Sim 同樣的物理（`robot_config.py`）：** TGS、CCD、stabilization，物理步 200 Hz；整個場景都沒有物理材質，所以摩擦是 PhysX 預設的 0.5（靜、動），取平均。地面照這樣設，訓練時機器人的材質在 0.3–1.0 之間抽，跟地面平均後 0.4–0.75。
- **力的上限：** 扭矩只在致動器裡限：模型包驅動的關節由模型包限，輪子由輪子模型的 `torque_limit`（`actuators.yaml`，2.5 N·m）限，跟 Isaac Sim 的馬達模型節點一樣。PhysX 的關節力上限只管 drive，不會截掉致動器寫進去的扭矩（顯式致動器的 `effort_limit_sim` 是 1e9）。
- `six_leg_lab/robot_config.py`（純 Python）：關節順序、站姿、每個關節的模型包、減速比、名目 kp 和 kd、armature、控制迴路的延遲、輪子模型，都從 `robot/config/actuators.yaml` 和模型包讀，跟 `sim_isaac/make_scene.py --gate` 同一個算法。
- `six_leg_lab/actuators.py`：
  - `PackageActuator`：MIT 指令先延遲 `policy_delay_steps`（第 k 步算的指令從第 k + 4 步作用，跟 `scene_gate.usda` 一樣），再加上模型包自己的延遲；經減速比換到馬達端（q·r、q̇·r、kp/r²、kd/r²、τ/r），算出的扭矩乘回 r。模型包的狀態每個環境、每個關節一份，重置時清零。
  - `WheelActuator`：輪子模型（延遲 0.08 s、加速度 20 rad/s²、kd 1.0、扭矩上限 2.5 N·m），跟馬達模型節點一樣在外面顯式算。
- 延遲可以隨機：`robot_cfg(stance, delay=(min, max))`，每次重置在範圍內抽一個（物理步）。現在用 `actuators.yaml` 的 4，不隨機。
- `check_env.py` 實測（2026-11-24，`six`）：PhysX 裡的 armature 是 0.08192／1.31818／0.00379／0.0025，跟 `scene_gate.usda` 一樣；零動作站 4 s 沒有重置，機身離地 0.425 m（Isaac Sim 站起來是 0.422 m）。

## 結果（2026-11-24，`SixLeg-Velocity-Flat-v0`）

- 訓練：4096 個環境，1500 回合（1.47 億步），RTX 5080。
  - `2026-11-24_17-11-57`：機器人還是從 `robot/` 的 URDF 轉的那一份（輪子碰撞是凸包）。約 21 分鐘，線速度追蹤 0.91（滿分 1）、角速度 0.44（滿分 0.5）。
  - `2026-11-24_20-02-41`：跟 Isaac Sim 同一台機器人。約 65 分鐘（同時在跑 Isaac Sim 的測試），0.90、0.44，沒有因為倒下或機身碰地而結束。
- 匯出：`experiments/six_leg_flat_<run>_1499.onnx`，`policy_runner` 讀得懂（89 → 28，50 Hz，各關節的 kp、kd）。
- sim-to-sim：`eval_commands.py` 對 Isaac Sim（`scene_gate.usda`、`experiment policy`，跟著物理步、延遲 4 步，沒有跳步、1.00 倍速、沒有倒下），同一個指令表：

  | policy | 場景 | 前進 0.5 m/s | 原地轉 0.5 rad/s | 後退 0.3 m/s |
  |---|---|---|---|---|
  | `17-11-57` | Isaac Lab | 0.57 | 0.46 | −0.29 |
  | | Isaac Sim | 0.54 | 0.45 | −0.26 |
  | `20-02-41` | Isaac Lab | 0.39 | 0.45 | −0.28 |
  | | Isaac Sim（三次） | 0.36–0.39 | 0.44–0.45 | −0.28 – −0.29 |

  兩邊的輪子轉速每 5 s 差不到 0.4 rad/s。原本 Isaac Sim 的轉彎只有 0.17–0.32、後退 −0.06 – −0.17：馬達模型節點沒有截輪子的扭矩，PhysX 的力上限又不管寫進去的扭矩，輪子在 Isaac Sim 裡沒有上限（docs/ARCHITECTURE.md 12，2026-11-24）。
- `20-02-41` 前進只到 0.39 m/s：輪子的目標轉速到 30 rad/s，扭矩大多頂在 2.5 N·m，機身蹲到 0.31 m。獎勵和指令範圍還沒調。
