# lockstep_tests

模型在外面時的實測腳本（`docs/ARCHITECTURE.md` 6.1、12），各檔開頭有步驟。

- **等指令節點**（要即時時的做法；正式版是 `sim_isaac/step_gate.py` 和 `scene_gate.usda`，這裡是當初的測試版）：`step_gate/`，外面先跑 `policy_node.py` 和 `models_node.py`，再用 `isaac-sim.sh --exec step_gate/gate_bench.py` 開 Isaac（`gate_bench.py` 開頭有步驟）。物理 200 Hz、frame 40 Hz 以下 1.00 倍。
- **2 倍 graph tick**（不在場景裡放程式時）：Isaac 開 `sim_isaac/scene_tick2x.usda`、按 Play，在 dev container 裡直接執行 `tick2x_check.py`。
- **sim_control 推進：** Isaac 開 `sim_isaac/scene_lockstep.usda`、啟用 `isaacsim.ros2.sim_control`、不按 Play；dev container 裡要先裝 `ros-jazzy-simulation-interfaces`，再執行 `bench.py`、`stance.py`。

| 檔案 | 內容 |
|---|---|
| `step_gate/` | 等指令節點的測試版（`gate_bench.py`）、外面的模型代用品（`models_node.py`：NSSM、機構、輪子；`policy_node.py`：RL policy）、NSSM 權重轉檔（`convert_weights.py`）、2026-11-19 的結果 |
| `tick2x_check.py` | 2 倍 graph tick：每個新的物理狀態都在外面算站姿 PD 送回去，在懸空的 `base_arm_l` 加隨機擾動，量多出的延遲、速度、站姿 |
| `bench.py` | `step_simulation`（2、10 個 frame）和 `simulate_steps`（1 個 frame）每次呼叫的時間；再跑一個 lockstep 迴圈：drive 的 kp、kd 設 0，PD 在外面算、以 effort 送進去 |
| `stance.py` | 用 lockstep、PD 在外面算，維持 `stand.py` 的站姿；印出機身高度和最後 0.5 s 各關節的最大轉速（站穩時接近 0） |
