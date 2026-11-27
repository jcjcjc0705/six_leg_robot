# ros2_ws/src：功能層

功能程式放在這裡，執行時 bind mount 到機器人 container 的 `/workspaces/src`，用 `r` 建置，不進機器人 image。對硬體的存取只透過 topic 與 action：

- 關節指令：`mit_msgs/MitCommand` → `/mit_controller_<肢>/commands`（每肢一個 controller，來自 ros2_control_image）
- 輪子：`/wheel_controller/commands`（`std_msgs/Float64MultiArray`，rad/s，順序見 bringup launch 的 `WHEELS`）
- 夾爪：`/gripper_controller/commands`（`std_msgs/Float64MultiArray`，夾爪馬達的 rad，0.349 全開到 30.788 全閉，順序見 `GRIPPERS`；只有實機和 mock 有）
- 狀態：`/joint_states`、`/dynamic_joint_states`（溫度、電壓、錯誤碼等）、TF

依 `docs/ARCHITECTURE.md` 11 預計的套件：`six_leg_control`（測試動作、policy 節點）、`six_leg_orientation`（翻面對應）、`six_leg_safety`（行為層安全）、`six_leg_estimation`、`six_leg_perception`、`six_leg_navigation`、`six_leg_behavior`。尚未建立。
