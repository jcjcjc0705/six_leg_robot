# realsense_d455（未實作）

RealSense D455 ×2（前、後），地形感知與導航用；資料量大、原廠有 ROS 2 driver，所以用 driver node，不做 plugin。各接 AIPC 一個 10 Gbps 的 USB 3 孔，不經過 hub（ARCHITECTURE.md 10）。

要做的：
- package 只放設定與 launch：`exec_depend` `realsense2_camera`（Jazzy 有 apt 套件 `ros-jazzy-realsense2-camera`），兩台相機各一個 namespace（`camera_front`、`camera_back`），依序號指定。
- 由 six_leg_bringup 的 launch 一起啟動。
- 約 0.5 m 內量不到，由 SEN0581 補。
