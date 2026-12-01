# hardware

機器人 image 的硬體資料夾。每個資料夾是一個 ROS 2 package，母版在 [hardware_library](https://github.com/jcjcjc0705/hardware_library)；複製來源的版本記在 `VERSION`。只有 `README.md` 的資料夾是尚未實作的佔位，colcon 與 rosdep 會略過。

| 資料夾 | 裝置 | 狀態 |
|---|---|---|
| `boards/dm_usb2can` | 達妙 USB2CAN，每肢一個 | 可用，測試台驗證 |
| `motors/damiao_hardware` | DM-J10010-2EC（J1–J3）、DM-J4310-2EC（J4） | 可用；J10010 測試台驗證，J4310 未驗證 |
| `motors/oid_wheel_hardware` | OID-MINI-CAN 輪轂馬達驅動器（腳的末端） | 可用，測試台驗證 |
| `motors/wheeltec_gripper_hardware` | WHEELTEC MS42DC 夾爪（手的末端） | 可用，測試台驗證（左手） |
| `sensors/cmp10a_imu_hardware` | Yahboom CMP10A IMU（USB 序列埠）；`tools/cmp10a_ui.py` 讀寫設定、校正 | 可用，桌機驗證（只有 IMU，還沒裝上機身） |
| `sensors/realsense_d455` | RealSense D455 ×2：`realsense2_camera` 的設定（apt 套件）、哪台是前後（序號） | 可用，PN54 驗證（兩台，還沒裝上機身） |
| `sensors/ydlidar_tmini_plus` | YDLIDAR T-mini Plus ×2：`ydlidar_ros2_driver` 的設定（驅動在 Dockerfile 從原始碼建）；`tools/tmini_ui.py` 看掃描、改頻率、校正方向和遮住的角度 | 可用，桌機驗證（兩顆，還沒裝上機身） |
| `sensors/ublox_max_m10s` | u-blox MAX-M10S GPS ×2，經 Arduino Mega（UART）；`mega_hub` 發布 NavSatFix；`tools/gps_ui.py` 看定位和每顆衛星的訊號（直接接或經集線板） | 開發中：兩顆 5 Hz（PN54，還沒在室外定位） |
| `sensors/sen0581_tof` | DFRobot SEN0581 3D ToF ×4：`a010.py`（協定、檢查工具）、`a010_ui.py`（看深度圖、改設定、平牆檢查）、`a010_node.py`（驅動） | 可用，PN54 驗證（四顆，還沒裝上機身） |
| `sensors/gp2y0a02_ir` | GP2Y0A02YK0F 紅外線測距 ×6，經 Arduino Mega；`mega_hub` 發布 Range；`tools/ir_ui.py` 看電壓、認出每顆接哪個輸入、逐顆校正（經集線板或任何會印數字的板子） | 開發中：6 顆都有讀值（PN54）；還沒校正 |
| `sensors/mega_hub` | Arduino Mega 2560：GPS ×2 和紅外線 ×6 的集線板；`firmware/` 是 Mega 的程式，`firmware.sh` 在 container 裡編譯、燒錄；`tools/hub.py` 解析封包、檢查；`tools/mega_ui.py` 看板子的狀態；`mega_hub_node.py` 發布 NavSatFix、Range | 開發中：韌體、node 好了（PN54）；紅外線還沒校正 |
| `sim/isaac_sim_hardware` | Isaac Sim 後端（`hardware:=isaac`） | 可用，test04.usd 驗證 |
| `udev` | 感測器序列埠的固定名稱 `/dev/six_leg/<名稱>`（`usb_names.py`）；CP210x 轉接板序號重複時換序號（`cp210x_serial.py`）；ASMedia USB 控制器的 PCIe 省電、卡住時重置（`asmedia.py`，`robot.sh` 啟動時關省電）。主機用的工具，不是 ROS 套件，也不在母版裡；每台電腦一份紀錄 `<主機名稱>.json` | 可用，桌機測過 |

更新自母版：複製整個資料夾覆蓋，並更新 `VERSION`。
