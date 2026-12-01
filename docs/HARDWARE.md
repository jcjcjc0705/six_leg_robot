# 這台機器人的硬體

`robot_image/hardware/` 是 [hardware_library](https://github.com/jcjcjc0705/hardware_library) 的複本，只放通用的程式和工具，不帶這台機器人的名稱和設定。這台機器人的部分都在外面：名稱和設定檔在下面「放在哪裡」，每個設備的接法、在 stack 裡怎麼跑、實測和要做的在後面各節。各設備本身的協定、參數、工具的用法，見 `robot_image/hardware/` 裡各資料夾的 README。

## 放在哪裡

| 什麼 | 在哪 |
|---|---|
| USB 序列裝置的名稱 `/dev/six_leg/<名稱>` | `docker/scripts/robot.sh usb_names`：跑 `robot_image/hardware/udev/usb_names.py --dir six_leg --records docker/usb_names`。每台電腦一份紀錄 `docker/usb_names/<主機名稱>.json`，規則裝在 `/etc/udev/rules.d/99-six-leg.rules` |
| 每個設備叫什麼、接在哪 | `robot_image/six_leg_bringup/launch/six_leg_devices.py`（`LIMBS`、`LIDARS`、`CAMERAS`、`TOFS`、`MEGA`、`GPS`、`IRS`），bringup 把名稱傳給各驅動 |
| 兩顆 LiDAR 自己的頻率和被擋住的角度 | `robot_image/six_leg_bringup/config/lidar_up.yaml`、`lidar_down.yaml`（接在 `ydlidar_tmini_plus` 的 `tmini_plus.yaml` 後面） |
| 兩台相機的序號 | `robot_image/six_leg_bringup/config/cameras.yaml` |
| 紅外線的校正 | `robot_image/six_leg_bringup/config/mega_hub.yaml` |
| 座標 | `robot_image/six_leg_bringup/urdf/six_leg.urdf.xacro`（`lidar_*`、`camera_*`、`tof_*`、`gps_*`、`ir_*` 的 xyz、rpy，現在都是暫定的） |

- 設定檔裝在 image 裡：改了要 `docker/scripts/robot.sh build`，再重開 stack。
- 工具都獨佔開序列埠：stack 在跑時，先在 stack 的 shell 打 `devices`，選那個設備按 `r` 放開，用完按 `a` 接回。
- 在桌機上，工具用 conda base 的 python3（有 PyQt6 和 pyserial）從 repo 執行；寫設定檔的工具用 `--config` 指到上面的檔案。

## 狀態

| 設備 | 狀態 |
|---|---|
| 達妙 USB2CAN，每肢一個 | 可用，測試台驗證 |
| DM-J10010-2EC（J1–J3）、DM-J4310-2EC（J4） | 可用；J10010 測試台驗證，J4310 未驗證 |
| OID-MINI-CAN 輪轂馬達驅動器（腳的末端） | 可用，測試台驗證 |
| WHEELTEC MS42DC 夾爪（手的末端） | 可用，測試台驗證（左手） |
| CMP10A IMU | 可用，桌機驗證（還沒裝上機身） |
| RealSense D455 ×2 | 可用，PN54 驗證（還沒裝上機身） |
| T-mini Plus ×2 | 可用，桌機驗證（還沒裝上機身） |
| SEN0581 ToF ×4 | 可用，PN54 驗證（還沒裝上機身） |
| Arduino Mega：GPS ×2、紅外線 ×6 | 開發中：韌體、node 好了（PN54）；紅外線還沒校正，GPS 還沒在室外定位 |
| Isaac Sim 後端 | 可用，test04.usd 驗證 |

## DM 馬達和夾爪

- stack 在跑時要看狀態或手動控制，用 `ros2 run six_leg_bringup joint_tui`：它經 ros2_control 送指令，不佔 USB2CAN。`dm_tui.py`、`gripper_tui.py` 直接跟馬達通訊，要先在 `devices` 放開那一肢（`r`：同一個 USB2CAN 上的 DM 和夾爪一起放開）。
- 夾爪的地址是 5（ARCHITECTURE.md 的 CAN ID 表，DM 用 1–4）：`ros2 run wheeltec_gripper_hardware gripper_tui.py --port /dev/six_leg/can_arm_l --id 5`。
- 夾爪的電源最高 25 V，不能接 4310 的 24 V（回生會推高）：由身體的 48→12 V 供電；從 4310 第二個口只接 CAN（ARCHITECTURE.md 5.6）。
- `wheeltec_gripper_hardware/tools/gripper.py` 跟 `motor/gripper/gripper.py` 是同一個檔案；改地址、電流（夾持力）、CAN 鮑率走夾爪的 USB，用 `motor/gripper/ui.py`。

## IMU（CMP10A）

- 一顆，夾在兩片板子中間，是 RL 觀測和狀態估測的輸入。接感測器 hub，用自己的 USB（CP2102），不經過 Arduino Mega，也不經過 CAN（ARCHITECTURE.md 10）。
- `/dev/six_leg/imu`；CP2102 的序號已用 `cp210x_serial.py` 改成 `IMU`，用序號認，插哪個孔都行。
- 模組的 flash 裡是 `cmp10a_imu_hardware` README 的建議設定（2026-11-27）。序號 WT4100212909，韌體 0x4708。
- stack 在跑時：`devices` 選 `imu` 按 `r`，用完按 `a`（等於 `ros2 control set_hardware_component_state imu unconfigured`、`active`）。
- 工具：`python3 robot_image/hardware/sensors/cmp10a_imu_hardware/tools/cmp10a_ui.py --lang zh --port /dev/six_leg/imu`。
- 驅動實測：`ros2 launch six_leg_bringup bringup.launch.py joints:=none`（只有 IMU），`/imu` 99.99 Hz。
- 要做的：
  - 裝上機身後做加速度計水平校正，照裝法設 `imu_axes`（bringup 的參數）。
  - 翻面：左右軸與上下軸變號，由功能層的翻面對應處理（ARCHITECTURE.md 9）。

## LiDAR（T-mini Plus ×2）

- 機身上、下各一，有保護棚；朝上那顆做定位建圖和避障。
- 驅動：`robot_image/Dockerfile` 從原始碼建（`YDLIDAR_SDK_COMMIT`、`YDLIDAR_ROS2_COMMIT`），用 `sed` 把「Failed to get scan data」改成最多每 5 s 記一次（新的 commit 找不到那一行時建置會失敗）。換版本改 Dockerfile，再 `robot.sh build`。
- 電源：桌機上兩顆都只接 USB_DATA。裝上機身時，感測器 hub 要有外接電源，或 LiDAR 改由機身的 5 V 供電（ARCHITECTURE.md 10）。
- 名稱：`/dev/six_leg/lidar_up`、`/dev/six_leg/lidar_down`。轉接板的序號已用 `cp210x_serial.py` 改成 `LIDAR-UP`、`LIDAR-DOWN`，用序號認。兩顆 LiDAR 是同一個型號，只差轉接板：裝上機身時，上面那顆要接 `LIDAR-UP` 的轉接板。
- 在 stack 裡：
  - `bringup.launch.py` 在 `hardware:=real` 時照設備表開插著的 LiDAR。參數 `lidar`：`auto`（照 `devices`，沒插的不開）、`true`（兩顆都要有，否則不啟動）、`false`；`port_lidar_up`、`port_lidar_down`（空白是上面的名稱）。
  - 每顆一個 `driver_port.py`（node `lidar_port`），它先用 flock 鎖住序列埠，再啟動 `ydlidar_ros2_driver_node`（node `ydlidar`），namespace 是 LiDAR 的名稱，設定是 `tmini_plus.yaml` 加上 `config/lidar_<名稱>.yaml`。
  - `/lidar_up/scan`、`/lidar_down/scan`（10 Hz，frame `lidar_up`、`lidar_down`）、`/lidar_*/point_cloud`；`/lidar_*/stop_scan`、`start_scan` 是 `devices` 的 `d`、`a`。
  - 驅動結束後 2 s，`lidar_port` 重新啟動它；`lidar_port` 自己結束的話，launch 2 s 後重開它。拔掉時 `lidar_port` 停掉驅動，等序列埠回來再鎖住、重新啟動（LiDAR 斷過電會回到 6 Hz，驅動啟動時才設回來，所以不靠 `auto_reconnect`）。
  - `/lidar_*/lidar_port/release`、`take`（`std_srvs/Trigger`）：停掉驅動、放開序列埠；重新鎖住、啟動驅動（別的程式還開著時失敗，說是誰）。狀態在 `/lidar_*/lidar_port/state`：`running`、`released`、`busy`（別的程式開著，每 2 s 再試）、`missing`（序列埠不在，每 2 s 再試）。
  - `state_monitor` 的 diagnostics 每顆一項（`lidar_up`、`lidar_down`）：掃描頻率、這一圈有幾點有回波、距離範圍。低於 5 Hz 黃色，1 s 沒有新的一圈灰色；放開了黃色，被別的程式開著或不在紅色。
  - `devices`：`a` 開始掃描（放開後是接回來、啟動驅動），`d` 停止掃描（序列埠還鎖著），`r` 停掉驅動、放開序列埠。
  - 只插了 LiDAR、沒有任何一肢也沒有 IMU 時，stack 照樣啟動，只是沒有 controller_manager：有 `robot_state_publisher`、LiDAR、`state_monitor` 和 rosbridge，`devices` 只列 LiDAR。
- 座標：`lidar_up_xyz`、`lidar_up_rpy`、`lidar_down_xyz`、`lidar_down_rpy`，暫定上面那顆在 `base_link` 上方 0.10 m，下面那顆在下方 0.10 m、繞 x 軸翻 180°（朝下）。
- 工具（桌機，stack 先 `devices` `r`）：

  ```bash
  python3 robot_image/hardware/sensors/ydlidar_tmini_plus/tools/tmini_ui.py --lang zh --port /dev/six_leg/lidar_up \
      --config robot_image/six_leg_bringup/config/lidar_up.yaml
  python3 robot_image/hardware/sensors/ydlidar_tmini_plus/tools/tmini_ui.py --lang zh --port /dev/six_leg/lidar_down \
      --config robot_image/six_leg_bringup/config/lidar_down.yaml --flipped
  ```

- 實測（桌機，經 `robot.sh`）：
  - 刻意結束驅動（SIGKILL）：`lidar_port` 2 s 後重開，恢復 10 Hz。
  - stack 鎖著序列埠時，主機上的 `tmini.py` 打不開；`release` 後主機打得開、10.04 Hz；主機開著時 `take` 失敗並說原因，關掉後 `take` 恢復 10 Hz。
  - stack 跑著時拔插 USB：驅動逾時，`lidar_port` 停掉驅動；插回後約 2 s 重新啟動驅動，LiDAR 從 6 Hz 設回 10 Hz，兩顆都恢復 10.0 Hz。`missing` → `running` → `missing` 另外用假的序列埠測過。
  - `tmini_ui.py` 開著 lidar_up 時啟動 stack：lidar_up 是 `busy`（diagnostics 紅色「another program has the port」），lidar_down 照常 10 Hz。關掉視窗後 2 s 內 `lidar_port` 鎖住序列埠、啟動驅動，恢復 10 Hz。
- 要做的：
  - 裝上機身後量實際位置，填 `lidar_*_xyz`；用 `tmini_ui.py` 的「朝哪個方向」得到 `lidar_*_rpy`，同時確認轉向（ROS 的角度是不是逆時針還沒用實物對過）。
  - 保護棚裝好後，用 `tmini_ui.py` 量遮住的角度，寫進 `lidar_*.yaml` 的 `ignore_array`。
  - 機身傾斜時的資料，由功能層依 IMU 處理。翻面後，改用朝上的那一顆（ARCHITECTURE.md 9）。

## 深度相機（RealSense D455 ×2）

- 前、後各一，地形感知和導航用。`robot_image/Dockerfile` 在複製程式之前先裝好驅動的 apt 套件（這一層很大，放前面才會留在快取裡）。
- 各接 AIPC 一個 USB 3 孔，不經過 hub（ARCHITECTURE.md 10）。設備表會說是哪一台、在哪個 USB 孔、是不是 USB 3。
- 序號（`config/cameras.yaml`；前、後是暫定的，裝上機身後反了就對調兩段的值）：

  | 名稱 | 相機序號（`serial_no`） | USB 序號（`asic_serial`） |
  |---|---|---|
  | `camera_front` | 135122250534 | 119623060280 |
  | `camera_back` | 239622301031 | 308243061875 |

  `six_leg_devices.py` 啟動前用 `asic_serial` 看相機有沒有插、是不是 USB 3；驅動用 `serial_no` 開相機。
- 在 stack 裡：
  - 參數 `camera`：`auto`、`true`（兩台都要有）、`false`。
  - 每台一個 `realsense2_camera_node`，node 的名稱就是相機的名稱，由 `driver_port.py`（node `camera_port`）啟動、看著：`/camera_front/color/image_raw`、`/camera_front/depth/image_rect_raw` 等；frame 是 urdf 的 `camera_front_link`。
  - 兩台不同時啟動：第二台（camera_back）晚 5 s（`driver_port.py` 的 `start_delay`，launch 的 `CAMERA_STAGGER`）。兩台接同一個 ASMedia 控制器、同時啟動時，它卡住過兩次。
  - 驅動結束後 2 s，`driver_port` 重新啟動它。每次啟動驅動，`driver_port` 都訂 `color/camera_info`（`watch`）：30 s 內沒收到就停掉驅動、2 s 後重新啟動，並發出警告；收到第一個就取消訂閱。
  - `/camera_*/camera_port/release`、`take`：`devices` 的 `r`、`a`，給 `realsense-viewer` 或 `rs-*` 工具用。
  - `state_monitor` 的 diagnostics 每台一項（`camera_front`、`camera_back`）：depth 和 color 的頻率和大小（算 `camera_info`）。低於 20 Hz 黃色，1 s 沒有新的灰色，放開了黃色。
  - Foxglove 的版面（`six_leg_bringup/foxglove/six_leg.json`）右邊有兩台的彩色影像，用 `.../color/image_raw/compressed`。
  - 只插了相機（和 LiDAR）、沒有任何一肢也沒有 IMU 時，stack 照樣啟動，只是沒有 controller_manager。
- 0.5 m 以內的盲區由 ToF 補；相機的 IMU 不用（用 CMP10A）。
- 實測（PN54，經 `robot.sh`）：
  - 兩台相機加上左手、IMU、兩顆 LiDAR 一起跑，PN54 的平均負載約 0.3。
  - `release` 後 `rs-enumerate-devices` 看得到兩台；`take` 後恢復 30 Hz。控制器重置後兩個驅動自己找到相機、恢復 30 Hz，stack 沒有重開。
  - 錯開啟動後第一次（剛重置完控制器）：camera_front 第一次設定影像格式時出了一次 I/O 錯誤，驅動 2 s 內自己重新連上。
  - 2026-11-30 的 ASPM 測試用 `camera_port` 的 release、take 反覆重開；第 10 次失敗後 `driver_port` 30 s 後重開驅動，但又逾時，控制器卡住。另一次（15:52，省電開著）`watch` 30 s 後重開了驅動，但相機已經不在 USB 上（`serial number ... is NOT found`），要重置控制器。
  - 2026-11-30：camera_back 改接 AMD 的 USB-C（bus 8），camera_front 還在 ASMedia（bus 2）。stack 啟動時 camera_front 不回應控制指令，驅動 16 s 後放棄啟動但沒有結束；camera_back 正常 30 Hz。之後 `driver_port` 加了 `watch`，用假的驅動測過（逾時設 4 s）。
  - 2026-11-28 檢查 camera_front（135122250534）的 on-chip 健康值 0.084，不用校正。camera_back 沒檢查（當時對著的東西太近，深度有效點只有 2%）。檢查時先在 `devices` 放開那台，用 image 裡的 librealsense。
- 要做的：
  - 兩台都接 AMD：camera_front 在 AMD 的 USB-A（6-1）；camera_back 要用好的線接 USB-C（bus 8）。之後再試一次兩台同時放開、接回。
  - 要繼續用 ASMedia 的話：再試關掉 L1、找韌體更新。
  - 用真的相機看 `watch`：正常啟動時不會被誤重開。
  - 裝上機身後量實際位置，填 `camera_*_xyz`、`camera_*_rpy`（暫定：前 0.30 m、後 −0.30 m 朝後）；確認 `cameras.yaml` 的前後。
  - `realsense-viewer`（image 裡有）：container 要能開視窗（X11），還沒設定。
  - 地形感知要用時：點雲或深度轉高程圖、濾波（decimation、spatial、temporal），以及 PN54 的 CPU 負載。

## PN54 的 USB 孔

`lsusb -t` 的 bus；`readlink -f /sys/bus/usb/devices/usb<N>` 看是哪個控制器。

| 控制器 | bus | 實際的孔 | 相機 |
|---|---|---|---|
| AMD `0000:68:00.4` | 7（USB 2）、8（USB 3） | 一個 USB-C | 可以：camera_back 在這裡穩定 30 Hz |
| AMD `0000:68:00.0` | 5（USB 2）、6（USB 3） | USB-A：兩個 hub 接 5-2、5-3；6-1 是一個 USB 3 孔 | 可以：camera_front 在 6-1，30 Hz |
| ASMedia ASM2142/ASM3142 `0000:62:00.0` | 1（USB 2）、2（USB 3） | 兩個 USB-A | **不要**：見 `realsense_d455` 的 README。卡住時插在上面的 IMU 也認不到 |
| AMD `0000:66:00.4` | 3、4 | USB 2 那邊固定掛著一個 Elan 裝置（`04f3:0ca4`），USB 3 那邊還沒用到 | 還沒試 |

- 另一個 USB-C（Type-C `port1`）2026-11-30 插相機時連 Type-C 都沒偵測到，是線的問題，還沒用好的線再試。
- `robot.sh`（實機，`both.sh` 接實機時也是）啟動 stack 前執行 `python3 robot_image/hardware/udev/asmedia.py power`：關掉 ASMedia 控制器的 PCIe 省電，到下次開機為止（每次開機後第一次啟動會問 sudo 密碼）。卡住時 `python3 robot_image/hardware/udev/asmedia.py reset`。

## ToF（SEN0581 ×4）

- 上下各 2，左右各一，照地板，補深度相機 0.5 m 內的盲區。說明和 AT 指令在 `screamlab/sensor/ToF/SEN0581`。
- 四顆 2 A：感測器 hub 一定要外接電源。USB Type-C 接感測器 hub（ARCHITECTURE.md 10），不經過 Arduino Mega。PN54 上四顆和兩顆 LiDAR 接同一個感測器 hub（Terminus FE2.1，7 孔、Multi-TT、外接電源）。
- 名稱和序號：`tof_up_left`（`202206 A2DE12`）、`tof_up_right`（`202206 72C412`）、`tof_down_left`（`202206 6AE412`）、`tof_down_right`（`202206 4AC812`）。機器人正著時看得到地板的是下面那一對（`tof_down_*`），翻面後換成上面那一對。
  - 鏡頭中心（`AT+COEFF?`）：`tof_down_left` 49.65、51.50，`tof_down_right` 50.97、53.50，上面兩顆 50.53、52.83 和 49.90、51.50。
  - `tof_up_left` 送影像時一直印 `ERROR: Head[00 00] is missmatch`（影像本身沒問題）。
- 在 stack 裡：
  - 參數 `tof`：`auto`、`true`（四顆都要有）、`false`。
  - 每顆一個 `a010_node.py`，node 的名稱就是 ToF 的名稱，由 `driver_port.py`（node `tof_port`）啟動、看著，驅動自己結束的話 2 s 後重開：`/tof_down_left/depth/image_raw` 等；frame 是 `tof_down_left_optical_frame`，掛在 urdf 的 `tof_down_left`（x 沿鏡頭）下面。
  - 驅動自己獨佔開序列埠，`driver_port` 不另外上鎖。`devices`：`r` 停掉驅動、放開序列埠，給 `a010.py`、`a010_ui.py` 用；`a` 接回。
  - `state_monitor` 的 diagnostics 每顆一項：深度的頻率和大小（算 `camera_info`）。低於 8 Hz 黃色，1 s 沒有新的灰色。
  - Foxglove 的版面右上是四顆的彩色深度（`depth/colored`）：上面一排 `tof_up_left`、`tof_up_right`，下面一排 `tof_down_left`、`tof_down_right`，四顆約 1.2 MB/s。
- 設定：`sen0581_tof` 的 `config/a010.yaml`（四顆一樣）。`a010_ui.py` 寫它時要從 repo 執行（`robot_image/hardware/sensors/sen0581_tof/tools/a010_ui.py`），寫入後重建 image。
- 實測（PN54）：
  - 2026-11-28：在 stack 裡兩顆都是每秒 10.1–10.2 幀，diagnostics 綠色。stack 拿著時 `a010.py` 打不開；放開後主機讀得到每秒 10.1 幀；接回後恢復。
  - 2026-11-30：結束時關 ISP 是在 stack 用 `devices` 的 `r` 放開兩顆後測的。
- 要做的：
  - 裝上機身後量實際位置，填 `tof_*_xyz`、`tof_*_rpy`（暫定：左右兩側、朝地板 45°）。
  - 用 `a010_ui.py` 的平牆檢查驗證：像素值是 z 深度還是沿光線的距離、跟捲尺差多少。
  - 四顆同時開時，看會不會互相干擾（ANTIMMI）。
  - 紅外線式，室外強光下要實測（ARCHITECTURE.md 10）。

## Arduino Mega：GPS ×2、紅外線 ×6

```
GPS（上）── T → RX2（D17）；R ← 分壓 ← TX2（D16）──┐
GPS（下）── T → RX1（D19）；R ← 分壓 ← TX1（D18）──┼── Arduino Mega 2560 ── USB（CH340）── 感測器 hub ── AIPC
紅外線 ×6（腳踝）── Vo → A0–A5 ─────────────────────┘
```

- 這台接在它上面的是兩顆 GPS（上：Serial2，下：Serial1）和六顆紅外線（A0–A5），寫在 `six_leg_bringup/config/mega_hub.yaml`：板子本身（`boards/mega_hub`）不認識感測器，GPS 用 `ublox_max_m10s/hub_gps.py`、紅外線用 `gp2y0a02_ir/hub_ir.py` 這兩個外掛。朝上那顆 GPS 做室外粗略定位。
- 紅外線每肢腳踝一顆，給安全層用（偵測腳前方的障礙、落差）：A0 lf、A1 lr、A2 rf、A3 rr、A4 arm_l、A5 arm_r。
- 電源全部從 Mega 的 USB 5 V，合計約 0.3–0.4 A。
- 名稱：`/dev/six_leg/arduino_mega`。CH340 沒有序號，`usb_names.py` 用插的 USB 孔命名（PN54 上是感測器 hub 的 5-2.7），換孔要重新命名。
- 韌體：Mega 插在 PN54，在 PN54 上 `robot_image/hardware/boards/mega_hub/firmware/firmware.sh upload`（先在 `devices` 放開它）。
- 在 stack 裡：
  - `bringup.launch.py` 在 `/dev/six_leg/arduino_mega` 存在時啟動 `mega_hub_node.py`（參數 `mega`：`auto` 照 `DEVICES`、`true`、`false`）。它的 node 叫 `arduino_mega`，由 `driver_port.py`（node `mega_port`）啟動，結束了 2 s 後重開。參數是 `six_leg_bringup/config/mega_hub.yaml`（接了什麼、紅外線的校正），裡面的名稱要跟 `six_leg_devices.py` 的 `GPS`、`IRS` 一樣（`state_monitor`、URDF 用；`tests/test_six_leg_devices.py` 會檢查）。
  - `/gps_up/fix`、`/gps_down/fix`（5 Hz，frame `gps_up`、`gps_down`）；`/ir_lf/range` … `/ir_arm_r/range`（100 Hz，frame `ir_<肢>`）；`/arduino_mega/ir/voltages`。
  - `state_monitor` 的 diagnostics 有 `gps_up`、`gps_down`（頻率、有沒有定位、精度）和 `ir`（頻率、六顆的距離）。沒有定位不算錯：室內，或朝地板的那一顆，本來就收不到。
  - `devices` 跟一肢的 DM 和夾爪共用轉接器一樣：`arduino_mega` 是板子（序列埠、所有感測器加起來的訊息頻率），下面 `mega_hub.yaml` 的每個感測器一列（`gps_up`、`gps_down` 各自的頻率和有沒有定位，`ir` 是六顆一起的讀數頻率，`/arduino_mega/ir/voltages`）。在那裡加減感測器，`devices` 的列跟著變。它們是同一個驅動：在任一列按 `r` 都一起放開（會先問），`a` 一起接回來。
  - Foxglove：「IR distance」圖畫六顆的距離，下面是兩顆 GPS 的地圖。
- 工具（桌機或 PN54，stack 先 `devices` `r`）：

  ```bash
  python3 robot_image/hardware/boards/mega_hub/tools/mega_ui.py --lang zh --port /dev/six_leg/arduino_mega
  python3 robot_image/hardware/sensors/ublox_max_m10s/tools/gps_ui.py --lang zh --hub --uarts 2,1 --port /dev/six_leg/arduino_mega
  python3 robot_image/hardware/sensors/gp2y0a02_ir/tools/ir_ui.py --lang zh --hub --port /dev/six_leg/arduino_mega \
      --names lf,lr,rf,rr,arm_l,arm_r --config robot_image/six_leg_bringup/config/mega_hub.yaml
  python3 robot_image/hardware/boards/mega_hub/tools/hub.py --port /dev/six_leg/arduino_mega --uart 2:38400 --uart 1:38400 --analog 0-5
  ```

- 實測（PN54，2026-12-01）：
  - Mega 的時鐘比 PN54 慢 6518 ppm。
  - 2026-12-02 燒了韌體 0.3.0，`hub.py` 直接讀：Serial1、Serial2 各每秒 500 bytes，A0–A5 每秒 100 筆，CRC 錯誤 0。
  - 只開 Mega 的 stack：`state_monitor` 約 15% CPU；diagnostics、`/tf_static` 的 8 個座標框、`devices` 的列都正常。
  - rf、rr（A2、A3）擺得很近，擋手時兩顆同時升高，還沒確認有沒有對調。
- 要注意：
  - 紅外線的類比線要穿過整條肢體：從腳踝經過 J4（行程 ±180°）、J3、J2、J1 到身體，約 0.5–1 m，旁邊就是 48 V 的馬達電源線（雜訊的對策見 `gp2y0a02_ir` 的 README）。另一個做法：在每肢的腳踝放一顆小 MCU，把讀值送上那一肢的 CAN 匯流排，不用跑類比線，也符合一肢一條線的接法，但要做 6 塊板子和 CAN 協定。先實測 Mega 的雜訊，再決定要不要改。
  - 紅外線 20 cm 以內讀值會反折，不能量腳底離地距離。要量什麼還沒決定（ARCHITECTURE.md 13）。
- 要做的：
  - 重開 stack（新 image），確認兩顆 GPS 5 Hz、紅外線 100 Hz（新的 node 和外掛只用模擬的板子測過）。
  - 只擋 rf 一顆，確認 A2、A3 有沒有對調。
  - 紅外線逐顆校正（`ir_ui.py`，寫進 `six_leg_bringup/config/mega_hub.yaml`）；現在六顆都用規格書的典型曲線。考慮改用 2.56 V 的 ADC 參考（細一倍）。
  - 安全層把沒資料的紅外線當成不可用。
  - 天線放到室外，確認兩顆 GPS 都定得到位。
  - 量好 GPS 和紅外線裝在哪裡，更新 URDF 的座標框。
  - 兩顆 GPS 的 PPS 接 D2、D3，用來對時。
  - 裝上機器人時：分壓和接線不用麵包板，改用焊接或壓端子；每顆紅外線旁邊加 10 µF 的電容。

## Isaac Sim 後端

- Isaac 那邊的 graph：`test_six_leg` 的 `build_test04_usd.py` + `setup_mit_drive.py` 建的（test04.usd）。有等指令節點的場景是 `sim_isaac/scene_gate.usda`。
- 馬達模型節點的 `config` 是 `robot/config/actuators.yaml`，`models` 是 `actuator_model/models`（container 裡掛在 `/models`）；`policy_delay_steps` 的實測值是 4（20 ms：從量到狀態到指令生效）。
- 跟著物理步跑的 policy：`six_leg_control` 的 `policy_runner` 用 `clock:=steps`（`steps.py`）。`policy_runner` 把 IMU 的 NaN 當成沒有 IMU。
- bringup 在 `hardware:=isaac` 時一起啟動馬達模型節點和 IMU 模型節點。onnxruntime 從 pip 裝在機器人 image（`robot_image/Dockerfile`）。
- 執行：Isaac 那邊用 `sim_isaac/run_isaac.sh` 啟動（開 USD、把 graph 的 topic 加上前綴、設 domain、按 Play）；機器人那邊 `HARDWARE=isaac docker compose up -d robot`。兩邊在同一台電腦、同一個 ROS domain。
