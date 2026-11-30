# realsense_d455

RealSense D455 ×2（前、後），地形感知和導航用。資料量大、原廠有 ROS 2 驅動，所以用驅動的 node，不做 ros2_control plugin。這個 package 只放設定（`config/`）；驅動是 Intel 的 `realsense2_camera`，`six_leg_bringup` 為每台插著的相機開一個。

## 驅動怎麼裝進 image

Jazzy 有 apt 套件：`ros-jazzy-realsense2-camera` 4.59.1（含 librealsense 2.59.1）和 `ros-jazzy-image-transport-plugins`（壓縮影像，給 Foxglove 用）。`robot_image/Dockerfile` 在複製程式之前就先裝好它們，這一層很大（含 OpenCV），放前面才會留在快取裡；`package.xml` 也列了它們，給 rosdep。

librealsense 用 libusb 直接開相機，container 是 privileged、掛著 `/dev`，不需要主機裝任何東西（也不用 udev 規則）。

## 接線

- 各接 AIPC 一個 USB 3 孔，不經過 hub（ARCHITECTURE.md 10）。
- 一定要是 USB 3（5000M 以上）。接頭沒插到底，或線只有 USB 2，相機會用 480M 連上：只能用低解析度，而且常常讀不到序號，分不出是哪一台。設備表會說是哪一台、在哪個 USB 孔。
- PN54 實測：兩台接在同一個 USB 控制器的兩個孔（2-1、2-2），都是 5000M。那個控制器是 ASMedia ASM2142/ASM3142（`0000:62:00.0`），不是 AMD 內建的：兩台的驅動同時重新啟動之後，兩台都對 USB 命令逾時（-110），拔插也救不回來，要重置控制器（見下面）。RealSense 接 ASMedia 常常不穩，建議改接 AMD 的 USB 3 孔（PN54 的 `0000:66:00.4`、`0000:68:00.4`，各一個孔），兩台分開。
- 控制器卡住時，只重置它（上面只有相機；IMU、LiDAR、USB2CAN 在另一個控制器），不用重開機：
  ```bash
  echo 0000:62:00.0 | sudo tee /sys/bus/pci/drivers/xhci_hcd/unbind
  sleep 2
  echo 0000:62:00.0 | sudo tee /sys/bus/pci/drivers/xhci_hcd/bind
  ```

## 哪台是前、哪台是後

`config/cameras.yaml` 用序號指定：

| 名稱 | 相機序號（`serial_no`） | USB 序號（`asic_serial`） |
|---|---|---|
| `camera_front` | 135122250534 | 119623060280 |
| `camera_back` | 239622301031 | 308243061875 |

- `serial_no` 是相機的序號（相機底下的標籤、`rs-enumerate-devices`），驅動用它開相機。
- `asic_serial` 是 USB 的序號（`/sys/bus/usb/devices/*/serial`），`six_leg_devices.py` 啟動前用它看相機有沒有插、是不是 USB 3。兩個不一樣，所以都要記。
- 前、後目前是暫定的（還在桌上）。裝上機身後，如果反了，把兩段的值對調。

## 在 stack 裡

`bringup.launch.py` 在 `hardware:=real` 時，照設備表（`six_leg_devices.py`）開插著的相機：

| 參數 | 預設值 | 說明 |
|---|---|---|
| `camera` | `auto` | `auto` 照 `devices`：沒插的不開；`true` 兩台都要有，否則不啟動；`false` 都不開 |

每台一個 `realsense2_camera_node`，node 的名稱就是相機的名稱，由 `six_leg_bringup` 的 `driver_port.py`（node `camera_port`）啟動、看著：

- `/camera_front/color/image_raw`、`/camera_front/depth/image_rect_raw`（`sensor_msgs/Image`），各自的 `camera_info`，還有壓縮的 `.../compressed`（JPEG / PNG）、`.../compressedDepth`。`camera_back` 一樣。
- frame：urdf 的 `camera_front_link`（`base_link` 到它的位置），驅動再從它發布光學座標（`camera_front_color_optical_frame`、`camera_front_depth_optical_frame` 等）。
- 兩台不同時啟動：bringup 讓第二台（camera_back）晚 5 s 啟動（`driver_port.py` 的 `start_delay`，launch 的 `CAMERA_STAGGER`）。PN54 上兩台接同一個 ASMedia 控制器，兩台同時啟動時它卡住過兩次（見「接線」）。
- 驅動結束後 2 s，`driver_port` 重新啟動它。相機不見再回來（拔插、控制器重置）時，驅動自己會重新連線（`reconnect_timeout` 6 s），不用重開 stack。
- 驅動卡在啟動時也會重開：每次啟動驅動，`driver_port` 都訂 `color/camera_info`（`watch`），30 s 內沒收到就停掉驅動、2 s 後重新啟動，並發出警告；收到第一個就取消訂閱，之後不再檢查（跑到一半斷掉時，驅動自己會重新連線）。相機啟動時沒回應的話（「Error starting device: set_xu(...) Connection timed out」），驅動不會結束，只是一直不發布。
- 服務 `/camera_*/camera_port/release`、`/camera_*/camera_port/take`：停掉驅動，讓 `realsense-viewer` 或 `rs-*` 工具開相機；重新啟動驅動。`devices` 裡選那台按 `r`、`a`。librealsense 自己會讓一台相機只給一個程式開，所以這裡不另外上鎖。
- `state_monitor` 在 diagnostics 為每台發一項（`camera_front`、`camera_back`）：depth 和 color 的頻率和大小，算的是 `camera_info`，不訂影像本身（每秒幾十 MB，會吃 CPU）。低於 20 Hz 是黃色，1 s 沒有新的是灰色，驅動放開了是黃色。
- Foxglove 的版面（`six_leg_bringup/foxglove/six_leg.json`）右邊有兩台的彩色影像，用 `.../color/image_raw/compressed`：rosbridge 傳原始影像太大，走 Wi-Fi 會塞住。

只插了相機（和 LiDAR）、沒有任何一肢也沒有 IMU 時，stack 照樣啟動，只是沒有 controller_manager。

## 設定

`config/d455.yaml`（兩台共用；`camera_name`、`serial_no` 由 bringup 給）：

| 參數 | 值 | 說明 |
|---|---|---|
| `depth_module.depth_profile` | 848,480,30 | D455 深度最準的解析度；規格書 0.4–6 m（約 0.5 m 以內量不到，由 SEN0581 補） |
| `rgb_camera.color_profile` | 848,480,30 | 跟深度同大小 |
| `enable_infra1`、`enable_infra2` | false | 紅外線影像不用 |
| `enable_gyro`、`enable_accel` | false | 機器人的 IMU 是 CMP10A |
| `pointcloud.enable` | false | 用深度影像；點雲要 CPU，用到再開 |
| `align_depth.enable` | false | 深度不對齊到彩色 |
| `publish_tf` | true | `<相機>_link` 到光學座標（只發一次，static） |
| `wait_for_device_timeout` | -1 | 一直等相機插上 |

設定檔裝在 image 裡，改了要 `docker/scripts/robot.sh build`，再重開 stack。

## 實測

PN54，兩台都接 USB 3（5000M），韌體 5.16.0.1，經 `docker/scripts/robot.sh`：

- 兩台都照序號找到自己的相機，depth 和 color 都是 848×480、30 Hz（20 秒 571 張，間隔 26–34 ms）。剛啟動的幾秒，彩色在自動曝光調整時會短暫低於 30 Hz。
- 兩台相機加上左手、IMU、兩顆 LiDAR 一起跑，PN54 的平均負載約 0.3，每台相機的驅動約 9% CPU。
- `release` 後驅動停掉，`rs-enumerate-devices` 看得到兩台；`take` 後恢復 30 Hz。
- 接在 USB 2（480M）時：librealsense 找不到那台，sysfs 也讀不到它的序號。
- 控制器重置後兩台重新出現，兩個驅動自己找到相機、恢復 30 Hz，stack 沒有重開。
- 放開、接回一次只做一台時都正常；兩台同時放開再同時接回時，ASMedia 控制器卡住（上面）。重開 stack（兩台同時啟動）時也卡住過一次，之後改成錯開 5 s 啟動。
- 錯開後第一次啟動（剛重置完控制器）：兩台都到 30 Hz，系統紀錄沒有 USB 錯誤；camera_front 第一次設定影像格式時出了一次 I/O 錯誤，驅動 2 s 內自己重新連上。
- 2026-11-30：camera_back 已改接 AMD 的 USB-C（bus 8），camera_front 還在 ASMedia（bus 2）。stack 啟動時 camera_front 不回應控制指令（系統紀錄「uvcvideo 2-1:1.0: Failed to query (SET_CUR) UVC control 1 on unit 3: -110」），驅動 16 s 後放棄啟動（「Error starting device」）但沒有結束，一直沒有影像；camera_back 正常 30 Hz。相機沒有從 USB 斷開。之後 `driver_port` 加了 `watch`：用假的驅動測過（逾時設 4 s）：一直不發布的，每次啟動 4 s 後重開；發布了就在 1 s 內取消訂閱，之後停掉也不會被重開；驅動自己結束的照常 2 s 後重開。

## 校正

出廠時已經校正好（鏡頭焦距和畸變、深度和彩色之間的位置，存在相機裡，驅動讀來用）。深度準不準可以用 Intel 的 on-chip 校正檢查「健康值」：小於 0.25 不用動，大於 0.25 建議重新校正。相機要對著有紋理的平面，0.5–2 m，深度有效點太少時檢查會失敗（「Not enough depth pixels」）。

- 2026-11-28 檢查 camera_front（135122250534）：健康值 0.084，不用校正。camera_back 沒檢查（當時對著的東西太近，深度有效點只有 2%）。
- 檢查方式：在 `devices` 放開那台，用 image 裡的 librealsense 跑 `run_on_chip_calibration`（深度 256×144、90 fps），先備份相機的校正表、檢查完放回去，不呼叫 `write_calibration`。注意：只跑 Intel 的 `rs-on-chip-calib` 範例的話，它不印健康值，而且跑完後相機會先用新的校正（沒存，斷電後才恢復）。
- 整體距離偏移（例如實際 1.00 m 量成 1.02 m）才需要 tare 校正，要對著已知距離的平牆。

## 要做的

- camera_front 改接到 AMD 的 USB 3 孔（camera_back 已經在 AMD 的 USB-C），再試一次兩台同時放開、接回。
- 用真的相機看 `watch`：卡在啟動時重開能不能恢復（還是要拔插或重置控制器），正常啟動時不會被誤重開。
- 裝上機身後：量實際位置，填 urdf 的 `camera_*_xyz`、`camera_*_rpy`（現在是暫定的：前 0.30 m、後 −0.30 m 朝後）；確認 `cameras.yaml` 的前後。
- 看設定、校正（on-chip calibration、tare）用 Intel 的 `realsense-viewer`（image 裡有）：container 要能開視窗（X11），還沒設定。
- 地形感知要用時：點雲或深度轉高程圖、濾波（decimation、spatial、temporal），以及 PN54 的 CPU 負載。
