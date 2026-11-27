# ydlidar_tmini_plus

YDLIDAR T-mini Plus 2D LiDAR ×2（機身上、下各一，有保護棚），朝上那顆做定位建圖和避障。這個 package 放設定（`config/`）和直接跟 LiDAR 通訊的工具（`tools/`）；驅動是 YDLIDAR 官方的 `ydlidar_ros2_driver`，`six_leg_bringup` 為每顆插著的 LiDAR 開一個它的 node。

## 驅動怎麼裝進 image

Jazzy 沒有 apt 套件，`robot_image/Dockerfile` 從原始碼建，版本固定在 commit：

| 原始碼 | commit | 裝到 |
|---|---|---|
| [YDLidar-SDK](https://github.com/YDLIDAR/YDLidar-SDK) | `e008f32` | `/usr/local`（`libydlidar_sdk.a`） |
| [ydlidar_ros2_driver](https://github.com/YDLIDAR/ydlidar_ros2_driver)（humble 分支） | `fea86b6` | 機器人 workspace 的 `src/`，跟其他 package 一起 colcon build |

在 Jazzy 上照原樣就能建，只有沒用到參數的警告。只改了驅動的一行：掃描停著時（`devices` 的 `d`）它每 50 ms 記一次「Failed to get scan data」的 ERROR，改成最多每 5 秒一次（Dockerfile 裡的 `sed`；新的 commit 找不到那一行時建置會失敗）。要換版本，改 Dockerfile 的 `YDLIDAR_SDK_COMMIT`、`YDLIDAR_ROS2_COMMIT`，再 `docker/scripts/robot.sh build`。

## 接線和電源

- LiDAR 的 GH1.25-4P 線接附的 USB 轉接板（CP2102）。轉接板的 Type-C（USB_DATA）接感測器 hub，資料和電都走這條。
- 轉接板另有一個 Micro USB（USB_PWR）可以補電。開機瞬間每顆 0.84–1.0 A，運轉時 0.34–0.48 A，原廠建議每顆 5 V 1 A。桌機上兩顆都只接 USB_DATA，插在同一個 USB 2.0 hub 上，可以正常啟動。裝上機身時，感測器 hub 要有外接電源，或 LiDAR 改由機身的 5 V 供電（ARCHITECTURE.md 10）。
- 裝置名稱：`/dev/six_leg/lidar_up`、`/dev/six_leg/lidar_down`，由 `robot_image/hardware/udev/usb_names.py` 命名。兩塊轉接板的序號已用 `cp210x_serial.py` 改成 `LIDAR-UP`、`LIDAR-DOWN`，用序號認，插哪個孔都行。兩顆 LiDAR 是同一個型號，只差轉接板的序號：裝上機身時，上面那顆要接 `LIDAR-UP` 的轉接板。

## 在 stack 裡

`bringup.launch.py` 在 `hardware:=real` 時，照設備表（`six_leg_devices.py`）開插著的 LiDAR：

| 參數 | 預設值 | 說明 |
|---|---|---|
| `lidar` | `auto` | `auto` 照 `devices`：沒插的不開；`true` 兩顆都要有，否則不啟動；`false` 都不開 |
| `port_lidar_up`、`port_lidar_down` | 空白 | 空白是 `/dev/six_leg/lidar_up`、`/dev/six_leg/lidar_down` |

每顆一個 `six_leg_bringup` 的 `driver_port.py`（node `lidar_port`），由它啟動 `ydlidar_ros2_driver_node`（node `ydlidar`），namespace 是 LiDAR 的名稱。YDLidar-SDK 開序列埠時不上鎖，別的程式也打得開，兩邊會各讀到一部分的資料；`lidar_port` 先用 flock 鎖住序列埠（跟 `hw_transport::SerialPort`、pyserial 的 `exclusive=True` 同一種鎖）才啟動驅動，驅動跑著時一直鎖著：

- `/lidar_up/scan`、`/lidar_down/scan`：`sensor_msgs/LaserScan`，10 Hz，SensorDataQoS（best effort）。frame 是 `lidar_up`、`lidar_down`。
- `/lidar_*/point_cloud`：同一圈的點，`sensor_msgs/PointCloud`。
- 服務 `/lidar_*/stop_scan`、`/lidar_*/start_scan`（`std_srvs/Empty`）：停下或重新開始掃描，馬達也跟著停或轉。`devices` 裡選那顆，按 `d` 或 `a`，就是呼叫這兩個服務。
- 驅動結束後 2 s，`lidar_port` 重新啟動它；`lidar_port` 自己結束的話，launch 2 s 後重開它。
- 拔掉（序列埠不見，或插回來變成新的裝置）：`lidar_port` 停掉驅動，等序列埠回來再鎖住、重新啟動驅動。LiDAR 斷過電，掃描頻率回到預設的 6 Hz，要靠驅動啟動時重新設定，所以不靠驅動自己的 `auto_reconnect`。
- 服務 `/lidar_*/lidar_port/release`、`/lidar_*/lidar_port/take`（`std_srvs/Trigger`）：停掉驅動、放開序列埠；重新鎖住、啟動驅動（別的程式還開著時會失敗，說是誰）。狀態在 `/lidar_*/lidar_port/state`（`running`、`released`、`busy`：別的程式開著，每 2 s 再試、`missing`：序列埠不在，每 2 s 再試）。
- `state_monitor` 在 diagnostics 為每顆發一項（`lidar_up`、`lidar_down`）：掃描頻率、這一圈有幾點有回波、量到的距離範圍。低於 5 Hz 是黃色，1 s 沒有新的一圈是灰色；序列埠放開了是黃色，被別的程式開著或不在是紅色。
- `devices`：選一顆，`a` 開始掃描（放開後是接回來、啟動驅動），`d` 停止掃描（序列埠還鎖著），`r` 停掉驅動、放開序列埠，給 `tmini_ui.py` 用。

只插了 LiDAR、沒有任何一肢也沒有 IMU 時，stack 照樣啟動，只是沒有 controller_manager（它要有 ros2_control 的設備才能跑）。這時有 `robot_state_publisher`（LiDAR 的 frame）、兩個 LiDAR、`state_monitor` 和 rosbridge；`devices` 只列 LiDAR。

座標：`urdf/six_leg.urdf.xacro` 的 `lidar_up_xyz`、`lidar_up_rpy`、`lidar_down_xyz`、`lidar_down_rpy` 是它們相對 `base_link` 的位置和姿態。現在是暫定值：上面那顆在 `base_link` 上方 0.10 m，下面那顆在下方 0.10 m，繞 x 軸翻 180°（朝下）。

## 設定

兩個檔，`lidar_port` 照順序給驅動，後面的蓋過前面的：

- `config/tmini_plus.yaml`：兩顆共用的設定，以驅動附的 `params/Tmini.yaml` 為底，對過使用手冊和規格書。
- `config/lidar_up.yaml`、`config/lidar_down.yaml`：每顆自己的 `frequency` 和 `ignore_array`。`tmini_ui.py` 寫的是這兩行。

設定檔裝在 image 裡，改了要 `docker/scripts/robot.sh build`，再重開 stack。

| 參數 | 值 | 說明 |
|---|---|---|
| `baudrate` | 230400 | 規格書：230400 8N1，3.3 V |
| `lidar_type` | 1 | 三角測距 |
| `sample_rate` | 4 | 每秒 4000 點 |
| `frequency` | 10.0 | 每顆的檔案裡。每秒幾圈，6–12。10 Hz 時一圈約 400 點（0.9°）；6 Hz 時約 670 點（0.54°） |
| `fixed_resolution` | true | 每圈固定點數（430），`LaserScan` 的長度不會變 |
| `reversion`、`inverted` | true、true | 逆時針，照 ROS 的慣例 |
| `range_min`、`range_max` | 0.05、12.0 m | 規格書：0.05–12 m（反射率 80 %），反射率 10 % 時 4 m |
| `ignore_array` | 空白 | 每顆的檔案裡。要遮掉的角度範圍，`"a1,a2,b1,b2"`：ROS 的角度（度，−180–180），這些角度的距離變成 0。保護棚的柱子裝好後用 `tmini_ui.py` 量 |
| `auto_reconnect` | true | 序列埠斷掉時重新連線 |

## 工具

直接跟 LiDAR 通訊，不經過 ROS。在桌機用 conda base 的 python3（有 PyQt6 和 pyserial）；機器人 container 裡是 `ros2 run ydlidar_tmini_plus tmini.py`（視窗要 PyQt6：`apt install python3-pyqt6`），但寫設定檔要從 repo 執行。stack 在跑時，先在 stack 的 shell 打 `devices`，選那顆按 `r`；用完關掉視窗，再按 `a`。

```bash
cd ~/Desktop/screamlab/six_leg_robot/robot_image/hardware/sensors/ydlidar_tmini_plus/tools
python3 tmini.py --port /dev/six_leg/lidar_up          # 只讀：型號、韌體、序號、狀態、頻率、3 秒的掃描
python3 tmini_ui.py --lang zh --port /dev/six_leg/lidar_up
```

`tmini_ui.py`（版面跟 `cmp10a_ui.py` 一樣）：

- 左邊：型號、韌體、硬體版本、序號、狀態；即時的掃描頻率（實測和 LiDAR 回報的）、每圈點數和有回波的點數、最近的回波（距離和角度）、被標成玻璃或陽光的點、傳輸量和校驗錯誤；開始、停止掃描。
- 掃描圖：從上方看的一圈，角度可以用 ROS 的（x 朝上，跟 `/lidar_*/scan` 一樣，逆時針）或 LiDAR 本身的（它的 0° 朝上，順時針；ROS 角度 = 180° − LiDAR 角度）。點的顏色是強度，最近的回波用橘色圈起來；滑鼠移到點上看角度、距離、強度；滾輪縮放；`ignore_array` 的範圍用紅色顯示；可以把最近 20 圈存成 JSON。
- 設定：讀取、設定 LiDAR 的掃描頻率；寫進這顆的設定檔；讀取資訊和狀態、重新啟動 LiDAR。
- 校正：
  - 朝哪個方向：放一個細的東西，比其他東西都靠近 LiDAR，先放機身正前方按「前方」，再放機身左邊按「左邊」。前方算出 urdf 的 `lidar_<名稱>_rpy`（正放 `0 0 yaw`，倒放 `3.14159265 0 yaw`）；左邊檢查轉向，正放應該是 +90°，倒放 −90°，差 180° 表示掃描被鏡像或裝反。比「忽略比這更近的」更近的回波（線、保護棚）不算。
  - 遮住的角度：LiDAR 裝在保護棚裡、旁邊沒有別的東西時按「量測」，大部分圈（預設 80 %）都有比 0.20 m 更近回波的角度，每邊加寬 1° 後就是 `ignore_array`，可以先改再寫進設定檔。

`tmini.py` 的協定照 YDLidar-SDK（Dockerfile 建的那個 commit 的 `src/YDlidarDriver.cpp`）：指令 `A5 <cmd>`，回應 `A5 5A <長度> <類型> <資料>`；掃描封包 `AA 55`、CT（bit 0 是一圈的第一包，其他位元是 0.1 Hz 的頻率）、點數、起訖角度、XOR 校驗，每點強度 1 byte、距離 2 bytes（1/4 mm，低 2 位元是玻璃、陽光的標記）。T-mini 不需要角度修正。

## 實測

桌機，兩顆都只接 USB_DATA，同一個 USB 2.0 hub，經 `docker/scripts/robot.sh`：

- 型號代碼 151（Tmini Plus），韌體 1.2，硬體版本 1，SDK 1.2.20。
- 兩顆都是 10.04 Hz，間隔 0.099–0.100 s；每圈 430 點，室內約 260–300 點有回波。
- 啟動到開始掃描約 0.8–0.9 s。開始掃描後的前幾個封包會有幾個 checksum error 和「Real points 440 > fixed points 430」，之後就沒有。
- `stop_scan` 後 `/lidar_up/scan` 停發；`start_scan` 後恢復 10 Hz。
- 刻意結束驅動（SIGKILL）：`lidar_port` 2 s 後重開，恢復 10 Hz。
- stack 鎖著序列埠時，主機上的 `tmini.py` 打不開（說要先 `devices` 的 `r`）；`release` 後主機打得開、10.04 Hz；主機開著時 `take` 失敗並說原因，關掉後 `take` 恢復 10 Hz。
- 直接通訊（`tmini.py`）：開始掃描後約 0.5 s 收到回應，馬達約 2 s 到 10 Hz（第一圈 3 Hz、0.5 s 時 5.7 Hz）；穩定後每圈 406 點，0 個校驗錯誤。
- 掃描頻率：設成 8.3 Hz 後實測 8.37 Hz；掃描中設定會先停再開。設定值在 LiDAR 重新啟動（`A5 80`）後還在，斷電後回到 6 Hz。stack 的驅動每次啟動都會設成設定檔的值。
- stack 跑著時拔插 USB：驅動逾時，`lidar_port` 發現序列埠不見、停掉驅動；插回後約 2 s 重新啟動驅動，LiDAR 從 6 Hz 設回 10 Hz，兩顆都恢復 10.0 Hz。序列埠不在、回來、又不見的狀態轉換另外用假的序列埠測過（`missing` → `running` → `missing`）。
- `tmini_ui.py` 開著 lidar_up 時啟動 stack：lidar_up 是 `busy`（diagnostics 紅色「another program has the port」），沒有啟動驅動；lidar_down 照常 10 Hz。關掉視窗後 2 s 內 `lidar_port` 鎖住序列埠、啟動驅動，恢復 10 Hz。

## 要做的

- 裝上機身後：量實際位置，填 `lidar_*_xyz`；用 `tmini_ui.py` 的「朝哪個方向」得到 `lidar_*_rpy`，同時確認轉向（ROS 的角度是不是逆時針還沒用實物對過）。
- 保護棚裝好後，用 `tmini_ui.py` 量遮住的角度，寫進 `ignore_array`。
- 機身傾斜時的資料，由功能層依 IMU 處理。
- 翻面後，改用朝上的那一顆（ARCHITECTURE.md 9）。
