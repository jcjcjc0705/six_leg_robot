# sen0581_tof

DFRobot SEN0581 3D ToF ×4（上下各 2，左右各一，照地板），補深度相機 0.5 m 內的盲區。就是 Sipeed MaixSense-A010（說明和 AT 指令在 `screamlab/sensor/ToF/SEN0581`）。這個 package 放：
- `tools/a010.py`：直接跟模組通訊的函式庫和檢查工具；
- `scripts/a010_node.py`：ROS 2 驅動；
- `config/a010.yaml`：設定。

`six_leg_bringup` 為每顆插著的 ToF 開一個驅動。

## 規格（Sipeed 規格書）

| 項目 | 值 |
|---|---|
| 解析度 | 最高 100×100，每點 8 bit |
| 視角 | 70°（水平）× 60°（垂直） |
| 量程 | 0.2–2.5 m |
| 準確度 | ≤ 1 % 或 ≤ 1 cm |
| 幀率 | 最高 20 fps（但 USB 只傳得動約 10 fps，見下面） |
| 電源 | 5 V，最大 0.5 A：四顆 2 A，感測器 hub 一定要外接電源 |
| 光源 | 940 nm 紅外線 |

## 接線和名稱

- USB Type-C 接感測器 hub，資料和電都走這條（ARCHITECTURE.md 10），不經過 MANGO X4 板。
- **一顆有兩個序列埠**：模組的 USB 晶片（Sipeed 的 BL702）模擬成 FTDI 的雙通道晶片 FT2232（`0403:6010`，產品名 SIPEED Meta Sense Lite），所以 Linux 會開兩個 `ttyUSB`。只有第一個（介面 00）接到 ToF，AT 指令和影像都走這裡；第二個沒有接東西，寫入會卡住。
- **名稱**：每顆的序號不一樣（`202206 4AC812`、`202206 6AE412`，中間有空格），用 `robot_image/hardware/udev/usb_names.py` 依序號命名，插哪個孔都行。命名時要選介面 00 的那一個（`scan` 會標 `if 00`），規則會多比對介面編號（`ENV{ID_USB_INTERFACE_NUM}=="00"`），名稱只指到有資料的那一個。
- 四個名稱：`tof_up_left`、`tof_up_right`、`tof_down_left`、`tof_down_right`。機器人正著時看得到地板的是下面那一對（`tof_down_*`），翻面後換成上面那一對。
- PN54 目前命名了兩顆：`tof_down_left`（`202206 6AE412`）、`tof_down_right`（`202206 4AC812`）。

## 通訊協定

指令都是 `AT...\r`。查詢 `AT+X?` 回 `+X=<值>\r\nOK\r\n`，設定 `AT+X=<值>` 回 `OK`：

| 指令 | 值 |
|---|---|
| `ISP` | 0 停止、1 開始測距 |
| `BINN` | 1：100×100，2：50×50，4：25×25 |
| `DISP` | 位元：1 小螢幕、2 USB、4 UART。出廠是 1，**USB 不輸出影像** |
| `UNIT` | 0：自動量化，距離 =（值 ÷ 5.1）² mm，近處比較細；1–10：值 × UNIT mm |
| `FPS` | 1–19 |
| `ANTIMMI` | 防多機干擾。實測它跟著 FPS 變：FPS 15 時是 15，設成 10 後變成 10 |
| `BAUD` | 4 pin UART 的速率，USB 不受影響 |

影像（DISP 含 USB 時）：`00 FF`、長度（u16 LE，16 個資訊位元組加像素）、16 個資訊位元組、像素（每點 1 byte，一列一列）、checksum（前面所有位元組加總的低 8 位元）、`DD`。資訊位元組依序是：
- 指令、輸出模式；
- 感測器溫度、驅動溫度（原始值）；
- 曝光（4 bytes）、錯誤碼、保留；
- 列數、行數；
- 幀編號（12 bit）、ISP 版本、保留。

像素值 0 和 255 沒有距離。

## 在 stack 裡

`bringup.launch.py` 在 `hardware:=real` 時，照設備表（`six_leg_devices.py`）開插著的 ToF：

| 參數 | 預設值 | 說明 |
|---|---|---|
| `tof` | `auto` | `auto` 照 `devices`：沒插的不開；`true` 四顆都要有，否則不啟動；`false` 都不開 |

每顆一個 `a010_node.py`，node 的名稱就是 ToF 的名稱，由 `six_leg_bringup` 的 `driver_port.py`（node `tof_port`）啟動、看著：

- `/tof_down_left/depth/image_raw`：`sensor_msgs/Image`，16UC1，單位 mm，0 是沒有距離。
- `/tof_down_left/depth/camera_info`：焦距用規格書的視角算（fx 71.4、fy 86.6、中心 49.5），沒有畸變，**還沒校正**。
- `/tof_down_left/points`：`sensor_msgs/PointCloud2`（x y z，m），只有有距離的點；有人訂閱時才算。
- `/tof_down_left/depth/colored`：`sensor_msgs/Image` rgb8，給人看的彩色深度：近的紅、遠的藍（`color_range` 0.2–2.5 m，turbo 色表），沒有距離的是黑色；有人訂閱時才算。16 位元、單位 mm 的深度影像在 Foxglove 會是全黑的：它把 0–65535 對到黑到白，1 m 只有 1000。
- frame 是 `tof_down_left_optical_frame`（z 朝前、x 朝右、y 朝下），掛在 urdf 的 `tof_down_left`（x 沿鏡頭）下面。像素值當成沿 z 的深度，不是沿光線的距離（還沒對著平牆驗證）。
- 驅動啟動時設 `ISP 1`、`BINN`、`UNIT`、`FPS`，打開 USB 輸出（DISP 的小螢幕位元維持原樣）；結束時關掉 USB 輸出。這些設定斷電前都會留著。
- 序列埠不見或 3 秒沒有幀時，關掉序列埠，每 2 秒重試；驅動自己結束的話，`driver_port` 2 秒後重開它。
- 驅動自己用獨佔的方式開序列埠（pyserial 的 `exclusive=True`，flock），所以 `driver_port` 不另外上鎖；stack 開著時 `a010.py` 打不開。
- `devices`：選一顆，`r` 停掉驅動、放開序列埠，給 `a010.py` 用；`a` 接回。
- `state_monitor` 在 diagnostics 為每顆發一項：深度的頻率和大小（算的是 `camera_info`）。低於 8 Hz 是黃色，1 s 沒有新的是灰色。
- Foxglove 的版面右上是 `tof_down_left`、`tof_down_right` 的彩色深度（`depth/colored`，一張約 30 kB，直接傳）。

## 設定

`config/a010.yaml`（每顆一樣；`port`、`frame_id` 由 bringup 給）：

| 參數 | 值 | 說明 |
|---|---|---|
| `binn` | 1 | 100×100 |
| `fps` | 10 | USB 每秒只傳得動約 100 kB，100×100 剛好 10 幀；設更高會掉幀 |
| `unit` | 0 | 自動量化，近處比較細 |
| `point_cloud` | true | 發布 `~/points`（有人訂閱時才算） |
| `color_range` | 0.2, 2.5 | `~/depth/colored` 從紅（近）到藍（遠）的距離，m |

設定檔裝在 image 裡，改了要 `docker/scripts/robot.sh build`，再重開 stack。

## 工具

```bash
cd ~/Desktop/screamlab/six_leg_robot/robot_image/hardware/sensors/sen0581_tof/tools
python3 a010.py --port /dev/six_leg/tof_down_left --seconds 3
```

讀出全部設定，暫時打開 USB 輸出收幾秒的影像，再把 DISP 改回原本的值。印出：
- 幀率、掉了幾幀（看幀編號）、checksum 錯誤；
- 有距離的點佔幾成、中央的距離；
- 溫度。

stack 開著時，先在 `devices` 選那顆按 `r`。

## 實測（PN54，2026-11-28）

- USB 一秒只傳得動約 100–104 kB，跟開序列埠的速度設多少無關（115200 和 2000000 一樣）。100×100 時：
  - FPS 15：每秒只收到約 10 幀，三分之一掉了；
  - FPS 10：每秒 10.04 幀，0 掉幀，0 checksum 錯誤。
- 剛開序列埠的一瞬間送的指令會被丟掉：工具開埠後等 0.2 s，指令沒回應再送一次。
- 在 stack 裡兩顆都是每秒 10.1–10.2 幀，diagnostics 綠色，點雲每幀約 5300 點（桌上的場景）。
- 放開、接回：stack 拿著時 `a010.py` 打不開；放開後主機讀得到每秒 10.1 幀；接回後恢復。

## 要做的

- 另外兩顆（`tof_up_left`、`tof_up_right`）插上、命名。四顆都要接時，感測器 hub 的孔不夠，也需要外接電源（四顆 2 A）。
- 裝上機身後：量實際位置，填 urdf 的 `tof_*_xyz`、`tof_*_rpy`（現在是暫定的：左右兩側、朝地板 45°）。
- 對著平牆驗證：像素值是 z 深度還是沿光線的距離、焦距準不準（camera_info 現在是用視角算的）。
- 四顆同時開時，看會不會互相干擾（ANTIMMI）。
- 紅外線式，室外強光下要實測（ARCHITECTURE.md 10）。
