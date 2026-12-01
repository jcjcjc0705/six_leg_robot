# six_leg_robot

六肢輪腿機器人。計畫與架構見 [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)；機器人層依 [ros2_control_image](https://github.com/jcjcjc0705/ros2_control_image) 的架構，硬體資料夾來自 [hardware_library](https://github.com/jcjcjc0705/hardware_library)，只放通用的程式；這台機器人的硬體（名稱、設定檔、接法、實測、要做的）見 [docs/HARDWARE.md](docs/HARDWARE.md)。

| 目錄 | 內容 |
|---|---|
| `robot/` | ROS 套件 `six_leg_description`：URDF（暫用 test04）、meshes、config |
| `robot_image/` | 機器人 image：硬體資料夾、硬體對應與 bringup |
| `ros2_ws/src/` | 功能層，執行時 bind mount，不進 image。`six_leg_control`：指令來源（序列播放、ONNX policy） |
| `docker/` | 啟動用的 compose 檔和 script、`robot.env`（目前接線的關節、ROS domain）、dev image |
| `experiments/` | 指令序列和 policy 檔、錄製，`ros2 run six_leg_control experiment` 讀寫這裡 |
| `sim_isaac/` | Isaac Sim 那一邊：`scene.usda`（`make_scene.py` 產生）、範例 |
| `sim_isaaclab/` | Isaac Lab：機器人、馬達模型包的致動器、RL 環境、訓練和匯出 policy（安裝和用法見它的 README） |
| `actuator_model/`、`bench/`、`tests/` | 馬達模型與模擬測試架 |

## 啟動

每個能跑的東西一支 script，放在 `docker/scripts/`。執行後會啟動 container 並把你帶進它的 shell；離開 shell（`exit` 或 Ctrl+D）就停掉。

```bash
docker/scripts/robot.sh      # 實機，只接 docker/robot.env 列的關節（現在是測試台）
docker/scripts/mock.sh       # 整台，不接硬體
docker/scripts/isaac.sh      # 整台，只接 Isaac Sim（先啟動 Isaac，見下）
docker/scripts/both.sh       # 實機和 Isaac Sim 一起，在同一台電腦（見下）
docker/scripts/sim.sh        # 只有 Isaac 那份（/sim），在模擬的 domain：跟實機分開時用（見下）
docker/scripts/dev.sh        # 功能程式的 shell：ros2_ws/src 在 /workspaces/src，用 r 建置；
                             # 實驗也在這裡跑：ros2 run six_leg_control experiment ...（見下）
```

每支 script 的其他用法（以 `robot.sh` 為例）：

```bash
docker/scripts/robot.sh up -d      # 背景啟動，不進 shell
docker/scripts/robot.sh exec       # 在執行中的 container 再開一個 shell
docker/scripts/robot.sh down       # 停止，馬達失能
docker/scripts/robot.sh debug      # 停掉 ros2_control，開一個掛著同樣 /dev 的空 container，給 dm_tui.py 這類工具用
docker/scripts/robot.sh logs -f    # 其他參數直接交給 docker compose
docker/scripts/robot.sh build      # 建 six_leg_robot:local（約 20 s，meshes 不進 image）
```

**避免撞在一起：**
- **container 名稱固定：** `six_leg_robot`、`six_leg_sim`、`six_leg_dev`，同一個東西不會開出第二份。
- **機器人一次只跑一種模式**（robot、mock、isaac、sim、both）。兩份同時跑，兩個 controller_manager 會搶同一組 topic。所以已經有一種在跑時，啟動另一種會被擋下，並告訴你要先執行哪一支的 `down`。
  - 例外：`robot.sh`（或 `mock.sh`）和 `sim.sh` 可以同時跑。它們在不同的 ROS domain（見下），就是兩台電腦的用法搬到一台上。
  - 不是這些 script 開的機器人 container（手動開的、舊的 compose 檔開的）也算另一種模式，會被擋下。不擋的話，compose 會把它當成自己的服務，直接重建掉。
  - 啟動前還會在 ROS domain 上找同一個 namespace 的 controller_manager，所以另一台電腦已經在跑時也會擋下（約多 3 s；`SKIP_ROS_CHECK=1` 可以跳過）。
- **同一種模式再執行一次**（例如另一個終端機）會進入同一個 container，開一個新的 shell。從這個 shell 離開不會停掉 container；最先啟動的那個終端機離開時，container 才會停。
- **實機和模擬各用一個 ROS domain，平常互相看不到：**
  - `ROBOT_DOMAIN_ID`（預設 1）：`robot.sh`、`mock.sh`。
  - `SIM_DOMAIN_ID`（預設 2）：`isaac.sh`、`sim.sh`、`both.sh` 和 Isaac 的場景。
  - 都寫在 `docker/robot.env`，兩台電腦的設定要一樣。實驗室裡有人用同樣的號碼時換掉；改了 `SIM_DOMAIN_ID` 要重新產生場景（`make_scene.py` 預設讀它）。
  - 每個 script 一開始自己設定 `ROS_DOMAIN_ID` 和 `FASTDDS_BUILTIN_TRANSPORTS`（實機那份 `DEFAULT`；會跟 Isaac 溝通的 `isaac.sh`、`sim.sh` 和 dev 是 `UDPv4`），終端機裡留著的不會用到，不一樣時印一行提醒。臨時換 domain 要用 `robot.env` 的名稱，例如 `ROBOT_DOMAIN_ID=41 docker/scripts/mock.sh`。
  - 所以桌機上的程式不會不小心控制到實機。要虛實對照時，用 `experiment pair` 把兩邊接起來（見下）。

其他設定：
- **部分組裝：** `docker/robot.env` 的 `JOINTS` 列出已接線的關節，`robot.sh` 和 `both.sh` 照這個啟動，controller 也只管這些關節。現在列的是測試台（lf 的 J2、J3 和輪子），整台接好後改成 `all`。臨時改可以這樣下：`JOINTS=all docker/scripts/robot.sh`。關節名稱見 `robot_image/six_leg_bringup/launch/bringup.launch.py`。
- **設備的名稱：** 每肢一個 USB2CAN、IMU、兩顆 LiDAR、四顆 ToF 和 Arduino Mega 都用 `robot.sh usb_names` 固定成 `/dev/six_leg/<名稱>`：`can_lf`、`can_lr`、`can_rf`、`can_rr`、`can_arm_l`、`can_arm_r`、`imu`、`lidar_up`、`lidar_down`、`tof_up_left`、`tof_up_right`、`tof_down_left`、`tof_down_right`（ToF 一顆有兩個序列埠，取名時選介面 00）、`arduino_mega`（CH340 沒有序號，用 USB 孔認）。每台要接它們的電腦（桌機的測試台、AIPC）各命名一次（安裝規則時要 sudo）：`python3 `robot.sh usb_names`` 開選單，或 `add /dev/ttyACM0 can_arm_l`。哪個轉接器接哪一肢就記在這裡；轉接器換到別肢，刪掉重新命名。同款的裝置要全部插著再命名。便宜的 CP2102 轉接板序號常常都是 `0001`（IMU、LiDAR 的都是），這時只能用 USB 孔認；用 `python3 robot_image/hardware/udev/cp210x_serial.py`（選單；`usb_names.py` 的選單 9 也是它）給它一個自己的序號（只改序號，要 `pyusb` 和 sudo），就能用序號認、插哪個孔都行。要臨時用別的路徑，`LAUNCH_ARGS` 加 `port_lf:=/dev/ttyACM0`。
- **有哪些設備就開哪些（`DEVICES`）：** `robot.sh` 啟動時印出設備表。`docker/robot.env` 的 `DEVICES` 空白（auto）時，`JOINTS` 裡沒插的那一肢連同它的輪子或夾爪會被拿掉，沒插 IMU、LiDAR、相機、ToF 或 Mega 就不開它，其他照常啟動；`DEVICES=all` 時缺一個就不啟動，並列出缺哪些（整台組好後用這個）。一個設備都沒有時兩種都不啟動。只有 LiDAR、相機、ToF 或 Mega，沒有任何一肢也沒有 IMU 時照樣啟動，只是沒有 controller_manager。
- **插著但起不來的設備**（馬達或夾爪不回應、DM 拒絕使能）：auto 時其他設備照常啟動，只有它和用到它的 controller 不啟動。`state_monitor` 會在紀錄和 Foxglove 的 diagnostics（`hardware <名稱>`，紅色）說哪個沒起來。修好後（例如接上電源）不用重開，在 stack 的 shell 打 `devices`，選它按 `a`。`DEVICES=all` 時整個 stack 停下。不管哪種，controller_manager 本身一結束，整個 stack 就跟著停，不會留下看起來活著、其實不能控制的 container。
- **每個設備的狀態：在 stack 的 shell 裡打 `devices`。** `robot.sh` 進去的那個 shell 就可以，不用另開終端機（`sim.sh` 的 shell 自動看 `/sim`）。它打開 `device_tui`：每個設備一列，有它的序列埠在不在、狀態、用到它的 controller。選一個設備按：
  - `a` 啟動：設備變 active，再啟動它的 controller；同一個轉接器上沒在跑的設備也一起接回來。起不來的設備修好後用這個重試。
  - `d` 停止：只停這一個，先停它的 controller，再把設備變 inactive，序列埠還佔著。
  - `r` 放開序列埠：給 `dm_tui.py`、`oid_tui.py`、`gripper_tui.py`、`cmp10a_ui.py`、`tmini_ui.py` 這些直接跟設備通訊的工具用，用完按 `a` 接回來。相機是停掉它的驅動，給 `realsense-viewer` 或 `rs-*` 工具用；ToF 是停掉驅動、放開序列埠，給 `a010.py`、`a010_ui.py` 用；Mega 一樣，給 `mega_ui.py`、`gps_ui.py`、`ir_ui.py`、`hub.py` 用。一肢的 DM 和它的輪子或夾爪共用一個 USB2CAN（`hw_transport` 讓同一個 port 只開一次，最後一個放開才關），所以 `r` 會一起放開那個轉接器上的所有設備，確認時會列出來。
  - Mega 也是這樣：`arduino_mega` 是板子（序列埠、所有感測器加起來的訊息頻率），下面每個接在它上面的感測器一列，有幾個就幾列，照 `robot_image/six_leg_bringup/config/mega_hub.yaml` 的 `devices`（現在是 `gps_up`、`gps_down`：各自的頻率、有沒有定位；`ir`：六顆一起的讀數頻率）。它們共用一個驅動、一個序列埠：在哪一列按 `r` 都是一起放開（會先問），`a` 一起接回來，`d` 不能只停一個感測器。
  - DM 和夾爪是兩個設備（各自的 plugin、各自的 controller），只是共用轉接器：停掉 DM 只是讓馬達失能，夾爪照常；夾爪起不來也不會拖垮那一肢的 DM。
  - DM 會因此使能或失能時先問；有 DM 在 active 時啟動別的設備也會先問：設備啟動的那段時間 controller_manager 的迴圈會停（IMU 約 15 ms，不回應的夾爪約 110 ms，DM 更久），active 的 DM 超過 1 s 沒回授就會報錯、失能。
  - 在主機上，`docker/scripts/robot.sh devices` 做一樣的事；stack 沒在跑時，它印出這台電腦現在有哪些設備、stack 會用哪些。
- **LiDAR：** 實機的 `/lidar_up/scan`、`/lidar_down/scan`（`sensor_msgs/LaserScan`，10 Hz）由 `ydlidar_ros2_driver` 發布，每顆一個 node，共用的設定在 `ydlidar_tmini_plus` 的 `tmini_plus.yaml`，每顆自己的在 `robot_image/six_leg_bringup/config/lidar_up.yaml`、`lidar_down.yaml`。`lidar:=true` 兩顆都要有，`lidar:=false` 不用，`lidar:=auto`（預設）照 `DEVICES`。`devices` 裡選一顆按 `d`、`a` 停止、重新開始掃描。看掃描、改掃描頻率、量它朝哪個方向和保護棚擋住的角度用 `python3 robot_image/hardware/sensors/ydlidar_tmini_plus/tools/tmini_ui.py --lang zh --config robot_image/six_leg_bringup/config/lidar_up.yaml`（下面那顆用 `lidar_down.yaml`，加 `--flipped`）；stack 在跑時先在 `devices` 選那顆按 `r`，用完按 `a`。
- **相機：** 兩台 RealSense D455 由 Intel 的 `realsense2_camera` 發布：`/camera_front/color/image_raw`、`/camera_front/depth/image_rect_raw`（848×480、30 Hz），還有壓縮的 `.../compressed`；`camera_back` 一樣。哪台是前、哪台是後照序號，記在 `robot_image/six_leg_bringup/config/cameras.yaml`。`camera:=true` 兩台都要有，`camera:=false` 不用，`camera:=auto`（預設）照 `DEVICES`。一定要接 USB 3：接到 USB 2 時設備表會說。
- **ToF：** 四顆 SEN0581 各一個 `a010_node.py`（`robot_image/hardware/sensors/sen0581_tof`）：`/tof_down_left/depth/image_raw`（16UC1，mm）、`.../depth/camera_info`、`/tof_down_left/points`，100×100、每秒 10 幀，camera_info 用模組自己存的鏡頭參數。`tof:=true` 四顆都要有，`tof:=false` 不用，`tof:=auto`（預設）照 `DEVICES`。看深度圖、改設定、平牆檢查用 `python3 robot_image/hardware/sensors/sen0581_tof/tools/a010_ui.py --lang zh`；stack 在跑時先在 `devices` 選那顆按 `r`，用完按 `a`。
- **GPS、紅外線：** 都接在 Arduino Mega，由集線板的 `mega_hub_node.py`（`robot_image/hardware/boards/mega_hub`）和兩個外掛（`ublox_max_m10s/hub_gps.py`、`gp2y0a02_ir/hub_ir.py`；接了什麼在 `robot_image/six_leg_bringup/config/mega_hub.yaml`）發布：`/gps_up/fix`、`/gps_down/fix`（`sensor_msgs/NavSatFix`，5 Hz，沒定位時 status −1）、`/ir_lf/range` … `/ir_arm_r/range`（`sensor_msgs/Range`，100 Hz，超過 1.5 m 是 +inf、20 cm 以內是 −inf），校正用的六路電壓在 `/arduino_mega/ir/voltages`。`mega:=true` 一定要有，`mega:=false` 不用，`mega:=auto`（預設）照 `DEVICES`。看板子用 `python3 robot_image/hardware/boards/mega_hub/tools/mega_ui.py --lang zh`（每個 UART、類比腳收到什麼），GPS 用 `ublox_max_m10s/tools/gps_ui.py --hub --uarts 2,1`（定位、每顆衛星的訊號；也能直接接 USB 轉序列板），紅外線用 `gp2y0a02_ir/tools/ir_ui.py --names lf,lr,rf,rr,arm_l,arm_r --config robot_image/six_leg_bringup/config/mega_hub.yaml`（電壓、每顆接哪個輸入、逐顆校正寫進這台的校正檔；也能接任何會印數字的板子）；三個都開 Mega 的序列埠時，一次開一個。stack 在跑時先在 `devices` 選 `arduino_mega` 按 `r`，用完按 `a`。
- **IMU：** 實機的 `/imu` 由 `cmp10a_imu_hardware` 發布；`imu:=true` 一定要有，`imu:=false` 不用，`imu:=auto`（預設）照 `DEVICES`。看資料、改設定、校正用 `python3 robot_image/hardware/sensors/cmp10a_imu_hardware/tools/cmp10a_ui.py --lang zh`；stack 在跑時先在 stack 的 shell 打 `devices`，選 `imu` 按 `r`，用完按 `a`。
- **停止：** 離開 shell、`down`，或在啟動途中按 Ctrl+C，都會送 SIGINT，並等最多 20 s 讓馬達失能。不要用 `docker kill` 或 `docker rm -f`：它們不經過關閉流程，TIMEOUT 為 0 的 DM 會維持使能。
- **個別除錯：**
  - 整個停掉：`docker/scripts/robot.sh debug`，進去直接用工具；用完 `robot.sh down`，再重新啟動。
  - 只停一肢、其他肢照常運作：`robot.sh exec` 進去後，讓 ros2_control 釋放那一肢的 port：

```bash
ros2 control set_hardware_component_state dm_lf unconfigured
ros2 control set_hardware_component_state wheel_lf unconfigured
ros2 run damiao_hardware dm_tui.py --port /dev/six_leg/can_lf --ids 2,3
ros2 run oid_wheel_hardware oid_tui.py --port /dev/six_leg/can_lf --ids 5
ros2 control set_hardware_component_state dm_lf active
ros2 control set_hardware_component_state wheel_lf active
```

## Isaac Sim

Isaac Sim 5.1 裝在 host（`~/Desktop/isaac_sim_5.1`）。Isaac 由你自己開，程式端只跑 ROS（機器人 image 不含 Isaac，也不碰 Isaac 的啟動和環境）：

1. 用 `isaac-sim.selector.sh` 開 Isaac。ROS Bridge Extension 選 `isaacsim.ros2.bridge`。
2. File > Open → `sim_isaac/scene.usda`（PD 在 PhysX 裡），或 `sim_isaac/scene_gate.usda`（馬達模型在外面、即時，見下）。
3. 跳出 ScriptNode Warning 時按 **Yes**，MitGains 或等指令節點才會執行。每次開 Isaac 都要按一次。
4. 按 Play。
5. 另一個終端機執行 `docker/scripts/isaac.sh`、`both.sh`，或 `sim.sh`（實機在另一台電腦時）。

- **開 `scene.usda`，不要開 test04.usd。**
  - `scene.usda` 以 test04.usd 為 sublayer，只改 ROS 2 graph：topic 都加上 `/isaac/` 前綴（不然 Isaac 發的 `/joint_states` 會跟 `joint_state_broadcaster` 撞名），domain 是模擬的 domain（`SIM_DOMAIN_ID`，預設 2）。
  - test04.usd 本身不動；它改了以後要重新產生：`~/Desktop/isaac_sim_5.1/python.sh sim_isaac/make_scene.py`。
  - USD 裡要有 test_six_leg 的 ROS 2 graph，也就是 `build_test04_usd.py` 和 `setup_mit_drive.py` 建的那個（含 MitGains）。MIT 的 PD 在 PhysX drive 裡算。
- **Isaac 不用設任何環境變數。**
  - domain 已經寫在檔案裡。
  - Isaac 用一般使用者執行、container 是 root，兩邊的 Fast DDS shared memory 互相讀不到。會跟 Isaac 溝通的 container（isaac、both 的 sim、dev）都設成只用 UDP，所以 Isaac 維持預設就好。
  - 不要設 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`（test_six_leg 的腳本有用），它會擋掉 host 和 container 之間的通訊。
- **Play 之後機器人才會有資料。** 按 Stop 再按 Play 會從頭開始，container 不用重開。
- 跟實機一樣，沒有指令時 `mit_controller` 送阻尼，模擬裡的機器人會垮下來；站姿要由功能層送指令維持。實測以 `six_leg_test` 的站姿和增益送指令：機身從垮下的 z −0.40 m 升到 −0.11 m 並維持；輪子速度指令 2 rad/s 量到 2.00。
- `/isaac/odom`：Isaac 發的機身位姿（真值），功能層可以用。它的角速度是世界座標。
- **IMU：** 用 `scene_gate.usda` 時，stack 有跟實機一樣的 IMU topic（`isaac.sh` 是 `/imu`，`sim.sh` 和 `both.sh` 的模擬那份是 `/sim/imu`），100 Hz，由等指令節點的機身狀態算出。即時場景 `scene.usda` 沒有 IMU，`/imu` 的值是 NaN。
- **`scene_gate.usda`：馬達模型在外面。**
  - 每個物理步（200 Hz），等指令節點先發出狀態，等馬達模型節點回覆扭矩之後，物理才走這一步。
  - 馬達模型節點在機器人 container 裡，`hardware:=isaac` 時自動啟動。哪個關節用哪個模型包、皮帶比，寫在 `robot/config/actuators.yaml`。
  - 現在用的是規格書的理想模型（`dm10010-ideal`、`dm4310-ideal`）。
  - 開不開視窗都是 1.00 倍。
  - 模型包、`actuators.yaml` 或 `sim_isaac/step_gate.py` 改了之後，要重新產生場景：`~/Desktop/isaac_sim_5.1/python.sh sim_isaac/make_scene.py --gate`。
- 要換模擬的 domain：改 `docker/robot.env` 的 `SIM_DOMAIN_ID`，再用 `make_scene.py`（加 `--gate` 等）重新產生場景。

### 實機和 Isaac 一起

```bash
# 先在 Isaac 開 sim_isaac/scene.usda、按 Play（見上）
docker/scripts/both.sh              # 實機（robot.env 的關節）加上 Isaac 那份；離開時兩個一起停
docker/scripts/both.sh exec sim     # 進 Isaac 那份的 container
HARDWARE=mock docker/scripts/both.sh    # 用 mock 代替實機，不動到馬達
```

- **robot 照常接實機。** sim 是同一份 bringup 接 Isaac，放在 `/sim` 底下：`/sim/joint_states`、`/sim/mit_controller_<肢>/commands`、`/sim/controller_manager`、`/sim/tf`。
- **回授分開看：** 實機在 `/joint_states`，Isaac 在 `/sim/joint_states`，可以直接比對。查 Isaac 那邊的 controller：`ros2 control list_controllers -c /sim/controller_manager`。
- **兩邊的指令有兩種給法：**
  - **mirror**（`both.sh` 的預設，`MIRROR=true`）：功能程式照常送到 `/mit_controller_<肢>/commands`，sim 把每一筆複製給自己的 controller。任何功能程式都能直接用，例如 `stand.py`。
  - **各放一份指令來源**（`MIRROR=false`）：每份 stack 旁邊跑同一個序列或 policy，一起開始（見下）。指令不用經過複製，兩台電腦時也不經過網路。要比對、調模型時用這個。
- **兩邊不同步狀態。** 兩邊會慢慢分開，例如腳滑了。測試台時，Isaac 裡沒接線的關節沒人控制，會垮下來。
- 細節見 `docs/ARCHITECTURE.md` 5.7。

### 指令來源：每份 stack 各一份，一起開始

在 dev container 裡執行（`docker/scripts/dev.sh` 進去，先用 `r` 建置）。下面的 `experiment` 是 `ros2 run six_leg_control experiment` 的簡寫：

```bash
ros2 run six_leg_control experiment play examples/stance_sway.csv   # 開迴路序列：每份 stack 收到逐筆相同的指令
ros2 run six_leg_control experiment policy walk.onnx                # 閉迴路 policy：每份讀自己的狀態
ros2 run six_leg_control experiment status                          # 列出 domain 上所有來源、檔案的 sha256、時鐘偏差
ros2 run six_leg_control experiment start                           # 1 秒後所有來源一起開始（任一台執行一次）
ros2 run six_leg_control experiment stop                            # 停掉這台的來源（Ctrl-C 也可以）
ros2 run six_leg_control experiment record                          # 每次開始錄一份（另開一個 dev shell，Ctrl-C 停止）
ros2 run six_leg_control experiment compare [--window 3 8]          # 比對最新的錄製：實機 vs Isaac，逐關節
```

- **對象：** 這台電腦上在跑的每一份 stack，實機或 mock（`/`）和 Isaac 那份（`/sim`）。`--only robot` 或 `--only sim` 只跑其中一份。
  - 每份 stack 啟動時在 `/six_leg/stacks` 留一則資訊（`six_leg_bringup` 的 `stack_info`：哪台電腦、namespace、硬體、有沒有 mirror）。`experiment` 在兩個 domain（`robot.env` 的 `ROBOT_DOMAIN_ID`、`SIM_DOMAIN_ID`，dev container 拿得到）各看 2 秒，只取跟自己同一台電腦的。所以桌機不會替 AIPC 上的實機開來源。
- **檔案：** 放在 `experiments/` 底下，格式見 `ros2_ws/src/six_leg_control/README.md`。範例用 `python3 experiments/examples/make_examples.py` 產生：
  - `stance_sway.csv`：整台，只給模擬用。
  - `bench_slow.csv`：測試台用，還沒在實機上跑過。
- **兩邊可以跑不同的檔案**（比較兩個模型或 policy）。`status` 和 `start` 會提醒檔案不同，但不會擋。
- **開始前會檢查，不通過就拒絕開始：**
  - 有別的節點也在送同一個 controller 的指令，例如開著 mirror。
  - 第一筆指令會讓關節跳動，扭矩超過 5 N·m。序列要從目前姿勢附近開始，或讓 kp 從 0 漸增；policy 可以加 `-p stand_time:=2.0`。
- 每份 stack 的來源各在自己的 domain 執行，log 加上 `[robot]`、`[sim]` 前綴印出來。Ctrl-C 讓每個來源各收到一次停止訊號，controller 照常進阻尼。
- 錄製和比對寫出的檔案歸 `experiments/` 的擁有者，不是 container 的 root。
- **錄製：**
  - 存在 `experiments/recordings/<實驗編號>_<電腦>/`。
  - 兩台電腦時，每台各開 `record`。比對前把另一台的錄製複製到這台的 `experiments/recordings/`，`compare` 會自動找同一個實驗編號的錄製一起比。
  - 輸出 csv 和圖（差最多的關節）。

### 兩台電腦：實機在 AIPC、模擬在桌機

機器人自己就能跑：AIPC 上有全部的執行程式和模型，桌機只用來開 Isaac 看模擬的結果、跑訓練。兩台平常不通訊，各在自己的 ROS domain；只有虛實對照時才用 `experiment pair` 接起來。

```bash
# AIPC（PN54，x86，跟桌機用同樣的 image）
docker/scripts/robot.sh up -d
docker/scripts/dev.sh                                  # 進 dev，下面在 dev 裡
ros2 run six_leg_control experiment play <檔案>

# 桌機：Isaac 開 scene_gate.usda、按 Play
docker/scripts/sim.sh up -d
docker/scripts/dev.sh
ros2 run six_leg_control experiment play <檔案>        # 同一個檔案，或要比較的另一個

# 任一台的 dev：把兩個 domain 接起來，開著直到比完（Ctrl-C 斷開）
ros2 run six_leg_control experiment pair
# 任一台，另一個 dev shell
ros2 run six_leg_control experiment start
```

- **`pair` 只轉這幾樣：** 開始時間和來源的廣播（雙向）。其他都不經過網路。
- **每 5 ms 的迴圈（Isaac、等指令節點、馬達和 IMU 模型）都留在桌機。**
- **兩台的 `docker/robot.env` 要一樣：** 同樣的 `JOINTS`、`ROBOT_DOMAIN_ID`、`SIM_DOMAIN_ID`。
- **錄製：** 每台各自 `experiment record`，事後把一台的錄製複製到另一台的 `experiments/recordings/`，再 `compare`。
- **multicast 被擋時**（Wi-Fi、校園網路），`pair` 找不到另一台。把兩台的 IP 都填進 `ROS_STATIC_PEERS`，以 `;` 分隔。
- **同一台電腦上預演：** `robot.sh`（或 `mock.sh`）和 `sim.sh` 可以同時跑，用法完全一樣；`record` 會在兩個 domain 各開一個錄製程序。
- **兩台的時鐘要對齊**（chrony）。`experiment status` 會顯示每個來源的時鐘偏差加網路延遲，超過 5 ms 會提醒。
- **盡量用有線網路**，或專用的 5 GHz 路由器。
- 還沒在兩台電腦上實測過（`docs/ARCHITECTURE.md` 13）。

### 看狀態、手動控制馬達（`joint_tui`）

```bash
docker/scripts/robot.sh                     # 進入機器人 container 的 shell（stack 已經在跑就開新的 shell）
ros2 run six_leg_bringup joint_tui          # 在那個 shell 裡
ros2 run six_leg_bringup joint_tui --once   # 只印一次表格就離開
# Isaac 那份：docker/scripts/sim.sh exec，再 ros2 run six_leg_bringup joint_tui（自動是 /sim）
```

它裝在機器人 image 裡（`six_leg_bringup`），跟 `dm_tui.py` 一樣是機器人層的工具，只跟 controller 溝通。

- 把 `joint_states` 讀到的每顆馬達都列出來，不分種類（DM-J10010、DM-J4310、輪子、夾爪，DM 的種類照 `robot/config/actuators.yaml`）：位置、速度、扭矩、溫度、驅動器溫度、電壓、故障碼；夾爪顯示有沒有到位。
- 經 ros2_control 控制，stack 不用停，USB2CAN 一直由 ros2_control 管，0.5 s 沒指令進阻尼這些保護都還在。模擬那份也能用。
- 一開始只監看、不送指令。第一個控制鍵才接手：有別的程式（實驗的指令來源、mirror）在送時拒絕接手；接手後每秒送 50 次，每則包含整肢的關節（`mit_controller` 只收整肢的指令），沒在控制的 DM 關節給阻尼。
- 按鍵：↑↓ 選關節，`h` 停在原位，←→ 移動目標（輪子：轉速 ±0.5 rad/s；夾爪：張開／閉合一個步距），`[` `]` 步距，`k` `K` kp，`j` `J` kd，`f` 零扭矩，`d` 阻尼（輪子：轉速 0），`o` `c` 夾爪全開、全閉，空白鍵交還控制權，`q` 離開。
- 讀寫暫存器、改 ID、清故障、設零點要直接跟馬達通訊：停掉 stack，用 `robot.sh debug` 裡的 `dm_tui.py`；夾爪是 `gripper_tui.py`。

### 在 Foxglove 看馬達和感測器

stack 啟動時一起開 rosbridge（base image 的 `rosbridge_suite`），Foxglove 用 Rosbridge 連線就看得到所有 topic。

1. Foxglove 的 Open connection → Rosbridge，填 `ws://<那台電腦的 IP>:9090`（同一台用 `ws://localhost:9090`）。
   - 機器人那份（`robot.sh`、`mock.sh`、`isaac.sh`、`both.sh`）是 9090；`sim.sh` 的模擬那份是 9091，兩個可以在同一台同時跑。`both.sh` 只有 9090，`/sim/...` 也看得到。
   - 連別台電腦用 Foxglove 桌面版：網頁版是 https，瀏覽器不讓它連別台電腦的 `ws://`。
2. 匯入版面 `robot_image/six_leg_bringup/foxglove/six_leg.json`（Layouts → Import）：
   - 左邊（一半寬）：上面是兩顆 LiDAR 的掃描（3D 面板，以 `base_link` 為準），下面是兩台相機的彩色影像（壓縮的；原始影像太大，走 Wi-Fi 會塞住）。
   - 中間（四分之一寬）：上面約四成是 IMU 的角速度、加速度、roll/pitch/yaw 曲線；下面是每顆馬達和每個感測器的狀態（`/diagnostics`，由 `state_monitor` 每 0.5 s 整理一次；GPS 有沒有定位、紅外線的距離也在這裡）。故障碼不是 0、溫度到 60 °C 是紅色，50 °C 是黃色，0.5 s 沒更新是灰色。點一項，它的全部數值出現在最下面。
   - 右邊（四分之一寬）：上面是四顆 ToF 的彩色深度（近的紅、遠的藍；上排 `tof_up_left`、`tof_up_right`，下排 `tof_down_left`、`tof_down_right`）。
   - 右下：上面是六顆紅外線的距離（`/ir_<肢>/range`，前面 1.5 m 內沒東西時是 +inf，不畫線）；下面是兩顆 GPS 的地圖（`/gps_up/fix` 紅、`/gps_down/fix` 藍，跟著 `gps_up`）。沒有定位時地圖上沒有點；地圖底圖要開 Foxglove 的那台電腦能上網。
   - 模擬那份的 topic 是 `/sim/diagnostics`、`/sim/imu`，在面板設定裡換。

- 不要在 Foxglove 開相機的原始影像（`.../image_raw`、`.../image_rect_raw`）：每張 1.2 MB、每秒 30 張，rosbridge 轉不過去，會一直報「Unable to serialize message」，還會拖慢 IMU 這些其他的資料。用 `.../compressed`。
- 連線是唯讀的：看得到所有 topic，但不能發佈、不能呼叫服務（只有 Foxglove 需要的 `/rosapi/*`）、不能設參數。要從 Foxglove 送指令，`LAUNCH_ARGS` 加 `foxglove_write:=true`。
- port 在 `docker/robot.env` 的 `FOXGLOVE_PORT`、`SIM_FOXGLOVE_PORT` 改，0 是不開；`foxglove:=false` 連 `state_monitor` 也不開。

### 功能程式

```bash
docker/scripts/dev.sh
r                                   # 在 dev container 裡建置 /workspaces/src
python3 /sim_isaac/stand.py 20      # 模擬的站姿範例（isaac.sh 或 both.sh 時）
```

dev 的 image 是機器人 image 加上 onnxruntime（`docker/dev/Dockerfile`）。重建機器人 image 之後，要再執行一次 `docker/scripts/dev.sh build`。

## 功能層的介面

- 關節指令：`mit_msgs/MitCommand` → `/mit_controller_<肢>/commands`（`lf`、`lr`、`rf`、`rr`、`arm_l`、`arm_r`），0.5 s 沒指令進阻尼
- 輪子：`/wheel_controller/commands`（`Float64MultiArray`，rad/s，順序 lf、lr、rf、rr）
- 夾爪：`/gripper_controller/commands`（`Float64MultiArray`，夾爪馬達的 rad，0.349 全開到 30.788 全閉，順序 arm_l、arm_r；只有實機和 mock 有）
- 狀態：`/joint_states`、`/dynamic_joint_states`（溫度、電壓、錯誤碼；夾爪的 reached、synced）、TF

## 硬體狀態

| 硬體 | 資料夾 | 狀態 |
|---|---|---|
| 達妙 USB2CAN | `hardware/boards/dm_usb2can` | 可用 |
| DM-J10010-2EC、DM-J4310-2EC | `hardware/motors/damiao_hardware` | 可用（4310 未驗證） |
| OID 輪轂馬達 | `hardware/motors/oid_wheel_hardware` | 可用 |
| WHEELTEC MS42DC 夾爪 | `hardware/motors/wheeltec_gripper_hardware` | 可用 |
| Isaac Sim 後端 | `hardware/sim/isaac_sim_hardware` | 可用 |
| Yahboom CMP10A IMU | `hardware/sensors/cmp10a_imu_hardware` | 可用（還沒裝上機身） |
| YDLIDAR T-mini Plus ×2 | `hardware/sensors/ydlidar_tmini_plus` | 可用（還沒裝上機身） |
| RealSense D455 ×2 | `hardware/sensors/realsense_d455` | 可用（還沒裝上機身） |
| SEN0581 ToF ×4 | `hardware/sensors/sen0581_tof` | 可用（四顆，還沒裝上機身） |
| GPS ×2、紅外線 ×6（Arduino Mega 集線） | `hardware/boards/mega_hub`、`hardware/sensors/ublox_max_m10s`、`hardware/sensors/gp2y0a02_ir` | 開發中：新的通用韌體（0.3.0）和外掛只用模擬的板子測過；紅外線還沒校正，GPS 還沒在室外定位 |

感測器的接法（哪些直接接 AIPC、哪些經 hub、哪些經 Arduino Mega）見 `docs/ARCHITECTURE.md` 10。
