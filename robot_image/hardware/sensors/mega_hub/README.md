# mega_hub（開發中）

Arduino Mega 2560 相容板當感測器的集線板。它把本來沒有 USB 的小感測器集中起來（兩顆 GPS 走 UART，六顆紅外線走類比），用 Mega 自己的時鐘標時間，整理成一個封包串，經 Mega 的 USB 送給 AIPC（ARCHITECTURE.md 10）。

## 接法

```
GPS MAX-M10S（上）── T → RX2（D17）；R ← 分壓 ← TX2（D16）──┐
GPS MAX-M10S（下）── T → RX1（D19）；R ← 分壓 ← TX1（D18）──┼── Arduino Mega 2560 ── USB（CH340）── 感測器 hub ── AIPC
紅外線 GP2Y0A02 ×6 ── Vo → A0–A5 ───────────────────────────┘
```

- **GPS 的 T** 直接接 Mega 的 RX。GPS 是 3.3 V，ATmega2560 只要 3.0 V 以上就判成高電位。
- **GPS 的 R** 經分壓接 Mega 的 TX，兩顆各一組：TX → 1.5 kΩ → GPS 的 R，R → 2.2 kΩ → GND，約 3.0 V。
  - Mega 的 TX 是 5 V。直接接也通，但 GPS 晶片的腳最高約 3.6 V，超過時保護二極體會導通。
- **紅外線**：A0 lf、A1 lr、A2 rf、A3 rr、A4 arm_l、A5 arm_r。接頭見 `gp2y0a02_ir`。
- **電源全部從 Mega 的 USB 5 V。**
  - GPS 的 V、紅外線的 Vcc 接 Mega 的 5V，GND 共地。
  - 5V 是電源排針上 3.3V 和 GND 中間那支。相容板最上面沒標字的孔是 NC，下一個標「5V」的是 IOREF。
  - 合計約 0.3–0.4 A：紅外線每顆平均 33 mA、最大 50 mA；GPS 各約 20 mA；Mega 約 50 mA。Mega 的 USB 有 500 mA 的自恢復保險絲，沒有餘裕再加東西。
- **其他腳位**：Serial3（D14、D15）空著。兩顆 GPS 的 PPS 之後接 D2、D3（外部中斷）。
- **名稱**：`/dev/six_leg/arduino_mega`。CH340（`1a86:7523`）沒有序號，所以 `usb_names.py` 用插的 USB 孔命名（PN54 上是感測器 hub 的 5-2.7），換孔要重新命名。`tools/hub.py` 先找這個名稱。
- **打開序列埠，Mega 會重開**：CH340 的 DTR 接到 RESET。約 2 s 後才有資料，第一包是版本。
- **只放沒有 USB 的小感測器。** IMU、ToF、LiDAR、D455 各自走 USB：
  - IMU 要最短的路徑，也不能因為 Mega 當機一起斷。
  - ToF 的資料量，Mega 跟 AIPC 之間裝不下。

## 韌體（`firmware/`）

在 container 裡編譯、燒錄（`Dockerfile`：arduino-cli 1.1.1、arduino:avr 1.8.6），主機只要有 docker：

| 檔案 | 內容 |
|---|---|
| `Dockerfile` | 編譯環境 |
| `firmware.sh` | `build`（第一次會先建 image）、`upload [埠]` |
| `mega_hub/mega_hub.ino` | 正式韌體：兩顆 GPS 和六顆紅外線進來，封包經 USB 送給 AIPC |

```bash
cd ~/Desktop/screamlab/six_leg_robot/robot_image/hardware/sensors/mega_hub/firmware
./firmware.sh build                 # build/mega_hub.ino.hex
./firmware.sh upload                # 燒進插在這台電腦的 Mega；也可以直接給埠：upload /dev/ttyUSB11
```

- Mega 要插在跑 `firmware.sh` 的那台電腦上（現在是 PN54）。直接用它的 USB 燒，不用拔任何線。
- `upload` 會在 `/dev/serial/by-id` 找 Mega。相容板的 CH340 是 `usb-1a86_USB_Serial-if00-port0`。

### 做法

- **GPS 的設定**：開機 1 s 後，以及任一顆超過 3 s 沒送 NAV-PVT 時，送 UBX-CFG-VALSET 到它的 RAM。
  - 設定內容：UART 只輸出 UBX、每次解算送 NAV-PVT、200 ms 解算一次（5 Hz）。
  - 只寫 RAM。GPS 斷電後會回到出廠設定，Mega 會再設一次。
  - Mega 重開時 TX 腳沒有輸出，分壓會把 GPS 的 R 拉到 0 V。GPS 收到 100 個以上的錯誤，會暫時關掉接收（送 `$GNTXT,...,More than 100 frame errors, UART1 RX disabled`），幾秒內恢復。所以沒收到 NAV-PVT 就每 3 s 重設一次。
- **GPS 的資料**：checksum 對的 UBX 幀整個轉送，不只 NAV-PVT。
- **時間**：Mega 開機後的 µs（`micros()`，4 µs 一格，延伸成 64 bit）。
  - GPS 的 byte 在主迴圈讀出時記時間，再減去緩衝區裡排在它後面的 byte 數 × 260 µs（38400 baud 一個 byte）。一幀的時間是它第一個 byte 進來的時間。
  - 紅外線的時間是最新一次讀取的時間。
- **紅外線**：每 5 ms 讀一次 A0–A5，每路取最近 3 次的中位數，去掉感測器換值時不穩的那一次。每 10 ms 送一包，換成 mV 再送（以 Mega 的 5 V 當參考）；換算成距離在 AIPC。
- **USB**：500000 baud。送給 GPS 的指令先放進各自的佇列，每圈只寫 UART 輸出緩衝放得下的量，不會卡住主迴圈。GPS 的輸入緩衝是 64 bytes，可以撐約 16 ms。

### 封包格式（sensor hub 協定，版本 2）

這套協定不是 Mega 專用的：換一塊集線板，只要它的韌體講同一套協定，AIPC 的 node 和 GPS、紅外線、板子的工具都不用改。所以每塊板子自己的事（ADC 的解析度、參考電壓）都留在韌體裡，送出來的紅外線已經是 mV。版本 1 送的是 Mega 的原始 10-bit ADC 值，node 和工具只收版本 2。

Mega → AIPC：

```
AA 55 | type u8 | source u8 | seq u16 | t_us u64 | len u16 | payload | crc u16
```

- 全部 little-endian。
- `seq` 每包加 1，AIPC 看得出有沒有掉包。
- `t_us`：資料第一個 byte 進 Mega 的時間。
- `crc`：CRC-16/CCITT（poly 0x1021、init 0xFFFF），算 type 到 payload。

| type | source | payload |
|---|---|---|
| 1 版本 | 255 板子 | 協定版本 u8，加文字，例如 `mega_hub 0.2.0 <編譯時間>`；開機時和收到 0x81 時送 |
| 2 狀態 | 255 板子 | 每秒一次，內容見下面 |
| 16 GPS | 0 上、1 下 | 一整個 UBX 幀（`B5 62` 到 checksum） |
| 32 紅外線 | 2 | 序號 u8，加 6 個 u16 電壓（mV，A0–A5） |

狀態封包的內容：
- 開頭：協定版本 u8、開機時間 ms u32。
- 每個來源（GPS 上、GPS 下、紅外線）各 6 個 u32：
  1. 讀到的 bytes
  2. 好幀
  3. 壞幀
  4. 輸入緩衝滿了的次數（有 byte 掉了）
  5. 0（Mega 量不到 UART 錯誤）
  6. 距上一個好幀的 ms（GPS 算 NAV-PVT；`0xFFFFFFFF` 是還沒有）
- 紅外線的「好幀」是送出的包數。
- 最後是指令的好、壞數。

AIPC → Mega：`AA 55 | cmd u8 | target u8 | len u16 | payload | crc u16`（crc 算 cmd 到 payload，len 最多 256）。

- `0x80` 轉送給 GPS（target 0、1）：payload 原封不動寫到那顆 GPS 的 UART，例如 UBX 的查詢或設定。
- `0x81` 要版本。

### 工具（`tools/`）

| 檔案 | 內容 |
|---|---|
| `hub.py` | 協定的解析（`Reader`、`command`、`nav_pvt`、`status`、`ir`），node 用的 `ir_range`、`ClockOffset`、`navsat`，以及 `Link`（背景讀序列埠，`mega_ui.py` 用；GPS、紅外線的工具經集線板時也用它）。也能直接跑來看板子 |
| `mega_ui.py` | 板子的視窗（PyQt6）：韌體版本、已開機多久、傳輸量和 CRC 錯誤、各來源（GPS 上、GPS 下、紅外線）這邊收到的頻率和板子自己的計數、它的時鐘跟這台電腦差多少；問版本、重開板子 |

GPS 和紅外線有自己的視窗（`ublox_max_m10s/tools/gps_ui.py`、`gp2y0a02_ir/tools/ir_ui.py`），不靠這個資料夾也能用：GPS 可以直接接 USB 轉序列板，紅外線可以接任何會印數字的板子。經集線板時，它們才用這裡的 `hub.py`。三個都開集線板的序列埠時，一次只能開一個。

要 pyserial（UI 還要 PyQt6）；Mega 插在 PN54，就在 PN54 上跑：

```bash
python3 tools/mega_ui.py --lang zh     # Mega 板
```

```bash
python3 tools/hub.py                # 10 s：各來源每秒幾筆、壞包、GPS 的定位
python3 tools/hub.py --monver       # 透過 Mega 問兩顆 GPS 的版本（收到第一包後 3 s 才問）
python3 tools/hub.py --ir           # 即時看六路紅外線的電壓，Ctrl-C 結束
```

`hub.py` 和三個 UI 都獨佔打開序列埠。stack 在跑時，要先在 `devices` 選 `arduino_mega`（或它的 GPS、紅外線任一列）按 `r` 放開，用完按 `a`。連線會讓 Mega 重開，約 2 s 後才有資料。

## ROS 2（`scripts/mega_hub_node.py`）

`six_leg_bringup` 的 bringup 在 `/dev/six_leg/arduino_mega` 存在時啟動它（`mega:=auto`，照 `DEVICES`）。它的 node 叫 `arduino_mega`，由 `driver_port.py`（node `mega_port`）啟動，結束了 2 s 後重開。

| topic | 型別 | 內容 |
|---|---|---|
| `/gps_up/fix`、`/gps_down/fix` | `sensor_msgs/NavSatFix` | 5 Hz，frame `gps_up`、`gps_down`。緯度、經度、WGS84 橢球高，共變異數取接收機回報的水平、垂直精度的平方。沒有 2D／3D 定位時 status −1，數值是 NaN |
| `/ir_lf/range` … `/ir_arm_r/range` | `sensor_msgs/Range`（INFRARED） | 100 Hz，frame `ir_<肢>`（A0–A5 依序是 lf、lr、rf、rr、arm_l、arm_r）。距離 d = `ir_scale` × V^−`ir_exponent`；超過 1.5 m 是 +inf（前面沒東西），20 cm 以內是 −inf（REP 117） |
| `/arduino_mega/ir_voltages` | `std_msgs/Float32MultiArray` | 六路電壓（V，A0–A5），100 Hz，校正用 |

- **時間**：stamp 是 Mega 的時間換到 AIPC 的時鐘上（`hub.ClockOffset`）。
  - Mega 相容板用陶瓷振盪器，時鐘比 PN54 慢 0.65%，每秒差 6.5 ms，所以偏差不是固定值。
  - 把 Mega 的時間每 0.5 s 分一格，每格取 USB 延遲最小的那一包（先扣掉已經估到的漂移），對最近 30 s 的這些點擬合一條直線，同時得到偏差和漂移。
  - Mega 的時間倒退超過 1 s，就當成重開，從頭估。
- **啟動**：打開序列埠會讓 Mega 重開，約 2 s 後先收到版本。協定版本不是 2 就不讀。
- **斷線**：序列埠不見，或超過 1 s 沒有封包，就關掉，每 2 s 重試一次。
- **警告**：Mega 每秒回報的計數（壞幀、輸入緩衝滿）有增加時，會記一行警告。
- **換算參數**（`config/mega_hub.yaml`）：還沒逐顆校正，先用規格書的典型曲線（20 cm 2.5 V、150 cm 約 0.45 V）。實測一顆時，20 cm 2.4 V、50 cm 1.3 V，用這條曲線換算出來是 22 cm、44 cm。
- **診斷**：`state_monitor` 的 diagnostics 有 `gps_up`、`gps_down`（頻率、有沒有定位、精度）和 `ir`（頻率、六顆的距離）。沒有定位不算錯：室內，或朝地板的那一顆，本來就收不到。
- **`devices`**：分成四列，跟一肢的 DM 和夾爪共用轉接器一樣。`arduino_mega` 是板子（序列埠、所有感測器加起來的訊息頻率），`gps_up`、`gps_down` 各自的頻率和有沒有定位，`ir` 是六顆一起的讀數頻率（`/arduino_mega/ir_voltages`）。四列是同一個驅動：在任一列按 `r` 都一起放開（會先問），`a` 一起接回來。
- **Foxglove**：「IR distance」圖畫六顆的距離。
- **座標框**：GPS 和紅外線的座標框在 `six_leg_bringup/urdf/six_leg.urdf.xacro`（`gps_<up|down>_xyz`、`ir_<肢>_xyz`），位置都是暫定的，裝上去量好再改。

## 實測（PN54，2026-12-01）

- **接線**：
  - 兩顆 GPS 都每秒送 12 筆 NMEA，checksum 錯誤 0。
  - 只從自己那條 TX 查詢時，各自回應 UBX-MON-VER（`ROM SPG 5.10`、協定 34.10）。
  - 兩組分壓都有接到 GND（TX 腳開上拉電阻讀到 0）。
- **正式韌體**：
  - 12 s 收到 1229 包，CRC 錯誤、壞幀、緩衝滿都是 0。
  - 兩顆 GPS 的 NAV-PVT 各 5.0 筆/s，紅外線 100 包/s。
  - `--monver` 兩顆都回應。
- **GPS 重開**：用 UBX-CFG-RST 把 GPS（下）硬體重開，它回到出廠的 NMEA。3 s 內韌體重新設好，NAV-PVT 恢復 5 筆/s。
- **紅外線**：6 顆依序在前面約 20 cm 擋手，都升到 2.1–3.6 V，移開後回到 0–0.4 V。rf、rr（A2、A3）擺得很近，同時升高，還沒確認有沒有對調。
- **ROS 2 node**（用這次的程式另外建的測試 image，只開 Mega，ROS domain 57）：
  - NavSatFix 兩顆都是 5.0 Hz，Range 六顆和 `ir_voltages` 都約 99.4 Hz。
  - 從 stamp 到收到：紅外線 0.3–3.4 ms（中位數 2.5）；GPS 27.5–31.4 ms，因為一幀 100 bytes 在 38400 baud 要傳 26 ms，stamp 是第一個 byte 的時間。
  - Mega 的時鐘比 PN54 慢 6518 ppm。
  - CPU：node 約 10%，`state_monitor` 約 15%。
  - diagnostics、`/tf_static` 的 8 個座標框、`devices` 的列都正常。
- 在室內，沒有定位。

## 要做的

- 紅外線逐顆校正：每顆量幾個距離，擬合 `ir_scale`、`ir_exponent`，寫進 `config/mega_hub.yaml`。
- 安全層把沒資料的紅外線當成不可用。
- 量好 GPS 和紅外線裝在哪裡，更新 URDF 的座標框。
- 只擋 rf 一顆，確認 A2、A3 有沒有對調。
- 天線放到室外，確認兩顆都定得到位。
- 兩顆 GPS 的 PPS 接 D2、D3，用來對時。
- 裝上機器人時：分壓和接線不用麵包板，改用焊接或壓端子；每顆紅外線旁邊加 10 µF 的電容。
