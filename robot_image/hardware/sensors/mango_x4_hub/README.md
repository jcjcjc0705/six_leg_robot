# mango_x4_hub（開發中）

MANGO X4-RP2350B 板（說明書在 `screamlab/board/MangoW-ROS2.pdf`）當感測器的集線板：把本來沒有 USB 的小感測器集中起來，用板子自己的時鐘標時間，整理成一個封包串，經 USB 送給 AIPC（ARCHITECTURE.md 10）。

## 接法

```
GPS MAX-M10S（上）── UART：GP40 TX、GP41 RX（硬體 UART1）───┐
GPS MAX-M10S（下）── UART：GP42 TX、GP43 RX（PIO）──────────┤
Arduino Mega TX1 ── 分壓 ── GP44 RX（PIO）──────────────────┼── MANGO X4 板 ── USB（25 號）── 感測器 hub ── AIPC
（紅外線 ×6，類比）                                          │
                                                             └── 電源：身體的 48→12 V（板子 6–14 V 輸入）
```

- **板子是 RP2350B**（48 支 GPIO）。感測器都接在 GPIO 排針（說明書的 17 號），GP40–GP44 五支剛好用完；兩顆 GPS 的 PPS 之後接 GP22、GP23（14 號的單腳端子）。
- **GPS 走 UART**：GPS 模組板（SR1513）只拉出 `V G T R P`（電源、地、TX、RX、PPS），沒有 I2C。GPS 的 `T` 接板子的 RX、`R` 接板子的 TX；`V` 接 5 V 或 3.3 V（模組板上有穩壓）。
- **RP2350 只有兩組硬體 UART**：GPS（上）用 UART1（GP40、GP41 是它的另一組腳）；GPS（下）和 Mega 用 PIO 做的軟體 UART。PIO 一次只能用 32 支 GPIO，GP42–44 超過 31，韌體把 PIO 的範圍移到 GP16–47（`pio_claim_free_sm_and_add_program_for_gpio_range`）。
- **不用的接口**：
  - 序列舵機接口（4、5 號，UART1 的 GP8、GP9）：三支腳是 DATA、VIN、GND，**VIN 是輸入電源的 6–14 V**，DATA 是單線半雙工，不能接 Mega。
  - UART0（GP28、GP29，18 號）：跟板上 8 號 USB-C 的 USB 轉串列晶片共用線，接感測器會兩邊同時驅動。
  - PH2.0 的兩個 I2C 座（6、7 號）是同一條 I2C1。
- **Mega**：TX1（D18）經 1 kΩ、2 kΩ 分壓（5 V → 3.3 V）接 GP44，只往上送；GND 共地；Mega 的 5 V 腳和六顆紅外線由板子的 5 V 電源輸出（15 號，5 V 6 A）供電。燒 Mega 的程式時拔掉這條 5 V，用 Mega 自己的 USB；兩個 5 V 不能同時接（`gp2y0a02_ir`）。
- **接主機用 25 號 USB-C**（RP2350 本身的 USB，說明書的「USB 程式上傳接口」）：正式韌體是 `2e8a:0009 screamlab six_leg sensor hub`，序號是晶片的唯一 ID，PN54 這塊是 `/dev/serial/by-id/usb-screamlab_six_leg_sensor_hub_0127F971E5D2B736-if00`。8 號（UART0）不用。
- **只放沒有 USB 的小感測器。** IMU、ToF、LiDAR、D455 各自走 USB：IMU 要最短的路徑，也不能因為板子當機一起斷；ToF 的資料量板子跟 AIPC 之間裝不下。

## 韌體（`firmware/`）

C 加官方的 pico-sdk，在 container 裡編譯、燒錄，主機只要有 docker：

| 檔案 | 內容 |
|---|---|
| `Dockerfile` | 編譯環境：Ubuntu 24.04 的 Arm 編譯器、pico-sdk 2.1.1（只有 tinyusb）、picotool 2.1.1 |
| `firmware.sh` | `build`（第一次會先建 image，約 2 分鐘）、`flash [名稱]`（預設 `hub`）、`info` |
| `boards/mango_x4_rp2350b.h` | 板子設定：RP2350B（`PICO_RP2350A 0`），flash 宣告 2 MB |
| `src/hub.c` | 正式韌體：兩顆 GPS 和 Mega 進來，封包經 USB 序列埠送給 AIPC |
| `src/ubx.c`、`src/ubx.h` | UBX 的解析（檢查 checksum）、組幀、GPS 的設定 |
| `src/ring.h` | 中斷寫、主迴圈讀的 ring，每個 byte 帶進來的時間 |
| `src/gps_bridge.c` | 測試：GPS（上）的 GP40、GP41 跟 USB 序列埠雙向轉送，38400 baud |
| `src/gps2_bridge.c` | 測試：GPS（下）的 GP42、GP43 用 PIO UART 跟 USB 雙向轉送 |
| `src/uart_tx.pio`、`src/uart_rx.pio` | PIO 的 UART（pico-examples，BSD-3-Clause） |
| `COLCON_IGNORE` | 不讓機器人 image 的 colcon 去建它 |

```bash
cd ~/Desktop/screamlab/six_leg_robot/robot_image/hardware/sensors/mango_x4_hub/firmware
./firmware.sh build                 # 全部的 build/<名稱>.uf2
./firmware.sh flash                 # 燒正式韌體並啟動；測試韌體：flash gps_bridge
```

- 燒錄：板子跑著我們的韌體時，picotool 會先讓它重開進 BOOTSEL 再燒，不用按按鈕。分成兩個 container：同一個 picotool 讓板子重開後找不到它（container 裡沒有 udev 通知 libusb 裝置回來了）。板子跑的是別的韌體時，按住 BOOTSEL（26 號）再插 USB，或按住 BOOTSEL 再按 RESET（27 號）。
- 板子要插在跑 `firmware.sh` 的那台電腦上（現在是 PN54）。

### 正式韌體的做法

- 每個 byte 在中斷裡連同進來的時間（`time_us_64()`）放進各來源的 ring（1024 個），USB 慢的時候也不會掉；主迴圈拆出完整的幀再送。一幀的時間是它第一個 byte 進來的時間。
- **GPS**：開機 0.5 s 後，以及任一顆超過 3 s 沒送 NAV-PVT 時（拔掉、重開），送 UBX-CFG-VALSET 到它的 RAM：UART 只輸出 UBX、每次解算送 NAV-PVT、200 ms 解算一次（5 Hz）。只寫 RAM，GPS 斷電後回到出廠設定，板子會再設一次。checksum 對的 UBX 幀整個轉送，不只 NAV-PVT。
- **Mega**：收它的 17 byte 幀（`gp2y0a02_ir`），Fletcher 校驗對、6 個值都在 0–1023 才轉送。
- USB 寫出最多等 10 ms（`PICO_STDIO_USB_STDOUT_TIMEOUT_US`），AIPC 不讀時主迴圈不會卡住。

### 封包格式

板子 → AIPC：

```
AA 55 | type u8 | source u8 | seq u16 | t_us u64 | len u16 | payload | crc u16
```

- 全部 little-endian。`seq` 每包加 1，AIPC 看得出有沒有掉包。`t_us`：資料第一個 byte 進板子的時間（開機後的 µs）。`crc`：CRC-16/CCITT（poly 0x1021、init 0xFFFF），算 type 到 payload。

| type | source | payload |
|---|---|---|
| 1 版本 | 255 板子 | 協定版本 u8，加文字 `mango_x4_hub <版本> <編譯時間>`；USB 接上時和收到 0x81 時送 |
| 2 狀態 | 255 板子 | 每秒一次：協定版本 u8、開機時間 ms u32；每個來源（GPS 上、GPS 下、Mega）6 個 u32：收到的 bytes、好幀、壞幀、ring 滿了掉的 bytes、UART 錯誤、距上一個好幀的 ms（GPS 算 NAV-PVT；`0xFFFFFFFF` 是還沒有）；最後是指令的好、壞數 |
| 16 GPS | 0 上、1 下 | 一整個 UBX 幀（`B5 62` 到 checksum） |
| 32 紅外線 | 2 Mega | Mega 的序號 u8，加 6 個 u16 原始 ADC（0–1023，A0–A5） |

AIPC → 板子：`AA 55 | cmd u8 | target u8 | len u16 | payload | crc u16`（crc 算 cmd 到 payload，len 最多 256）。

- `0x80` 轉送給 GPS（target 0、1）：payload 原封不動寫到那顆 GPS 的 UART，例如 UBX 的查詢或設定。
- `0x81` 要版本。

### 檢查工具（`tools/hub.py`）

AIPC 端 driver 要用的解析（`Reader`、`command`、`nav_pvt`、`status`、`ir`），也能直接跑來看板子（要 pyserial；板子插在 PN54，在 PN54 上跑）：

```bash
python3 tools/hub.py                # 10 s：各來源每秒幾筆、壞包、GPS 的定位
python3 tools/hub.py --monver       # 透過板子問兩顆 GPS 的版本
python3 tools/hub.py --ir           # 即時看六路紅外線的電壓，Ctrl-C 結束
```

## 實測（PN54）

- 板子拿到時沒有能跑的韌體：插上就是 `RP2350 Boot`（`2e8a:000f`）。
- `gps_bridge`、`gps2_bridge`（2026-11-30）：兩顆 GPS 都每秒送一批 NMEA（38400 baud，約 370–380 bytes/s：GGA、RMC、GSA、GSV 的 GPS／Galileo／北斗／QZSS、GLL、VTG）；送 UBX-MON-VER 兩顆都回應 `ROM SPG 5.10`、協定 34.10、GPS;GLO;GAL;BDS;SBAS;QZSS，所以兩個方向都通。
- `hub`（2026-12-01）：兩顆 GPS 的 NAV-PVT 各 5.0 筆/s，Mega 的紅外線 99–100 筆/s；CRC 錯誤、壞幀、掉的 byte、UART 錯誤都是 0。`--monver` 經板子轉送，兩顆都回應。
- 在室內，看得到的衛星 0 顆，沒有定位。
- USB 的產品名稱 SDK 只留 19 個字，所以是 `six_leg sensor hub`。

## 要做的

- 用 `robot_image/hardware/udev/usb_names.py` 依序號把板子命名成 `/dev/six_leg/sensor_hub`（`tools/hub.py` 先找這個名稱）。
- **AIPC 端的 driver node**（不用 ros2_control：沒有要跟關節同一個週期讀的東西）：
  - 讀 `/dev/six_leg/sensor_hub`，解析用 `tools/hub.py`。
  - 啟動時要版本，協定版本對不上就拒絕啟動。
  - 把板子的時鐘對到 AIPC 的時鐘（收到時間減板子時間的最小值，跟 `experiment_start` 估時鐘偏差的做法一樣）。
  - GPS：每顆一個 namespace，發 `sensor_msgs/NavSatFix`。
  - 紅外線：每顆一個 `sensor_msgs/Range`（m），超出 20–150 cm 時標無效；換算用 `gp2y0a02_ir` 的校正曲線。
  - 板子或 Mega 超過 0.5 s 沒資料就警告；安全層把沒資料的紅外線當成不可用。
- 天線放到室外，確認兩顆都定得到位。
- 兩顆 GPS 的 PPS 接 GP22、GP23，用來對時。
