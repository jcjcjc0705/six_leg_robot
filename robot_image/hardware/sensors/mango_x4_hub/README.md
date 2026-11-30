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
- **Mega**：TX1（D18）經 1 kΩ、2 kΩ 分壓（5 V → 3.3 V）接 GP44，只往上送；GND 共地；Mega 的 5 V 腳和六顆紅外線由板子的 5 V 電源輸出（15 號，5 V 6 A）供電。燒 Mega 的程式時拔掉這條 5 V，用 Mega 自己的 USB。
- **接主機用 25 號 USB-C**（RP2350 本身的 USB，說明書的「USB 程式上傳接口」）：序列埠的序號是晶片的唯一 ID（PN54 這塊是 `0127F971E5D2B736`），可以用 `usb_names.py` 依序號命名。8 號（UART0）不用。
- **只放沒有 USB 的小感測器。** IMU、ToF、LiDAR、D455 各自走 USB：IMU 要最短的路徑，也不能因為板子當機一起斷；ToF 的資料量板子跟 AIPC 之間裝不下。

## 韌體（`firmware/`）

C 加官方的 pico-sdk，在 container 裡編譯、燒錄，主機只要有 docker：

| 檔案 | 內容 |
|---|---|
| `Dockerfile` | 編譯環境：Ubuntu 24.04 的 Arm 編譯器、pico-sdk 2.1.1（只有 tinyusb）、picotool 2.1.1 |
| `firmware.sh` | `build`（第一次會先建 image，約 2 分鐘）、`flash [名稱]`、`info` |
| `boards/mango_x4_rp2350b.h` | 板子設定：RP2350B（`PICO_RP2350A 0`），flash 宣告 2 MB |
| `src/gps_bridge.c` | 測試：GPS（上）的 GP40、GP41 跟 USB 序列埠雙向轉送，38400 baud |
| `src/gps2_bridge.c` | 測試：GPS（下）的 GP42、GP43 用 PIO UART 跟 USB 雙向轉送 |
| `src/uart_tx.pio`、`src/uart_rx.pio` | PIO 的 UART（pico-examples，BSD-3-Clause） |
| `COLCON_IGNORE` | 不讓機器人 image 的 colcon 去建它 |

```bash
cd ~/Desktop/screamlab/six_leg_robot/robot_image/hardware/sensors/mango_x4_hub/firmware
./firmware.sh build                 # build/<名稱>.uf2
./firmware.sh flash gps_bridge      # 燒進板子並啟動
```

- 燒錄：板子跑著我們的韌體時，picotool 會先讓它重開進 BOOTSEL 再燒，不用按按鈕。分成兩個 container：同一個 picotool 讓板子重開後找不到它（container 裡沒有 udev 通知 libusb 裝置回來了）。板子跑的是別的韌體時，按住 BOOTSEL（26 號）再插 USB，或按住 BOOTSEL 再按 RESET（27 號）。
- 板子要插在跑 `firmware.sh` 的那台電腦上（現在是 PN54）。

## 實測（PN54，2026-11-30）

- 板子拿到時沒有能跑的韌體：插上就是 `RP2350 Boot`（`2e8a:000f`）。燒了測試韌體後是 `2e8a:0009 Raspberry Pi Pico`，`/dev/serial/by-id/usb-Raspberry_Pi_Pico_0127F971E5D2B736-if00`。
- `gps_bridge`、`gps2_bridge`：兩顆 GPS 都每秒送一批 NMEA（38400 baud，約 370–380 bytes/s：GGA、RMC、GSA、GSV 的 GPS／Galileo／北斗／QZSS、GLL、VTG）；送 UBX-MON-VER 兩顆都回應 `ROM SPG 5.10`、協定 34.10、GPS;GLO;GAL;BDS;SBAS;QZSS，所以兩個方向都通。在室內，看得到的衛星 0 顆，沒有定位。
- 燒錄時 picotool 讓板子重開進 BOOTSEL 後，在同一個 container 裡找不到它，改成分兩個 container 之後正常。

## 要做的

- **正式韌體**：
  - 兩顆 GPS：設成 UBX 輸出 NAV-PVT（先 5 Hz），收到就轉送。
  - Mega：收它的紅外線幀（見 `gp2y0a02_ir`），檢查 checksum 後轉送。
  - 每筆資料加上板子的時間戳記（µs）和來源，送到 AIPC：標頭、來源、序號、時間、內容、checksum。
  - 開機時送一筆版本資訊，AIPC 端對不上就拒絕啟動。
  - USB 的產品名稱改成自己的，讓 `usb_names.py` 認得出是這塊板子。
- **AIPC 端的 driver node**（不用 ros2_control：沒有要跟關節同一個週期讀的東西）：
  - 讀板子的 USB 序列埠，用 `robot_image/hardware/udev/usb_names.py` 命名的 `/dev/six_leg/<名稱>`。
  - 把板子的時鐘對到 AIPC 的時鐘（收到時間減板子時間的最小值，跟 `experiment_start` 估時鐘偏差的做法一樣）。
  - GPS：每顆一個 namespace，發 `sensor_msgs/NavSatFix`。
  - 紅外線：每顆一個 `sensor_msgs/Range`（m），超出 20–150 cm 時標無效；換算用 `gp2y0a02_ir` 的校正曲線。
  - 板子或 Mega 超過 0.5 s 沒資料就警告；安全層把沒資料的紅外線當成不可用。
- 天線放到室外，確認兩顆都定得到位。
