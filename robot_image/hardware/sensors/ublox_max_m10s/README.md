# ublox_max_m10s（開發中）

u-blox MAX-M10S GPS ×2（上、下各一），朝上那顆做室外粗略定位。接 MANGO X4 板，由板子轉送給 AIPC（`mango_x4_hub`，ARCHITECTURE.md 10）。

## 接法

模組板（SR1513）只拉出 5 支腳，沒有 I2C，所以走 UART：

| 模組板 | 意思 | GPS（上） | GPS（下） |
|---|---|---|---|
| `V` | 電源（板上有穩壓，5 V 或 3.3 V） | 排針的 5 V（或 3.3 V） | 同左 |
| `G` | 地 | GND | GND |
| `T` | GPS 送出 | GP41（硬體 UART1 RX） | GP43（PIO UART RX） |
| `R` | GPS 接收 | GP40（硬體 UART1 TX） | GP42（PIO UART TX） |
| `P` | PPS（每秒一個脈衝） | 之後接 GP22 | 之後接 GP23 |

- UART 是出廠的 38400 baud、3.3 V 電位，可以直接接 RP2350。
- 天線：IPEX 頭壓進模組板背面的小座；陶瓷那面（銀色方塊）朝上、朝天空。離 USB 3 的線和 hub 遠一點：USB 3 的寬頻雜訊可能干擾 GPS（1575 MHz）。
- 背面圓形的是備用電池，讓重新上電後比較快定位。

## 實測（PN54，2026-11-30）

經 `mango_x4_hub` 的測試韌體：兩顆都每秒送一批 NMEA（GGA、RMC、GSA、GSV、GLL、VTG）；UBX-MON-VER 都回應 `ROM SPG 5.10`、協定 34.10、GPS;GLO;GAL;BDS;SBAS;QZSS。在室內沒有定位。

## 要做的

- 設定：UBX 輸出 NAV-PVT，10 Hz 以下；設定值放在這個資料夾，由 `mango_x4_hub` 的韌體在開機時寫進去。
- 發布由 `mango_x4_hub` 的 driver node 做（每顆一個 namespace，`sensor_msgs/NavSatFix`），所以不用 `ublox_gps`。
- 室外確認兩顆都定得到位。
- 精度為公尺等級，沒有方向資訊。
