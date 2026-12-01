# ublox_max_m10s（開發中）

u-blox MAX-M10S GPS ×2，上、下各一，朝上那顆做室外粗略定位。兩顆接 Arduino Mega，由 Mega 轉送給 AIPC（`mega_hub`，ARCHITECTURE.md 10）。AIPC 端由 `mega_hub_node.py` 發布 `/gps_up/fix`、`/gps_down/fix`（`sensor_msgs/NavSatFix`，5 Hz），所以不用 `ublox_gps`。

## 接法

模組板（SR1513）只拉出 5 支腳，沒有 I2C，所以走 UART：

| 模組板 | 意思 | GPS（上） | GPS（下） |
|---|---|---|---|
| `V` | 電源（板上有穩壓，5 V 或 3.3 V） | Mega 的 5V | 同左 |
| `G` | 地 | GND | GND |
| `T` | GPS 送出 | RX2（D17），直接接 | RX1（D19），直接接 |
| `R` | GPS 接收 | TX2（D16），經分壓 | TX1（D18），經分壓 |
| `P` | PPS（每秒一個脈衝） | 之後接 D2 | 之後接 D3 |

- **UART**：出廠是 38400 baud、3.3 V 電位。
  - GPS 的 T 直接接 Mega 的 RX。
  - Mega 的 TX 是 5 V，要經 1.5 kΩ / 2.2 kΩ 分壓（約 3.0 V）才接 R。
- **天線**：IPEX 頭壓進模組板背面的小座，陶瓷那面（銀色方塊）朝上、朝天空。
  - 離 USB 3 的線和 hub 遠一點：USB 3 的寬頻雜訊可能干擾 GPS（1575 MHz）。
- 背面圓形的是備用電池，讓重新上電後比較快定位。

## 實測（PN54，2026-12-01）

- **出廠設定**：兩顆都每秒送一批 NMEA（GGA、RMC、GSA、GSV、GLL、VTG）。UBX-MON-VER 都回應 `ROM SPG 5.10`、協定 34.10、GPS;GLO;GAL;BDS;SBAS;QZSS。
- **`mega_hub` 設定後**：兩顆的 NAV-PVT 都是 5 Hz。
- 在室內，沒有定位。

## 要做的

- 到室外確認兩顆都定得到位。
- 精度是公尺等級，沒有方向資訊。
