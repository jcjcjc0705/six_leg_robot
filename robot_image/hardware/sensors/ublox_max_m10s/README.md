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

## 工具（`tools/`）

```bash
cd ~/Desktop/screamlab/six_leg_robot/robot_image/hardware/sensors/ublox_max_m10s
python3 tools/gps_ui.py --lang zh                                         # 開了再選接法
python3 tools/gps_ui.py --lang zh --port /dev/ttyUSB3                     # 直接接，鮑率自動
python3 tools/gps_ui.py --lang zh --hub --port /dev/six_leg/arduino_mega  # 集線板上的兩顆
```

`gps_ui.py`（PyQt6）支援兩種接法，UBX、NMEA 的解析在 `ublox.py`（沒有 Qt，有單元測試）：

| 接法 | 怎麼接 |
|---|---|
| 直接接 | GPS 的 UART 接任何 3.3 V 的 USB 轉序列板（CP2102、CH340、FTDI），或只把 UART 原封不動轉到 USB 的板子。依序試 38400、9600、115200、230400 baud，聽到 UBX 或 NMEA 就用那個。出廠的 GPS 只送 NMEA，視窗會主動問 NAV-PVT（每秒 2 次），不改 GPS 的設定 |
| 經集線板 | 板子講 `mega_hub` 的 sensor hub 協定（Mega 的韌體就是），上、下兩顆並排。要 `mega_hub/tools/hub.py` 在旁邊 |

每一顆顯示：
- **定位**（NAV-PVT）：定位種類和是否有效、參與定位的衛星數、緯度經度、橢球高和海拔、水平和垂直精度、速度和方向、pDOP、UTC、NAV-PVT 的頻率。
- **衛星**：每秒向 GPS 要一次 NAV-SAT，每顆衛星的訊號強度（C/N0，dBHz）畫成長條，參與定位的是綠色。到室外時用來看天線擺得好不好、旁邊的 USB 3 有沒有干擾。
- **按鈕**：版本（MON-VER），以及熱、溫、冷啟動（只重啟 GNSS，Mega 寫進去的設定還在）。

這裡不會把設定存進 GPS。接在集線板上時，它跟紅外線、板子的 UI 共用同一個序列埠，一次只能開一個；stack 在跑時，先在 `devices` 選 `arduino_mega` 按 `r`。

## 實測（PN54，2026-12-01）

- **出廠設定**：兩顆都每秒送一批 NMEA（GGA、RMC、GSA、GSV、GLL、VTG）。UBX-MON-VER 都回應 `ROM SPG 5.10`、協定 34.10、GPS;GLO;GAL;BDS;SBAS;QZSS。
- **`mega_hub` 設定後**：兩顆的 NAV-PVT 都是 5 Hz。
- 在室內，沒有定位。

## 要做的

- 到室外確認兩顆都定得到位。
- 精度是公尺等級，沒有方向資訊。
