# mango_x4_hub（未實作）

MANGO X4 板（RP2350B，`/home/jcjcjc/Desktop/screamlab/board/MangoW-ROS2.pdf`）當感測器的集線板：把本來沒有 USB 的小感測器集中起來，用板子自己的時鐘標時間，整理成一個封包串，經 USB 送給 AIPC（ARCHITECTURE.md 10）。

## 接法

```
GPS MAX-M10S（上）── I2C0 ──┐
GPS MAX-M10S（下）── I2C1 ──┤
Arduino Mega ── UART1 ──────┼── MANGO X4 板 ── USB ── 感測器 hub ── AIPC
（紅外線 ×6，類比）          │
                             └── 電源：機身的電源（6–14 V 輸入）
```

- **兩顆 GPS 各接一組 I2C：** MAX-M10S 的 I2C 位址固定是 0x42，放在同一組會撞。也可以改走 UART，但板子的兩組硬體 UART 一組接主機、一組給 Mega，再多就要用 PIO。
- **Mega 接 UART1：** 原本是串列舵機的匯流排，這裡沒有舵機，拿來接 Mega。Mega 是 5 V 邏輯、RP2350 是 3.3 V：Mega 的 TX 到板子的 RX 要加電平轉換或電阻分壓；板子的 TX（3.3 V）到 Mega 的 RX 也建議一起用雙向的電平轉換。
- **只放沒有 USB 的小感測器。** IMU、ToF、LiDAR、D455 各自走 USB：IMU 要最短的路徑，也不能因為板子當機一起斷；ToF 的資料量（4 顆約 6.4 Mbps）板子跟 AIPC 之間裝不下。
- 用到的只有 I2C0、I2C1、UART1 和接主機的那組，RP2350B 其他的腳位都還空著。

## 要做的

- **韌體**（放在這個資料夾，跟 AIPC 端的程式一起管理版本；原廠韌體是驅動舵機和馬達用的，不用）：
  - 兩顆 GPS：設成 UBX 輸出 NAV-PVT（10 Hz 以下），收到就轉送。
  - Mega：收它的紅外線幀（見 `gp2y0a02_ir`），檢查 checksum 後轉送。
  - 每筆資料加上板子的時間戳記（µs）和來源，送到 AIPC：標頭、來源、序號、時間、內容、checksum。
  - 開機時送一筆版本資訊，AIPC 端對不上就拒絕啟動。
- **AIPC 端的 driver node**（不用 ros2_control：沒有要跟關節同一個週期讀的東西）：
  - 讀板子的 USB 序列埠，用 `robot_image/hardware/udev/usb_names.py` 命名的 `/dev/six_leg/<名稱>`。
  - 把板子的時鐘對到 AIPC 的時鐘（收到時間減板子時間的最小值，跟 `experiment_start` 估時鐘偏差的做法一樣）。
  - GPS：每顆一個 namespace，發 `sensor_msgs/NavSatFix`。
  - 紅外線：每顆一個 `sensor_msgs/Range`（m），超出 20–150 cm 時標無效；換算用 `gp2y0a02_ir` 的校正曲線。
  - 板子或 Mega 超過 0.5 s 沒資料就警告；安全層把沒資料的紅外線當成不可用。
