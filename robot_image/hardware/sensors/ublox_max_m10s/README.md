# ublox_max_m10s（未實作）

u-blox MAX-M10S GPS ×2（上、下各一），朝上那顆做室外粗略定位。接 MANGO X4 板（I2C0、I2C1 各一顆：兩顆的 I2C 位址都固定是 0x42），由板子轉送給 AIPC（`mango_x4_hub`，ARCHITECTURE.md 10）。

要做的：
- 設定：UBX 輸出 NAV-PVT，10 Hz 以下；設定值放在這個資料夾，由 `mango_x4_hub` 的韌體在開機時寫進去。
- 發布由 `mango_x4_hub` 的 driver node 做（每顆一個 namespace，`sensor_msgs/NavSatFix`），所以不用 `ublox_gps`。
- 天線離 USB 3 的線和 hub 遠一點：USB 3 的寬頻雜訊可能干擾 GPS（1575 MHz）。
- 精度為公尺等級，沒有方向資訊。
