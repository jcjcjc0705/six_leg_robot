# sen0581_tof（未實作）

DFRobot SEN0581 3D ToF ×4（上下各 2，照地板），補深度相機 0.5 m 內的盲區；100×100 像素、約 1.5 m 內。就是 Sipeed MaixSense-A010（說明和 AT 指令在 `screamlab/sensor/ToF/SEN0581`）。

介面：USB Type-C（虛擬序列埠，Linux 是 `/dev/ttyUSB*`，也由 USB 供電），另有 UART（1.25 mm 4 pin，最高 3 Mbps）。每顆接感測器 hub 用 USB（ARCHITECTURE.md 10）：深度圖 100×100、8 bit、最高約 20 fps，一顆約 200 KB/s，4 顆約 6.4 Mbps，不經過 MANGO X4 板。

要做的：
- driver node：AT 指令設定解析度（`AT+BINN`：100×100、50×50、25×25）、幀率（`AT+FPS`）、量化（`AT+UNIT`），只開 USB 輸出（`AT+DISP`），讀深度幀，發布深度影像或 `PointCloud2`。
- 量化：`UNIT` 0 時距離是（值 ÷ 5.1）²，近處比較細；設成固定的 mm 數時是值 × UNIT。
- 四顆各一個 namespace；翻面時改用朝下的那一對（功能層）。
- 紅外線式，室外強光下要實測。
