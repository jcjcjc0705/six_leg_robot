# gp2y0a02_ir（開發中）

GP2Y0A02YK0F 紅外線測距 ×6，每肢腳踝一顆，安全層用（腳前方的障礙、落差）。

## 接法

```
6 × GP2Y0A02（腳踝，類比輸出）──類比線，穿過各肢的關節──▶ Arduino Mega 2560 相容板（身體裡）──UART──▶ MANGO X4 板──USB──▶ 感測器 hub──▶ AIPC
```

Mega 2560 有 16 路 10-bit ADC，A0–A5 接 6 顆。Mega 不直接接 USB，經 UART 接 MANGO X4 板，由板子跟 GPS 一起整理後送給 AIPC（`mango_x4_hub`，ARCHITECTURE.md 10）。

- **感測器的接頭**（2.0 mm 間距、3 腳，規格書的腳位）：① Vo（訊號）→ Mega 的 A0–A5，② GND，③ Vcc → 5 V。附的線顏色每家不同，以腳位為準。
- **Mega → MANGO X4**：TX1（D18）經 1 kΩ、2 kΩ 分壓（5 V → 3.3 V）接 GP44（PIO UART RX）。資料只往上送，Mega 的 RX 不接。
- **Mega 的電源排針**（相容板）：最上面沒標字的孔是 NC，下一個標「5V」的是 IOREF；感測器的 5 V 接 3.3V 下面那個 5V。

## 感測器規格（Sharp 規格書）

| 項目 | 值 |
|---|---|
| 電源 | 4.5–5.5 V；每顆平均 33 mA，最大 50 mA |
| 輸出 | 150 cm 約 0.4 V，20 cm 約 2.5 V，15 cm 達到最高約 2.75 V；15 cm 以內反折往下掉 |
| 更新 | 每 38.3 ± 9.6 ms 量一次（約 26 Hz），換值時最多 5 ms 不穩 |
| 特性 | 輸出對 1/距離 大致是直線 |

## 韌體（`firmware/`）

`gp2y0a02_mega/gp2y0a02_mega.ino`：

- 每 5 ms 讀一次 A0–A5，每路取最近 3 次的中位數，去掉感測器換值時不穩的那一次。
- 每 10 ms 從 Serial1（TX1）以 115200 baud 送一幀給 MANGO X4 板，17 bytes：

  ```
  A5 5A | seq u8 | 6 × u16 原始 ADC（little-endian，0–1023，5 V 參考）| CK_A CK_B
  ```

  CK_A、CK_B 是 bytes 2–14 的 8-bit Fletcher（跟 UBX 一樣）；MANGO X4 板另外檢查每個值都在 0–1023，壞的只計數不轉送。馬達運轉時雜訊會讓壞幀變多，1 byte 的校驗擋不住。
- 換算成距離不在韌體裡做，交給 AIPC 端，校正曲線只有一份，放在 repo 的設定檔裡。
- Mega 自己的 USB（Serial）每 0.2 s 印一行六個值，給序列埠監控看。

建置、燒錄也在 container 裡（`Dockerfile`：arduino-cli 1.1.1、arduino:avr 1.8.6），主機只要有 docker：

```bash
cd ~/Desktop/screamlab/six_leg_robot/robot_image/hardware/sensors/gp2y0a02_ir/firmware
./firmware.sh build                 # build/gp2y0a02_mega.ino.hex（第一次會先建 image）
./firmware.sh upload                # 燒進插在這台電腦的 Mega；也可以直接給埠：upload /dev/ttyUSB11
```

燒錄的步驟：

1. 拔掉 Mega 從 MANGO X4 板拿的 5 V，GND 留著。
2. 插上 Mega 的 USB，`./firmware.sh upload`。它在 `/dev/serial/by-id` 找 Mega：相容板的 CH340（`1a86:7523`）沒有序號，是 `usb-1a86_USB_Serial-if00-port0`。
3. 拔掉 USB，接回 5 V。

**USB 和板子的 5 V 不能同時接**：兩個 5 V 會互灌，實測時 Mega 送上來的幀每秒約 60 幀校驗錯誤，拔掉 USB 後是 0。

## 實測（PN54，2026-12-01）

- 一顆接 A0：20 cm 2.4 V、50 cm 1.3 V、前方空曠約 0.2 V，跟規格書的曲線一致。
- 經 MANGO X4 板：每秒 99–100 幀，壞幀、UART 錯誤都是 0。
- 沒接東西的 A1–A5 會跟著 A0 飄（ADC 的取樣電容留著上一路的電壓），接滿 6 顆前不能拿來判斷。

## 要做的

- 接滿 6 顆，定好 A0–A5 各對哪一肢。
- 校正：每顆量幾個距離，擬合 1/距離 的曲線，放進設定檔。
- **AIPC 端：** 由 `mango_x4_hub` 的 driver node 發布，每顆一個 `sensor_msgs/Range`（m），超出 20–150 cm 時標無效，換算用 1/距離 的校正曲線。
- **ADC 參考電壓**：
  - 預設 5 V 時每格約 4.9 mV。150 cm 附近輸出每公分只變約 3 mV，所以一格約 1.6 cm。
  - 改用內部 2.56 V 參考可以細一倍。20 cm 時約 2.5 V，剛好還在範圍內；更近時會飽和，但那已經是反折區，反而容易認出來。

## 要注意

- **類比線要穿過整條肢體。** 從腳踝經過 J4（行程 ±180°）、J3、J2、J1 到身體，長度大約 0.5–1 m，旁邊就是 48 V 的馬達電源線。
  - **雜訊：** 馬達電流會在地線上造成電位差，PWM 也會耦合進類比線。
  - **對策：**
    - 輸出線和自己的地線絞在一起，必要時用有遮罩的線。
    - 感測器的地線單獨拉回 Mega，不要跟馬達電源共用回路。
    - 在 Mega 的輸入端加 RC 低通濾波，例如 1 kΩ 加 1 µF，時間常數 1 ms，遠小於 38 ms 的更新週期。
    - 每顆感測器旁邊加 10 µF 以上的電容。它的紅外線 LED 是脈衝驅動，會在電源上造成尖峰。
  - **另一個做法：** 在每肢的腳踝放一顆小 MCU，把讀值送上那一肢的 CAN 匯流排。不用跑類比線，也符合一肢一條線的接法，但要做 6 塊板子和 CAN 協定。先實測 Mega 的雜訊，再決定要不要改。
- **電源：** 6 顆最多 300 mA，加上 Mega 約 0.4 A。感測器和 Mega 的 5 V 腳都由 MANGO X4 板的 5 V 電源輸出（5 V 6 A）供電，跟板子共地。
- **UART 電平：** Mega 是 5 V 邏輯、RP2350 是 3.3 V，所以 Mega 的 TX1 要先分壓。
- **量程：** 20–150 cm，20 cm 以內讀值會反折，不能量腳底離地距離；要量什麼還沒決定（ARCHITECTURE.md 13）。
