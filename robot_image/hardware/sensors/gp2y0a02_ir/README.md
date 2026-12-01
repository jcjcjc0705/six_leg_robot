# gp2y0a02_ir（開發中）

GP2Y0A02YK0F 紅外線測距 ×6，每肢腳踝一顆，給安全層用（偵測腳前方的障礙、落差）。

## 接法

```
6 × GP2Y0A02（腳踝，類比輸出）──類比線，穿過各肢的關節──▶ Arduino Mega 2560 相容板（身體裡）──USB──▶ 感測器 hub──▶ AIPC
```

- Mega 2560 有 16 路 10-bit ADC，A0–A5 接 6 顆：A0 lf、A1 lr、A2 rf、A3 rr、A4 arm_l、A5 arm_r。
- Mega 同時接兩顆 GPS。韌體和封包格式在 `mega_hub`（ARCHITECTURE.md 10）。
- **感測器的接頭**（2.0 mm 間距、3 腳，照規格書的腳位）：
  - ① Vo（訊號）→ Mega 的 A0–A5
  - ② GND
  - ③ Vcc → 5 V
  - 附的線顏色每家不同，以腳位為準。
- **Mega 的電源排針**（相容板）：最上面沒標字的孔是 NC，下一個標「5V」的是 IOREF。感測器的 5 V 要接 3.3V 下面那個 5V。

## 感測器規格（Sharp 規格書）

| 項目 | 值 |
|---|---|
| 電源 | 4.5–5.5 V；每顆平均 33 mA，最大 50 mA |
| 輸出 | 150 cm 約 0.4 V，20 cm 約 2.5 V，15 cm 達到最高約 2.75 V；15 cm 以內反折往下掉 |
| 更新 | 每 38.3 ± 9.6 ms 量一次（約 26 Hz），換值時最多 5 ms 不穩 |
| 特性 | 輸出對 1/距離 大致是直線 |

## 讀值（`mega_hub`）

- **Mega 的韌體**：每 5 ms 讀一次 A0–A5，每路取最近 3 次的中位數，去掉感測器換值時不穩的那一次。每 10 ms 送一包，換成 mV 再送（以 Mega 的 5 V 當參考），所以上層不管板子的 ADC 是幾 bit、參考電壓多少。
- **AIPC 端**：`mega_hub_node.py` 把電壓換成距離，每顆發一個 `/ir_<肢>/range`（`sensor_msgs/Range`，100 Hz，frame `ir_<肢>`）。
  - 換算：d = `ir_scale` × V^−`ir_exponent`，參數在 `mega_hub/config/mega_hub.yaml`，只有這一份。
  - 超過 1.5 m 是 +inf，20 cm 以內是 −inf。
  - 六路電壓另外發在 `/arduino_mega/ir_voltages`，校正時用。
- `python3 tools/hub.py --ir`（在 `mega_hub`）可以直接看 6 路的電壓；stack 在跑時，要先在 `devices` 放開 `arduino_mega`。

## 工具（`tools/`）

```bash
cd ~/Desktop/screamlab/six_leg_robot/robot_image/hardware/sensors/gp2y0a02_ir
python3 tools/ir_ui.py --lang zh                                              # 開了再選接法
python3 tools/ir_ui.py --lang zh --hub --port /dev/six_leg/arduino_mega       # 集線板
python3 tools/ir_ui.py --lang zh --port /dev/ttyACM0 --baud 115200 --unit 1023@5V    # 任何會印數字的板子
```

紅外線只輸出電壓，一定要有板子把它讀進來。`ir_ui.py`（PyQt6）支援兩種，資料來源在 `ir_source.py`：

| 接法 | 板子要做的 |
|---|---|
| 經集線板 | 講 `mega_hub` 的 sensor hub 協定（Mega 的韌體就是），紅外線以 mV 送上來。要 `mega_hub/tools/hub.py` 在旁邊 |
| 文字（任何板子） | 每讀一次，從序列埠印一行最多 6 個數字（A0–A5 的順序，用空白或逗號隔開）。數字可以是電壓（V）、毫伏（mV），或 ADC 值：0–1023 對 5 V（10-bit、5 V 的板子，例如 Uno、Mega），0–4095 對 3.3 V（12-bit、3.3 V 的板子，例如 ESP32、Pico） |

文字模式的最簡單例子（Uno、Mega，選「ADC 0–1023 對 5 V」、115200）：

```cpp
void setup() { Serial.begin(115200); }
void loop() {
  for (int i = 0; i < 6; i++) { Serial.print(analogRead(A0 + i)); Serial.print(i < 5 ? ' ' : '\n'); }
  delay(20);
}
```

視窗裡有：
- **即時**：六顆的電壓（最近 0.2 s 的中位數）和照 `mega_hub.yaml` 換算的距離。電壓最高的那一顆超過 1 V 時，那一列會框紅：在一顆前面擋手，就看得出它接在哪一個輸入。
- **曲線**：六路電壓最近 10 s 的變化。
- **校正**：
  1. 選一顆，在它正前方放一塊平的淺色板子，依序放在表格裡的每個距離（預設 20、30、50、80、120 cm，可以改）。
  2. 每個距離按「記錄」，取 2 s 的中位數。
  3. 都量完按「擬合」，算出 d = scale × V^−exponent，表格會列出每一點的誤差。
  4. 按「寫入」，寫進 `mega_hub/config/mega_hub.yaml`（只改這一顆的兩個值）。要 `docker/scripts/robot.sh build` 再重開 stack，機器人才會用新的值。旁邊沒有 `mega_hub` 時，改寫進這裡的 `config/ir_calibration.yaml`。

擬合和讀寫檔案在 `ir_cal.py`，資料來源在 `ir_source.py`，兩個都沒有 Qt，有單元測試。接在集線板上時，它跟 GPS、板子的 UI 共用同一個序列埠，一次只能開一個；stack 在跑時，先在 `devices` 選 `arduino_mega` 按 `r`。

## 實測（PN54，2026-12-01）

- 一顆接 A0：20 cm 2.4 V、50 cm 1.3 V、前方空曠約 0.2 V，跟規格書的曲線一致。
- 6 顆依序在前面約 20 cm 擋手，都升到 2.1–3.6 V，移開後回到 0–0.4 V。
  - rf、rr（A2、A3）擺得很近，兩顆同時升高，還沒確認有沒有對調。
- 沒接上的類比腳不會讀到 0，會跟著前一路飄（ADC 的取樣電容留著上一路的電壓）。所以光看讀值，分不出線有沒有插上，要擋手確認。

## 要做的

- 只擋 rf 一顆，確認 A2、A3 有沒有對調。
- 用 `ir_ui.py` 的校正逐顆校正，寫進 `mega_hub/config/mega_hub.yaml`。現在六顆都先用規格書的典型曲線。
- **ADC 參考電壓**：
  - 用預設的 5 V 時，每格約 4.9 mV。150 cm 附近輸出每公分只變約 3 mV，所以一格約 1.6 cm。
  - 改用內部 2.56 V 參考可以細一倍。20 cm 時約 2.5 V，剛好還在範圍內。更近時會飽和，但那已經是反折區，反而容易認出來。

## 要注意

- **類比線要穿過整條肢體。** 從腳踝經過 J4（行程 ±180°）、J3、J2、J1 到身體，長度大約 0.5–1 m，旁邊就是 48 V 的馬達電源線。
  - **雜訊的來源**：馬達電流會在地線上造成電位差，PWM 也會耦合進類比線。
  - **對策**：
    - 輸出線和自己的地線絞在一起，必要時用有遮罩的線。
    - 感測器的地線單獨拉回 Mega，不要跟馬達電源共用回路。
    - 在 Mega 的輸入端加 RC 低通濾波，例如 1 kΩ 加 1 µF，時間常數 1 ms，遠小於 38 ms 的更新週期。
    - 每顆感測器旁邊加 10 µF 以上的電容。它的紅外線 LED 是脈衝驅動，會在電源上造成尖峰。
  - **另一個做法**：在每肢的腳踝放一顆小 MCU，把讀值送上那一肢的 CAN 匯流排。這樣不用跑類比線，也符合一肢一條線的接法，但要做 6 塊板子和 CAN 協定。先實測 Mega 的雜訊，再決定要不要改。
- **電源**：6 顆最多 300 mA，跟兩顆 GPS、Mega 一起從 Mega 的 USB 5 V 取電，合計約 0.3–0.4 A。
  - ADC 也拿這個 5 V 當參考，所以 USB 電壓變動時，讀值會跟著變（約 1–2%）。
- **量程**：20–150 cm，20 cm 以內讀值會反折，不能量腳底離地距離。要量什麼還沒決定（ARCHITECTURE.md 13）。
