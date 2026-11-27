# experiments：指令序列和 policy

`ros2 run six_leg_control experiment` 從這裡讀檔案（在 dev container 裡是 `/experiments`）：

- `play <檔.csv>`：指令序列。
- `policy <檔.onnx>`：ONNX policy。

兩種檔案的格式見 `ros2_ws/src/six_leg_control/README.md`。

- `examples/make_examples.py` 會產生兩個範例：
  - `stance_sway.csv`：整台，只給模擬用。
  - `bench_slow.csv`：測試台用，還沒在實機上跑過。
- 產生出來的 csv 不進 git。
- `recordings/`：`experiment record` 的錄製，每次開始一份，不進 git。另一台電腦的錄製複製到這裡，`experiment compare` 就能一起比。
- `bench/`：`six_leg_control` 的 `bench_noload` 記錄的空載實驗和 `bench_analysis` 的結果（.json、.png），不進 git。
