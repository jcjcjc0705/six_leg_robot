# robot/config

依 `docs/ARCHITECTURE.md` 6.3，這裡放與機構綁定、但不屬於 URDF 的參數（階段 1）：

- 每個關節的扭矩與轉速上限、減速比、預設 kp 與 kd
- 站姿
- policy 頻率、動作幅度、隨機化範圍

已建立：

- `actuators.yaml`：每個關節由哪顆馬達驅動，用哪個馬達模型包，減速比（皮帶 60/14），以及計算 armature 用的名目 kp、kd；輪子的響應模型參數。讀取的程式：
  - `sim_isaac/make_scene.py --gate`
  - 模擬裡的馬達模型節點

其他項目還沒建立。
