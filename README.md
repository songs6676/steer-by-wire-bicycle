# 线控转向自行车

AS5600 测量车把转角，STM32F103 根据两个旋钮设定的转向比例和偏置计算目标角度，通过 CAN 控制 DM-J4310 电机带动前轮转向。

| [前轮转向与回中 · 32 秒](https://raw.githubusercontent.com/songs6676/steer-by-wire-bicycle/main/media/steering.mp4) | [调整转向比例 · 29 秒](https://raw.githubusercontent.com/songs6676/steer-by-wire-bicycle/main/media/gain.mp4) |
| :---: | :---: |
| [<img src="media/steering.jpg" width="220" alt="前轮转向与回中">](https://raw.githubusercontent.com/songs6676/steer-by-wire-bicycle/main/media/steering.mp4) | [<img src="media/gain.jpg" width="220" alt="调整转向比例">](https://raw.githubusercontent.com/songs6676/steer-by-wire-bicycle/main/media/gain.mp4) |

[实物照片](media/) · [STM32 固件](bicycle/Integrated/) · [电脑端程序](tools/pc_bridge/) · [控制器测试](bicycle/Integrated/tests/control_test.c)

原型仅用于固定台架实验，未做道路骑行测试。
