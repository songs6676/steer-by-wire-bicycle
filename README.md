# 线控转向自行车

转动车把，前轮跟着转。如果把转向比例从正值调成负值，前轮会往哪边转？

这辆原型车用 AS5600 测量车把角度，STM32F103RCT6 读取旋钮和传感器信号，控制器再通过 CAN 向 DM-J4310 电机发出指令。下面两段视频记录了实车调试时的转向和回中过程。

| [01　车把与前轮 · 32 秒](https://raw.githubusercontent.com/songs6676/steer-by-wire-bicycle/main/media/steering.mp4) | [02　改变转向比例 · 29 秒](https://raw.githubusercontent.com/songs6676/steer-by-wire-bicycle/main/media/gain.mp4) |
| :---: | :---: |
| [<img src="media/steering.jpg" width="260" alt="从车架后方看车把与前轮的转向">](https://raw.githubusercontent.com/songs6676/steer-by-wire-bicycle/main/media/steering.mp4) | [<img src="media/gain.jpg" width="260" alt="对比旋钮调节前后的前轮动作">](https://raw.githubusercontent.com/songs6676/steer-by-wire-bicycle/main/media/gain.mp4) |
| 观察向右转动、回到中间和再向左转的过程。 | 先看跟随动作，再听现场讨论如何改变 k 的符号。 |

## 车把怎么控制前轮

车把相对中位的角度记为 α。两个旋钮分别调节转向比例 k 和偏置 θ。控制器计算的目标角为 **β = k × α + θ**。

例如，θ 为零时，车把转动 2°，k 取 1 和 −1 分别对应 2° 与 −2° 的目标。电机能否实现这个目标，还要看限幅、传动和实际反馈。视频没有同步记录全部参数，不能用画面直接测量闭环延迟。

[台架全貌](media/setup.jpg) · [比例旋钮](media/knob.jpg) · [角度传感器](media/sensor.jpg) · [控制板局部](media/board.jpg)

## 两条实验路径

| 路径 | 代码 | 分工 |
| --- | --- | --- |
| 单片机独立控制 | [Integrated](bicycle/Integrated/) | 在 STM32 上采样、计算参考角、处理电机反馈。 |
| 电脑参与控制 | [PCBridge](bicycle/PCBridge/) · [电脑端程序](tools/pc_bridge/) | 主板上传输入，电脑端调用同一套 C 控制器。 |
| 离线验证 | [控制器测试](bicycle/Integrated/tests/control_test.c) · [输入换算](bicycle/Bringup/) · [日志解析](tools/latency/) | 检查角度跨零、参考轨迹、报文和异常处理。 |

**样机仅用于固定台架实验。** 早期调试出现过使能后急转，未做道路骑行及失电可控性验证。演示视频保留了调试过程，无法确认当时使用的固件与本仓库提交完全一致。[引脚、控制逻辑和验证范围](bicycle/Integrated/README.md)

## 在电脑上复核

在 Windows 下准备 Python 3、CMake 3.22 或更高版本、Ninja、MinGW GCC 和 Arm GNU 工具链。确保 gcc、arm-none-eabi-gcc、cmake 和 ninja 均能从终端运行。以下命令在仓库根目录执行，只构建并进行离线测试，不访问硬件。

~~~powershell
python -m pip install -r tools/requirements.txt
python bicycle/Integrated/build_release.py
python tools/pc_bridge/build.py
python -m unittest discover -s tools/latency -v
~~~

归档时，两套 CAN 引脚配置、根工程和 PC 输入固件均完成构建。控制器、输入换算、15 项电脑端测试和 2 项日志解析测试通过。在理想反馈测试中，参考角由 0° 变为 3° 耗时 200 ms，实车前轮响应时间尚未测定。

集成固件统一放在 `bicycle/Integrated`。构建产物写入本地 `output/` 和各模块的构建目录。旧版 GNU 工具链会在构建目录生成兼容的链接脚本副本。厂商许可随 [CMSIS](bicycle/Drivers/CMSIS/LICENSE.txt)、[STM32F1 设备支持](bicycle/Drivers/CMSIS/Device/ST/STM32F1xx/LICENSE.txt) 和 [STM32 HAL](bicycle/Drivers/STM32F1xx_HAL_Driver/LICENSE.md) 保留。
