# 底盘接线和硬件检查说明书

## 用途

本文用于 Orange Pi Zero 3W / Allwinner A733 底盘接线和硬件检查。读者可以按这里连接舵机、电机驱动、编码器和地线，然后用最少命令确认板端已经看到电机 PWM、舵机输出和编码器计数。

速度控制和页面操作见底盘子系统文档。相机和 WebRTC 见视觉子系统文档。

## 供电

Orange Pi 排针接控制信号和地线。舵机、电机驱动和编码器按各自规格使用独立电源，并和 Orange Pi 共地。

排针不要给舵机或电机供电。pin27 默认接编码器 EN；只有确认模块电流很小且 3.3V 电平匹配时，才可作为极轻载 VCC。pin30 或 pin34 接公共地。

## 40-pin 原始定义

![Orange Pi Zero 3W 40-pin 原始定义](../assets/orangepi-zero-3w-40pin-pinout.svg)

这张图只用于找脚位和确认原始信号名，不画底盘接线。

## 底盘插接图

![A733 底盘插接关系](../assets/orangepi-zero-3w-chassis-wiring.svg)

这张图只画本项目用到的线。最终接线仍以接线表为准。

## 接线表

| 角色 | 排针脚位 | SoC 信号 | Linux 对象 | 说明 |
|---|---:|---|---|---|
| 舵机 PWM | 32 | `PD1 / PWM0_1` | PWM0 channel 1 | MG996R 信号，50 Hz，1500us 居中 |
| 驱动电机 PWM1 | 33 | `PD3 / PWM0_3` | PWM0 channel 3 | 正向 PWM |
| 驱动电机 PWM2 | 35 | `PB6 / PWM0_8` | PWM0 channel 8 | 反向 PWM |
| 编码器 A | 29 | `PE12` | gpiochip0 line 140 | A 相输入 |
| 编码器 B | 31 | `PE13` | gpiochip0 line 141 | B 相输入 |
| 编码器 EN | 27 | `PL5` | gpiochip1 line 5 / Linux GPIO357 | 模块加载后输出 high |
| AUX 光感 | 38 | `PB8` | gpiochip0 line 40 | 上拉，触发时拉低 |
| AUX 按钮 | 40 | `PB7` | gpiochip0 line 39 | 松开为高，按下拉低 |
| 地 | 30 或 34 | GND | - | 外部电源和 Orange Pi 共地 |

推荐按接线表一次接完。图用于找脚位，表用于确认线名和软件对象。

本项目的电机输出按 DRV8871 的双输入逻辑工作。行驶后发 `0`，两路输入拉高短刹，计时 900 ms 后拉低并由芯片自动待机。反复写 0 沿用同一次短刹的计时。[DRV8871 数据手册 §7.3](https://www.ti.com/lit/ds/symlink/drv8871.pdf#page=8)

## 配置对应关系

当前接线写在 `config/chassis.ini`。`python tools/opi.py deploy` 会把该文件安装到板端 `/root/config/chassis.ini`，再由 `tools/install_chassis_service.sh` 生成内核模块参数和 PWM overlay。下面只摘和接线、PWM、GPIO 相关的字段。

```ini
[pwm.steering]
pin = 32
channel = 1
hz = 50.0
min_us = 500.0
center_us = 1500.0
max_us = 2500.0
steering_left_limit = 0.3
steering_right_limit = 0.3
steering_gamma = 1.0
steering_direction_revert = true

[pwm.motor]
kind = dual_pwm
forward_pin = 33
reverse_pin = 35
forward_channel = 3
reverse_channel = 8
hz = 100.0

[encoder]
a_pin = 29
b_pin = 31
power_pin = 27
power_line = 357
a_line = 140
b_line = 141
```

硬件层只关心这些值：

| 配置 | 用途 | 何时生效 |
|---|---|---|
| `pwm.steering.channel/hz/min_us/center_us/max_us` | 舵机 PWM 通道和脉宽 | 重新安装底盘服务 |
| `pwm.steering.steering_left_limit/right_limit` | 舵机机械行程保护 | 重新安装底盘服务 |
| `pwm.motor.forward_channel/reverse_channel/hz` | 电机正反两路 PWM 和频率 | 重新安装底盘服务 |
| `encoder.a_line/b_line/power_line` | 编码器 A/B 和 pin27 | 重新安装底盘服务 |

`steering_gamma` 和 `steering_direction_revert` 由 `chassisd` 使用，见底盘使用说明。内核只接收 `steer -255..255`，再执行舵机行程保护。

## 接完检查

板端加载两个底盘硬件模块：

| 模块 | 负责 |
|---|---|
| `a733_chassis_pwm` | 电机正反两路 PWM、舵机 PWM、机械行程保护和无命令停车 |
| `a733_chassis_counter` | 编码器 A/B 计数、A/B edges、invalid 和 pin27 状态 |

SSH 到板端后，先看服务和模块：

```bash
systemctl is-active a733-chassis.service a733-chassis-ws.service
lsmod | grep -E 'a733_chassis_(pwm|counter)'
cat /etc/modprobe.d/a733-chassis.conf
```

看到 sysfs 节点后，说明两个硬件模块已经加载：

```bash
ls /sys/kernel/a733_chassis_pwm
ls /sys/kernel/a733_chassis_counter
```

看电机和舵机状态：

```bash
cat /sys/kernel/a733_chassis_pwm/config
cat /sys/kernel/a733_chassis_pwm/snapshot
cat /sys/kernel/debug/pwm | grep -E 'motor_forward|motor_reverse|servo'
```

PWM channel 应看到：

```text
 pwm-1   (servo               )
pwm-3   (motor_forward       )
pwm-8   (motor_reverse       )
```

`snapshot` 常见输出字段：

```text
motor_pwm=0
motor_direction=0
motor_enable=0
steer=0
servo_us=1500
timed_out=0
```

看编码器和 PIN27：

```bash
cat /sys/kernel/a733_chassis_counter/snapshot
```

常见输出字段：

```text
count=0
a_edges=0
b_edges=0
invalid_transitions=0
power_gpio=357
power_value=1
aux_button_value=1
aux_button_event=none
aux_button_seq=0
aux_sensor_value=1
aux_sensor_count=0
aux_sensor_done_seq=0
```

`power_value=1` 表示 pin27 已经被拉高。默认把它接到编码器 EN；只有确认模块电流很小且 3.3V 电平匹配时，才可作为极轻载 VCC。编码器 A/B 的输入仍来自 pin29 和 pin31。

AUX 输入由 `chassisd` 采样。按钮值 `0` 表示按下；按下小于 1 秒是短按，切换 CW 自动模式；按下超过 1 秒是长按，切换 CCW 自动模式；按下超过 3 秒是 reset。光感计数达到 `sensor_target_count` 后等待 `sensor_stop_delay_ms`，然后执行 reset：`chassisd` 停止输出，`cvpilot` 回到半自动并清零输出。

## 电机 PWM

电机命令使用 `motor_pwm -255..255`。

| `motor_pwm` | PWM1 pin33 | PWM2 pin35 |
|---:|---|---|
| `0`，行驶后短刹 | 100% high，900 ms 后 low | 100% high，900 ms 后 low |
| `0`，已待机 | 0% low | 0% low |
| `> 0` | `abs(value) / 255` | 0% low |
| `< 0` | 0% low | `abs(value) / 255` |

非零命令的符号决定哪一路 PWM 工作，绝对值决定占空比。驱动使用 Linux PWM 的 `normal` polarity。

短刹和待机阶段的 `snapshot` 都显示 `motor_pwm=0`。用 `/sys/kernel/debug/pwm` 可查看两路实际占空比。

如果更换电机驱动板后方向相反，优先交换 PWM1/PWM2 接线。需要改 PWM 极性时，按 Linux PWM 机制在 disable 后修改 polarity，再 enable。

## 舵机

页面、WebSocket 和 ROS 的外部转向输入是：

```text
steering -1.0..1.0
```

`chassisd` 根据 `steering_gamma` 和 `steering_direction_revert` 生成内核 `steer -255..255`。内核模块再按 `min_us`、`center_us`、`max_us` 和左右行程限制生成 `servo_us`。

当前舵机配置为 50 Hz、1500us 居中。停车后，`snapshot` 里的 `servo_us=1500` 表示舵机回到中心输出。

## 编码器和 PIN27

编码器 A/B 分别接 pin29 和 pin31。`a733_chassis_counter` 对 A/B 都注册双边沿 IRQ，并用正交表更新 `count`。

pin27 是编码器 EN 脚。模块加载后 GPIO357 输出高电平；`snapshot` 中的 `power_value=1` 表示该脚已经打开。A/B 计数质量看 `count`、`a_edges`、`b_edges` 和 `invalid_transitions`。

手动转动编码器时：

- `a_edges` 和 `b_edges` 应增长。
- `count` 应随方向稳定增减。
- `invalid_transitions` 是 A/B 状态跳变质量指标。先看 A/B 接线、供电和共地；A/B 增长平衡且问题随方向稳定复现时，再看编码器信号质量、边沿速度和 IRQ 统计。

## 停车检查

车轮架空后，用本机工具确认服务在线并处于停车状态：

```powershell
python tools/opi.py chassisd-stop
python tools/opi.py chassisd-state
```

确认：

```text
motor_pwm=0
motor_direction=0
servo_us=1500
encoder_power_value=1
```

## 常见现象

| 现象 | 优先检查 |
|---|---|
| pin27 没有高电平 | `lsmod`、`/sys/kernel/a733_chassis_counter/snapshot`、`/etc/modprobe.d/a733-chassis.conf` |
| A/B edges 不增长 | 编码器供电、共地、A/B 是否接到 pin29/pin31、编码器输出是否需要上拉 |
| `invalid_transitions` 增长快 | A/B 接线、供电、共地、边沿速度、IRQ 统计 |
| 电机不动 | 电机驱动电源、共地、pin33/pin35 两路 PWM、`a733_chassis_pwm/snapshot` |
| 电机方向相反 | PWM1/PWM2 接线和 `motor_direction` |
| 舵机不居中 | 舵机电源、pin32 信号、`servo_us`、机械连杆位置 |

## 相关文档

- [底盘使用说明](chassis-subsystem.md)：控制页面、底盘服务、PID、ROS 和检查命令。
- [板端相机和视频](vision-subsystem.md)：相机、MediaMTX、WebRTC 和 `/run/a733-camera`。
