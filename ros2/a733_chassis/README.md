# A733 ROS 适配器

这个目录只放 ROS 层。硬件控制在独立底盘服务里：

```text
a733-chassis.service -> /root/src/chassisd/chassisd
```

ROS adapter 是本地 Unix socket client，直接把 ROS 话题翻译成
`/run/a733-chassis.sock` 的文本命令。WebSocket 只服务 WebUI 和调试页面，不是
ROS 的底盘总线。

ROS 节点只做两件事：

1. 请求 `chassisd state` 并发布其中的状态。
2. 把 ROS 话题翻译成 `chassisd` 命令。

`a733/service_state` 包含 `drive_speed_control_*`、目标速度、实测速度和实时 PWM。ROS 适配器不读取底盘配置，只发命令给 `chassisd`。

## 运行

在 Armbian Ubuntu 26.04 上安装 [ROS 2 Lyrical](https://docs.ros.org/en/lyrical/Get-Started/Installation/Ubuntu-Install-Debs.html) 的 `ros-lyrical-ros-base`，厂商 Jammy 镜像安装 [ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) 的 `ros-humble-ros-base`。板端启动脚本按系统发行版加载 ROS 环境。

先确保底盘服务已经启动：

```powershell
python tools/opi.py deploy --install-chassis
```

C++ 核心服务检查：

```powershell
python tools/opi.py chassisd-state
python tools/opi.py chassisd-stop
```

开发时直接运行 ROS 适配器：

```powershell
python tools/opi.py chassis-node
```

板端 systemd 运行：

```powershell
python tools/opi.py deploy --install-ros
```

## 话题

发布：

```text
a733/counter/count: std_msgs/msg/Int64
a733/counter/direction: std_msgs/msg/Int8
a733/counter/invalid_transitions: std_msgs/msg/UInt64
a733/counter/last_state: std_msgs/msg/UInt8
a733/service_state: std_msgs/msg/String
```

订阅：

```text
a733/steering: std_msgs/msg/Float32
a733/motor_pwm: std_msgs/msg/Float32
a733/target_encoder_rate: std_msgs/msg/Float32
```

`steering` 是 `-1.0..1.0`。
`motor_pwm` 是开环电机 PWM，范围
`-255..255`，符号表示方向。`target_encoder_rate` 是闭环速度目标，单位
是 signed `counts/s`，`0` 表示停止。
`motor_pwm` 和 `target_encoder_rate` 是两种控制模式，后发命令会接管。ROS 适配器
不改目标值，也不读配置。

## 例子

运行下面的命令前，在 Ubuntu 26.04 上执行 `source /opt/ros/lyrical/setup.bash`，Jammy 执行 `source /opt/ros/humble/setup.bash`。

```bash
ros2 topic echo /a733/counter/count
ros2 topic echo /a733/service_state
ros2 topic pub --once /a733/steering std_msgs/msg/Float32 "{data: 0.0}"
ros2 topic pub --once /a733/motor_pwm std_msgs/msg/Float32 "{data: 16.0}"
ros2 topic pub --once /a733/target_encoder_rate std_msgs/msg/Float32 "{data: 500.0}"
ros2 topic pub --once /a733/target_encoder_rate std_msgs/msg/Float32 "{data: 0.0}"
```

`cmd_vel`、里程计和 `ros2_control` 等物理单位接口，等轮径、轮距、每毫米计数和转向几何
测完后再加。ROS 现在只把 signed `counts/s` 原样交给 `chassisd`，不读取速度配置，
也不做轮径或速度单位换算。
板端没有 `ros2` CLI 时，先看 `a733-ros-adapter.service` 状态和日志；需要发命令时，
用 `python tools/opi.py chassis-node` 做短时检查。
