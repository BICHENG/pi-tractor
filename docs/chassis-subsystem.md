# A733 底盘使用说明

这份说明帮助新用户把板端底盘服务跑起来，用 WebUI 驾驶小车，查看速度状态，并保存 PID 设置。GPIO、排针和 PWM channel 见 `docs/chassis-hardware-gpio.md`；相机和视觉服务见 `docs/vision-subsystem.md`。

## 用途

A733 底盘服务负责电机、转向、编码器计数和速度控制。用户平时通过 WebUI 操作；ROS 和命令行工具可作为可选控制方式。

常用对象：

| 对象 | 用途 |
|---|---|
| WebUI | 驾驶、急停、看视频和速度状态、保存 PID 设置 |
| `chassisd` | 板端底盘服务，监听 `/run/a733-chassis.sock` |
| WebSocket 服务 | 把浏览器命令转给 `chassisd` |
| ROS adapter | 把 ROS topic 转给 `chassisd` |

## 命令到输出

底盘只有一个硬件写入口：`chassisd`。WebUI、WebSocket 和 ROS 都只发命令给 `chassisd`；电机 PWM、舵机和编码器 sysfs 由 `chassisd` 和内核模块处理。

| 外部对象 | 外部范围 | 处理位置 | 最后写入 |
|---|---:|---|---|
| `target_encoder_rate` | signed `cnt/s` | `chassisd` 速度控制 | 内核 `motor_pwm -255..255` |
| `motor_pwm` | `-255..255` | `chassisd` 直接限幅 | 内核 `motor_pwm -255..255` |
| `steering` | `-1.0..1.0` | `chassisd` 应用 gamma 和方向设置 | 内核 `steer -255..255` |
| 舵机机械限制 | `0.0..1.0` | 安装脚本写成内核模块参数 | 内核 PWM 模块 |
| 编码器速度 | `cnt/s` | `chassisd` 按服务周期计数差计算 | 页面、ROS 状态和速度控制 |

`target_encoder_rate` 是速度驾驶用的对象。控制器只看 `target_cnt_s - measured_cnt_s`，轮径、轮距和米每秒换算留给 ROS 和运动测量层。

`steering` 对外始终是 `-1.0..1.0`。`chassisd` 负责 `steering_gamma` 和 `steering_direction_revert`；内核负责 `steering_left_limit/right_limit`。页面不需要知道舵机只允许走到多少机械行程。

同一条 WebSocket 消息携带转向和速度时，网关发送一条 `drive` 命令。底盘一起校验两轴，再执行并返回一次状态。`target_encoder_rate` 和 `motor_pwm` 分别用于闭环与开环，两者互斥。

## WebSocket 控制权

WebSocket 连接建立后只查状态和配置，不会自动控制底盘。客户端需要控制底盘时必须声明优先级。页面打开手动控制时发送：

```json
{"control_claim":100}
```

`control_claim` 的值就是优先级，必须单独发送。运动命令里不能放 `control_claim` 或 `priority`。

常用优先级：

| 客户端 | 建议 |
|---|---:|
| 视觉 pilot | `0` |
| WebUI 手动遥控 | `100` |
| WebUI 测试动作：Beep、死区扫描、里程归零 | 临时连接声明 `200`，完成后断开 |
| 临时人工调试脚本 | 可声明 `1000` |

关闭本页控制只会放开 WebUI 自己的手动控制，不会改变 `cvpilot` 的半自动或自动状态。页面隐藏、刷新或关闭时，只在手动控制状态下把普通控制输出归零；半自动/自动继续由 `cvpilot` 服务负责。

服务端为每个优先级维护一个连接栈，只让最高优先级的栈顶连接写入底盘。相同优先级的新连接会排到栈顶；旧连接继续发送命令时只收到状态，不会报错，也不会写硬件。网关在控制权交接时停车，再放行新控制方的命令。高优先级连接断开后，剩余最高优先级连接可以发送新的运动命令。ROS 和本机命令行直连底盘 socket，作为单独的控制方式使用。

## 快速开始

先部署并确认底盘停车：

```powershell
python tools/opi.py deploy
python tools/opi.py chassisd-stop
python tools/opi.py chassisd-state
python tools/opi.py chassis-ws-state
```

从仓库根目录的 `board_ip.example.py` 复制一份 `board_ip.py`，在 `BOARDS` 中填板子地址。`deploy` 会处理列表中的板子，其他命令默认使用第一台。

`deploy` 会按文件哈希判断 camera/chassis/ros 哪些服务需要重装。默认只更新变了的服务；需要指定某一项重装时使用：

```powershell
python tools/opi.py deploy --install-camera
python tools/opi.py deploy --install-chassis
python tools/opi.py deploy --install-ros
```

如果 `deploy` 输出 `a733_chassis_pwm_overlay=needs_reboot`，先重启板子，再运行
`python tools/opi.py deploy --install-chassis`。

打开页面：

```text
http://<板子IP>:8766/
```

页面可用时，顶部连接状态显示底盘在线。第一次驾驶前让车轮架空，确认急停按钮可用。

## 控制页面

页面有三个工作区。

| 工作区 | 用途 |
|---|---|
| 控制器 | 视频、控制开关、急停、WASD、速度按钮、目标/实测 `cnt/s`、实时 PWM、转向、计数和事件 |
| 调试器 | PID、死区扫描和计数指标 |
| ini 编辑器 | 查看并保存 `/root/config/chassis.ini` 的白名单字段，保存后按页面提示处理 |

驾驶流程：

1. 打开控制器。
2. 点控制开关，页面显示已接管。
3. 选择快捷目标，默认按钮使用 `100/500/1000 cnt/s`。
4. 用 `W/S` 前进后退，用 `A/D` 转向。
5. 停车时点急停，或松开按键等待目标归零。

控制器重点看这些值：

| 显示 | 含义 |
|---|---|
| 目标 `cnt/s` | 当前请求的编码器计数速度 |
| 实测 `cnt/s` | 编码器测到的计数速度 |
| 实时 PWM | 当前电机输出，正负号表示方向 |
| 转向 | 当前转向命令，范围 `-1..1` |
| 计数 | 编码器累计计数 |
| 事件 | 最近命令和错误 |

调试器用于死区扫描和速度参数保存。日常驾驶先看控制器。

### 校准转向中位

停稳车辆并架空前轮。在 **调试器 → 驱动 → 转向** 的 **中位脉宽（µs）** 输入整数，例如 `1500`，按回车或点 **保存中位**。也可以先填写上方的转向测试值，点 **试调中位**。试调结束后舵机回到已保存的中位，实测脉宽会填入中位输入框。

保存会把输入框里的数值写入 `[pwm.steering] center_us`，重载板上已安装的底盘驱动，并读回生效配置。**回中** 和转向测试值 `0` 随后使用新中位。页面报告响应超时时，重新连接后查看当前中位。

### LiDAR 开放测试

在网页选「开放测试」并点击「开始三圈」。车辆从直道中段起步，跑完后回到同一处停车。页面显示各圈时间、实际轨迹、定位和跟踪误差，以及发令和制动数据。

板端可在 `/var/lib/pi-tractor/course/` 安装 `open-line.npz` 和同名的 `open-line.json`。前者保存在当前占据地图坐标系下的闭合赛线，后者保存与当前底盘配置匹配的实测速度和制动档位。赛线文件包含 `s_m`、`x_m`、`y_m`、`yaw_rad`、`curvature_m_inv` 和 `lap_length_m`。

开放模式启动前检查赛线的方向、车身扫掠净空和可用的直道停位。滚动控制按赛线曲率和实时雷达选速，运行目录同时保留输入地图、赛线、调速表和原始记录。板端未安装赛线时，开放模式使用固定 1000 cnt/s 沿墙行驶，将已配准的扫圈实时融合进地图。完成圈数和停车验收后更新后续运行使用的地图，未完成的地图随本轮记录归档。

有赛线时，车辆整轮使用同一份围挡图。确认完赛和停稳后，程序用多个位置重复观测到的已有墙面校正地图，并重新验证赛线和起停位的净空。障碍模式使用同一套定位与赛线，每次启动重新登记障碍。第一圈感知到障碍即避让，后续圈用本轮登记提前选线和减速，经过前用实时扫圈确认。页面的障碍模式使用摄像头识别有通过侧要求的红绿路标。测试通用障碍可用命令行 `--obstacles`，加 `--colored-obstacles` 启用通过侧约束。

部分视野下，如果左右墙都与地图对应且给出一致的航向，先用它们校正航向，再用贴合已有墙面的点配准。用于净空和制动的实时扫圈保留所有现场回波。

赛线文件可通过 `parking_pose_mm` 保存独立的起停位。该数组依次保存地图 X、Y 和航向角，单位为毫米和弧度。中间圈按赛线首点的过线位置计圈，最后一圈从赛线接到起停位。从赛线上的其他位置起跑时，首次通过计圈线开始计时，随后才记录完整圈。

拟合赛线的速度在起跑前按曲率和纵向加减速能力计算。行驶时用左右转向标定把舵量换成曲率，再检查当时可验证的制动弧。调速表的 `line_limits` 可保存同一条赛线上需要减速的区段。每段依次给出起始里程、结束里程和目标速度，单位为毫米和 cnt/s。包含这些区段的调速表同时保存对应文件的 `line_sha256`。

对照调速时，用 `--benchmark fixed --speed 530 --line open-line.npz` 沿拟合线测基准。候选用 `--benchmark rolling --reference <基准运行目录> --speed-calibration <候选调速表>`，从基准归档载入同一份起始地图和赛线。比较运行目录分别保留自己的输出地图。两次运行省略 `--execute` 时只做起步预检。

使用 `python3 /root/cvpilot/course_benchmark.py <基准运行目录> --compare <候选运行目录>` 比较圈时。附加 `--promote <使用中的调速表>` 时，程序在同车同图同线的连续三圈实测中验证加速收益，核对首次使用和本次改动的速度档，再更新调速表。已有调速表时，用正在使用的版本作基准，旧表在同目录保存为 `.previous`。

报告按每圈起止时刻的编码器计数计算 `lap_average_cnt_s`。超过 3000 cnt/s 的档位只供使用拟合赛线的实测调速表，仍需满足底盘限值和可验证的制动距离。

`python3 /root/cvpilot/lidar_nav.py --return-to-start` 从当前保存的车位预检回位路径。加 `--execute` 后，车辆沿通过实时净空检查的路径回到起停位。预检发现必须绕场一圈时，回位结束并报告原因。

## 驾驶命令

WebUI、ROS 和命令行最终都会发到板端 socket：

```text
/run/a733-chassis.sock
```

常用命令：

```text
state
stop
drive <steering> <rate|pwm> <target> [deadline_monotonic_ns]
motor_pwm -255..255
steering -1.0..1.0
target_encoder_rate <signed cnt/s>
zero_odom
```

`motor_pwm` 是开环电机 PWM。数值范围是 `-255..255`，正负号表示方向，绝对值表示输出强度。日常驾驶优先使用 `target_encoder_rate`，死区扫描会临时使用 `motor_pwm`。

`target_encoder_rate` 是闭环速度目标，单位是 signed `cnt/s`。例如 `800` 表示正向 800 counts/s，`-800` 表示反向 800 counts/s。日常速度驾驶使用这个命令。

停车时发速度目标 `0`、开环 PWM `0` 或 `stop`。DRV8871 在行驶后短刹 900 ms，然后自动待机。重复发 0 沿用首次计时，新运动指令立即接管。目标仍为非零时，PID 可暂时收掉驱动输出并继续跟速。两路电平见[底盘接线说明](chassis-hardware-gpio.md#电机-pwm)。

`steering` 是转向命令，范围 `-1.0..1.0`。`chassisd` 会应用 `steering_gamma` 和 `steering_direction_revert`，再写入内核 `steer -255..255`。舵机机械限位在内核执行。

`zero_odom` 会把当前编码器计数作为新的里程零点，内核 `count` 继续累计。

`[safety] control_timeout_ms` 默认 250 ms。发送方持续驾驶时须在窗口内续发有效运动命令。单轴命令只刷新本轴，任何非中立轴到期都停车。读取状态和底盘 PID 写入不续期。`stop` 会清掉速度闭环、回中并结束限时 beep。内核还有单独的 `[safety] command_timeout_ms`，用于保护底盘进程停写。

`drive` 可带同板 `CLOCK_MONOTONIC` 的绝对纳秒期限，过期后返回 `err expired_drive` 并停车。回执字段 `drive_applied_monotonic_ns` 和 `drive_applied_output` 标出本条命令最后一次成功的 sysfs 写入，输出类型为 `steer`、`motor` 或 `stop`。

## PID 设置

速度控制围绕一件事工作：

```text
目标 cnt/s - 实测 cnt/s
```

`chassisd` 每个服务周期读取编码器 `count`，按两次采样的实际单调时钟间隔计算 `measured_encoder_rate`。

```text
measured_encoder_rate = (count_now - count_prev) / elapsed_seconds
```

默认 `service.hz = 50`，所以 `count`、实测 `cnt/s`、PID 和 WebUI 状态请求都按 50 Hz 走。这里不做滑动平均，页面看到的是 MCU 主循环风格的原始速度值。

PID 参数只在 ini 里维护：

```text
/root/config/chassis.ini
```

对应段落：

```ini
[drive.pid]
feedforward_pwm = 42.0
kp = 0.01
ki = 0.0
kd = 0.0
forward_count_sign = 1
reverse_count_sign = -1
forward_deadband_pwm = 43
reverse_deadband_pwm = 41
max_pwm = 255
```

字段含义：

| 字段 | 含义 |
|---|---|
| `feedforward_pwm` | PID 输出的起始 PWM |
| `kp/ki/kd` | PID 参数 |
| `forward_count_sign/reverse_count_sign` | 正反方向的编码器计数符号，取 `1` 或 `-1` |
| `forward_deadband_pwm/reverse_deadband_pwm` | 正反方向起步 PWM |
| `max_pwm` | 闭环速度控制允许的最大 PWM |

WebUI 的 PID 面板可以保存 `feedforward_pwm/kp/ki/kd`。保存动作直接写入 `/root/config/chassis.ini`，随后让正在运行的 `chassisd` 执行 `reload_config`。如果当前正在定速且目标仍在允许范围内，控制会继续跑并使用新参数。死区扫描只用于找到起步 PWM，保存后写入同一个 `[drive.pid]` 段。速度是否好用，直接看目标 `cnt/s`、实测 `cnt/s` 和实时 PWM。

同方向调整目标速度时，`chassisd` 沿用 PID 积分和当前输出。速度指令归零时立即执行停车短刹。

轮径、轮距、每毫米计数和真实米每秒换算放在 ROS/运动测量层。`chassisd` 的速度目标保持为 `cnt/s`。

## ROS 使用

ROS adapter 是可选控制方式。它连接同一个 `/run/a733-chassis.sock`，把 topic 转成底盘命令。

常用话题：

```text
a733/steering             std_msgs/msg/Float32  -1.0..1.0
a733/motor_pwm            std_msgs/msg/Float32  -255..255
a733/target_encoder_rate  std_msgs/msg/Float32  signed counts/s
a733/service_state        std_msgs/msg/String   JSON 状态
```

示例：

```powershell
ros2 topic pub --once /a733/steering std_msgs/msg/Float32 "{data: 0.0}"
ros2 topic pub --rate 20 /a733/target_encoder_rate std_msgs/msg/Float32 "{data: 500.0}"
ros2 topic pub --once /a733/target_encoder_rate std_msgs/msg/Float32 "{data: 0.0}"
```

`cmd_vel`、里程计和 `ros2_control` 等物理单位接口，等轮径、轮距、每毫米计数和转向几何测完后再接入。

## 服务检查

底盘服务由 systemd 启动：

```text
a733-chassis.service
a733-chassis-ws.service
```

`a733-chassis.service` 运行：

```text
/root/src/chassisd/chassisd --config /root/config/chassis.ini --socket /run/a733-chassis.sock
```

`a733-chassis-ws.service` 运行 WebUI 和 WebSocket：

```text
/usr/bin/python3 /root/a733_chassis_ws.py --host 0.0.0.0 --port 8766 --socket /run/a733-chassis.sock --static /root/webui
```

常用检查命令：

```powershell
python tools/opi.py chassisd-state
python tools/opi.py chassisd-stop
python tools/opi.py chassis-ws-state
```

正常停车状态应看到电机 PWM 为 0、目标速度为 0，页面不再显示运动输出。

## 配置文件

本机默认配置：

```text
config/chassis.ini
```

板端运行配置：

```text
/root/config/chassis.ini
```

`deploy` 使用本机 `config/chassis.ini` 定义的针脚、PWM 通道和 GPIO line。其余字段按本机模板保留板端同名的值，合并结果同步到两边。永久改线时，编辑本机配置后再部署。

`config/chassis.ini` 是可编辑配置。板端安装脚本只从这个文件生成内核模块参数和 PWM overlay；WebUI 改的也是板端这份 ini。

`config/chassis.ini` 分成这些段：

| 段 | 主要配置 | 生效方式 |
|---|---|---|
| `[service]` | `hz` | `chassisd reload_config` |
| `[safety]` | `command_timeout_ms` | 板端脚本重载内核模块 |
| `[pwm.steering]` | pin/channel/hz/us、左右行程、gamma、方向 | gamma/方向由 `chassisd reload_config` 生效；us/行程重载内核模块；channel/hz 改 overlay 后重启板子 |
| `[pwm.motor]` | forward/reverse pin、channel、hz | 改 overlay 后重启板子 |
| `[encoder]` | A/B、pin27、GPIO line、每圈计数记录 | GPIO 改动重载内核模块 |
| `[drive.pid]` | 前馈、PID、正反死区、最大 PWM、正反计数符号 | `chassisd reload_config` |
| `[odometry]` | `counts_per_mm` | `chassisd reload_config` |
| `[motion]` | 轮半径、轮距等测量记录 | 当前底盘服务不使用，给 ROS/运动测量层使用 |

ini 编辑器只开放当前服务支持的少数项。页面保存后会提示处理方式：

| 页面提示 | 处理方式 |
|---|---|
| 运行时生效 | 写入 ini 后调用 `reload_config` |
| 重载内核 | 写入 ini 后运行 `/root/install_chassis_service.sh`，重新生成模块参数并重载模块 |
| 重启板子 | overlay 变了，重启后再运行 `python tools/opi.py deploy --install-chassis` |

页面可改的 ini 项：

```text
service.hz
safety.command_timeout_ms
pwm.steering.center_us
pwm.steering.steering_left_limit
pwm.steering.steering_right_limit
pwm.steering.steering_gamma
pwm.steering.steering_direction_revert
drive.pid.feedforward_pwm
drive.pid.kp
drive.pid.ki
drive.pid.kd
drive.pid.forward_count_sign
drive.pid.reverse_count_sign
drive.pid.forward_deadband_pwm
drive.pid.reverse_deadband_pwm
drive.pid.max_pwm
odometry.counts_per_mm
```

## 二开从这里开始

先按这个顺序看文件：

| 要改的事 | 先看 |
|---|---|
| 页面交互、WASD、调试器 | `webui/index.html` |
| 浏览器命令、ini 白名单 | `tools/a733_chassis_ws.py` |
| 速度控制、socket 命令、状态输出 | `chassisd/` |
| ROS topic 适配 | `ros2/a733_chassis/a733_chassis_node.py` |
| 电机正反两路 PWM、舵机行程、无命令停车 | `kernel/a733_chassis_pwm/` |
| 编码器 A/B、pin27、计数状态 | `kernel/a733_chassis_counter/` |
| 部署和板端同步 | `tools/opi.py`、`tools/install_chassis_service.sh` |

改完先跑本机检查：

```powershell
python tools/opi.py --help
python tools/a733_chassis_ws.py --self-check
python -m py_compile tools/opi.py tools/a733_chassis_ws.py
```

涉及 C++ 或内核模块时，再部署到板端检查：

```powershell
python tools/opi.py deploy
python tools/opi.py chassisd-state
python tools/opi.py chassis-ws-state
```

## 相关文档

- [底盘接线和硬件检查](chassis-hardware-gpio.md)：排针、GPIO line、PWM channel 和底盘内核模块参数。
- [板端相机和视频](vision-subsystem.md)：相机、MediaMTX、WebRTC 和视觉处理。
