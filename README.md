# pi-tractor

A733 真车原型的驾驶软件、板端部署和试车回放。

板端支持 Orange Pi Zero 3W 的 Armbian Ubuntu 26.04 LTS arm64 镜像和厂商 Jammy 镜像。Armbian 使用板卡的 `6.6.98-vendor-sun60iw2` 内核及配套头文件。需要远程组网时，按 [Tailscale 官方 Ubuntu 26.04 安装说明](https://pkgs.tailscale.com/stable/#ubuntu-resolute) 安装并登录。

把 `board_ip.example.py` 复制为 `board_ip.py`，在 `BOARDS` 中填写板子地址。`deploy` 会处理列表中的板子，其他命令默认使用第一台，也可用 `OPI_HOST` 临时指定。板子列表为空时，`deploy` 使用 `OPI_HOST`。SSH 默认使用 OpenSSH 的配置，也可在本机填写 `SSH_KEY` 或通过 `OPI_KEY` 指定密钥文件。

## 在局域网里找板子

让电脑和板子连到同一个局域网，用新版 Chrome 或 Edge 打开 [局域网找板子](https://bicheng.github.io/pi-tractor/)。填电脑或板子的局域网 IPv4 地址，也可以填网段，例如 `192.168.1.0/24`。点击 **开始搜索**，浏览器询问时允许访问本地网络。找到后，点击 **打开控制页**。网页直接访问板子的 Pi Tractor 识别接口，搜索地址和结果留在本机。

刚刷机、只开 SSH 的板子，可在 Windows 或 Linux 的仓库目录运行 `python tools/find_board.py`。已知上次的 IP 或网卡 MAC 时，可用 `--ip` 或 `--mac` 核对结果。

## 快速开始

板子刚上电或刚恢复网络时，先在仓库目录按这个顺序确认：

```powershell
python tools/opi.py deploy
python tools/opi.py chassisd-stop
python tools/opi.py chassisd-state
python tools/opi.py chassis-ws-state
python tools/opi.py camera-status
```

`deploy` 会比较本机和板端文件哈希，只上传变了的文件，并重装受影响的服务。ROS 适配器需要先安装 [ROS 运行环境](ros2/a733_chassis/README.md#运行)。可以指定要重装的服务。

```powershell
python tools/opi.py deploy --install-camera
python tools/opi.py deploy --install-chassis
python tools/opi.py deploy --install-ros
```

部署使用本机 `config/chassis.ini` 的针脚、PWM 通道和 GPIO line。其余同名字段沿用板端的值，合并结果同步到两边。
底盘的内核参数和 PWM overlay 由板端安装脚本从 `/root/config/chassis.ini` 生成。
如果 `deploy` 输出 `a733_chassis_pwm_overlay=needs_reboot`，先重启板子，再运行
`python tools/opi.py deploy --install-chassis`。

打开控制页面：

```text
http://<板子IP>:8766/
```

第一次驾驶前让车轮架空。页面连接成功后，打开控制开关，用 `W/A/S/D`
驾驶，用急停停车。默认速度按钮是 `100/500/1000 cnt/s`。

## 配置板载 Wi‑Fi

板端使用 Netplan 和 systemd-networkd 时，`deploy` 会安装 Wi-Fi 页面和 USB 热插拔规则。只更新配网组件时，运行 `python tools/opi.py deploy --install-wifi`。

### 插入 USB 网卡配网

插入支持 2.4 GHz AP 模式的 USB 无线网卡。板子会开启一个名为 `PiTractor-Setup-XXXXXX` 的热点，板载 `wlan0` 仍用于连接普通 Wi‑Fi。每台板子的密码在第一次启动热点时随机生成，板端物理控制台会显示热点名和密码。也可以用已授权的 root 账号读取 `/var/lib/a733-wifi/ap-key`。

用这份密码加入热点。保持连接并打开 [板端 Wi-Fi 页面](http://192.168.77.1/)，用户名填 `setup`，密码填同一个热点密码。热点用于本地配网，不提供 Internet。拔出 USB 网卡即关闭热点。

### 通过 SSH 配网

在电脑上用板子的 root SSH 账号开启隧道，再打开 [本机 Wi‑Fi 页面](http://127.0.0.1:8768/)。

```powershell
ssh -N -o ExitOnForwardFailure=yes -L 127.0.0.1:8768:/run/a733-wifi/http.sock root@<板子IP>
```

页面显示 `wlan0` 的连接和已保存网络。可以扫描附近网络，也可手动输入名称。支持开放网络、WPA/WPA2 个人网络和隐藏 SSID。

保存时，Netplan 会先验证新配置。页面将配置写入板端 `/etc/netplan/91-pi-tractor-wifi-ui.yaml`，待下次开机读取。原有 Netplan 文件、无线配置和有线 DHCP 均保留。开机后系统在已保存网络中自动选择。

## 三份说明书

| 说明书 | 内容 |
|---|---|
| [底盘使用说明](docs/chassis-subsystem.md) | WebUI、底盘服务、速度 `cnt/s`、ROS、配置和检查命令 |
| [底盘接线和硬件检查](docs/chassis-hardware-gpio.md) | 舵机、电机驱动、编码器、PIN27、GPIO line 和 PWM channel |
| [板端相机和视频](docs/vision-subsystem.md) | USB 相机、MediaMTX、WebRTC、RTSP 和 `/run/a733-camera` 帧文件 |

## 常用地址

```text
WebUI:  http://<板子IP>:8766/
WebRTC: http://<板子IP>:8889/camera/
BEV:    http://<板子IP>:8889/bev/
RTSP:   rtsp://<板子IP>:8554/camera
WS:     ws://<板子IP>:8766/ws
CV WS:  ws://<板子IP>:8767/ws
```

`BEV` 和 `CV WS` 由 `a733-cvpilot.service` 提供；状态检查见
[板端相机和视频](docs/vision-subsystem.md)。

## 常用命令

```powershell
python tools/opi.py deploy
python tools/opi.py chassisd-state
python tools/opi.py chassisd-stop
python tools/opi.py chassis-ws-state
python tools/opi.py camera-status
```

## 驾驶、回放与验收

```text
USB 相机 → 硬解 YV12 → cvpilot 当前帧 → WebSocket 底盘网关 → chassisd → 内核 PWM
                              ├→ 最新预览 → MediaMTX / WebUI
                              └→ 可选试车记录 → 桌面回放 → 同一个 cvpilot.step()
```

WebUI 和视觉通过网关交接控制权，命令行与 ROS 也通过 `chassisd` 写硬件。
`chassisd` 同时负责超时停车和读取编码器。日常部署及开发统一从 `master` 进行。

在板端给 `a733-cvpilot.service` 设置 `A733_RECORD_DIR`，指定有写权限、有足够空间的全新目录，可录一整次试车。正常停止服务后可把这次的目录拿到桌面回放。记录方式和指标口径见[板端相机和视频](docs/vision-subsystem.md#试车记录与离线回放)。

```powershell
python -m cvpilot.bev_segmentation --replay <试车记录目录>
python tools/qualify_runs.py <基线CSV> <候选CSV>
```

正式验收前锁定相同的一批 100 个试验编号、方向和赛道条件，覆盖 CW、CCW、障碍和停车。每个编号按相同规则跑基线和候选，失败也记录。评分器要求候选至少 95 次无触碰合规完赛，障碍和停车项目要求停入指定区域。两组均达 95% 且候选成功率至少持平后，只比较双方均合规的配对试验。候选中位用时须在该配对集基线的 70% 以内。

### LiDAR 绕圈与回放

从预定停车的直道位置起跑。在板端网页的 LiDAR 场地地图选择「开放测试」或「避障测试」，再点击「开始三圈」。开放测试固定 1000 cnt/s，避障测试使用已启用的调速表，并允许在确认倒车通路后短退。第三圈回起点停稳，运行时也可点击「停车」。各圈用时显示在地图下，运行记录与地图保存在 `/var/lib/pi-tractor/course/`。

在车载板上可运行固定 530 cnt/s 的三圈评测基线：

```bash
PYTHONPATH=/root python3 ~/cvpilot/lidar_nav.py --execute
```

加上 `--speed 1000` 可按固定目标 1000 cnt/s 跑圈。省略 `--execute` 可做驻车预检。有真车标定时，用 `--benchmark rolling` 评测调速。

控制器从车头前方 180° 的扫圈中选择能刹停的前进弧。行驶中记录扫描和轨迹，停车后更新地图。运行报告也记录从直道扫描估算的编码器比例。

```bash
python3 cvpilot/lidar_nav.py --replay <运行目录>/trace.jsonl --output replay-map.npz
python3 cvpilot/course_benchmark.py <运行目录> --compare <候选目录>
```

回放从原始扫圈重新定位和建图。对比要求同一初始地图、底盘配置、起跑方向和圈数，并且两组均完成三圈及以上并在起点停稳。

评测报告的 `corner_response` 按速度和转向方向记录转弯时的实测速率、雷达转角与几何预测转角。测试推头时，用同一个弯道逐档对照。

用 `course_benchmark.py <实测目录> --propose <另一档实测目录>` 从记录生成调速表，试跑时通过 `--speed-calibration` 读取。对照通过后，在 `--compare` 命令中加 `--promote <调速表路径>`，以实车数据决定是否启用候选。替换时会备份现用文件。

## 二开从这里开始

先确认板端能跑：

```powershell
python tools/opi.py deploy
python tools/opi.py chassisd-state
python tools/opi.py camera-status
```

再按要改的对象看文件：

| 要改的事 | 先看 |
|---|---|
| WebUI 按钮、显示、WASD、WebSocket payload | `webui/index.html` |
| 浏览器命令、ini 白名单 | `tools/a733_chassis_ws.py` |
| 底盘 socket 命令、速度控制、状态输出 | `chassisd/` |
| 运行配置 | `config/chassis.ini` |
| 运行记录和离线回放 | `cvpilot/session.py`、`cvpilot/bev_segmentation.py` |
| 真车结果评分 | `tools/qualify_runs.py` |
| ROS topic 适配 | `ros2/a733_chassis/a733_chassis_node.py` |
| GPIO、PWM、encoder 内核模块 | `kernel/` |
| 相机推流、WebRTC、RTSP、算法帧、BEV 推流 | `tools/a733_camera_stream.sh`、`tools/a733_bev_stream.sh`、`systemd/mediamtx.yml`、`cvpilot/` |

改接线、GPIO、PWM、encoder，先看 [底盘接线和硬件检查](docs/chassis-hardware-gpio.md)。
改驾驶、PID、ROS，先看 [底盘使用说明](docs/chassis-subsystem.md)。
改相机、WebRTC、RTSP、算法帧，先看 [板端相机和视频](docs/vision-subsystem.md)。

## 发布和升级 Orange Pi

在 GitHub 的 **Actions → Publish latest Orange Pi release** 选择分支并点击 **Run workflow**。项目使用一个滚动的 [`latest` Release](https://github.com/BICHENG/pi-tractor/releases/tag/latest)，附带应用更新包、安装镜像和 SHA-256 校验文件。首次发布和板端运行环境有变化时会构建新镜像。勾选 `rebuild_image` 可以主动重做镜像。

镜像基于 Orange Pi Zero 3W 的 Armbian Ubuntu 26.04 LTS，预装本次提交的底盘、视频和 Wi‑Fi 配网功能。首次配网时插入支持 AP 模式的 USB 无线网卡。

使用项目镜像的板子每小时检查一次发布。下载通过校验后，应用在下次开机的服务启动前更新。升级包包含 LiDAR 导航和评测代码。Wi‑Fi、底盘标定、视频配置、地图、赛线和实测记录保存在板上。板级驱动、运行环境或配置结构变化需要新镜像。用 `journalctl -u a733-update-check -u a733-update-apply` 查看检查和安装记录。
