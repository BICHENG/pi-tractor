# 板端相机和视频说明书

## 用途

A733 板端相机服务把 USB 摄像头画面发布给 WebUI、RTSP 客户端和板端算法。打开 WebUI 后，控制页的视频区域会显示 MediaMTX 的 WebRTC 画面；算法从 `/run/a733-camera/` 读取最新 YV12 帧。

相机服务负责 `/dev/video0`、视频编码和视频发布。视觉驾驶收不到新鲜帧时主动归零，底盘另有运动超时。人工遥控仍然可用。

## 快速开始

新板默认部署先用仓库根目录的一条命令：

```powershell
python tools/opi.py deploy
```

从仓库根目录的 `board_ip.example.py` 复制一份 `board_ip.py`，在 `BOARDS` 中填板子地址。`deploy` 会处理列表中的板子，其他命令默认使用第一台。

这条命令会同步文件，并按文件变化安装或更新相机、底盘和 WebUI。相机部分会同步 `a733-camera-stream`、MediaMTX 配置、环境文件和 `cvpilot`，安装所需视频组件与 Python OpenCV/Numpy，并启动 `mediamtx.service` 和 `a733-cvpilot.service`。

需要强制重装相机服务时使用：

```powershell
python tools/opi.py deploy --install-camera --device /dev/video0 --size 640x480 --fps 30
```

安装完成后，先看整体状态：

```powershell
python tools/opi.py camera-status
```

正常状态包含：

```text
mediamtx=active
cvpilot=active
camera=active
webrtc_page=ok
bev_page=ok
codec_name=h264
rtsp=ok
camera_frame=/run/a733-camera/frame-*.yv12 bytes=460800
```

## 看画面

WebUI 地址：

```text
http://<板子IP>:8766/
```

WebUI 的视频区域嵌入同一台板子的 WebRTC 页面：

```text
http://<板子IP>:8889/camera/
```

RTSP 地址：

```text
rtsp://<板子IP>:8554/camera
```

从 `http://<板子IP>:8766/` 打开 WebUI 时，视频来自同一主机的 `:8889/camera/`。

## 转码和发布

相机发布由 `mediamtx.service` 管理。MediaMTX 启动后，会按 `systemd/mediamtx.yml` 的 camera path 执行：

```text
/usr/local/bin/a733-camera-stream
```

`a733-camera-stream` 对应仓库文件：

```text
tools/a733_camera_stream.sh
```

默认链路：

```text
USB MJPG -> omxmjpegvideodec -> YV12 -> tee -> 帧文件供 BEV 读取
                                         -> videoflip (90° 顺时针) -> omxh264videoenc -> MediaMTX -> WebRTC/RTSP
```

`omxmjpegvideodec` 和 `omxh264videoenc` 分别负责硬件解码和 H.264 编码。BEV 按相机原始尺寸读取 YV12 帧文件，沿用相应的标定坐标。发布分支使用 `videoflip` 顺时针旋转 90° 后再编码，默认 `640x480` 采集对应 `480x640` 的 WebRTC 和 RTSP 预览。编码积压时，单帧队列用新帧替换等待中的旧帧。服务启动时会检查预览管线。

发布对象：

| 对象 | 地址或文件 | 用途 |
|---|---|---|
| WebRTC | `http://<板子IP>:8889/camera/` | 浏览器实时画面 |
| RTSP | `rtsp://<板子IP>:8554/camera` | VLC、GStreamer、调试工具 |
| YV12 帧 | `/run/a733-camera/frame-*.yv12` | 板端算法输入 |
| 状态文件 | `/run/a733-camera/state.json` | 分辨率、帧大小、编码器和地址 |

## 算法帧文件

相机服务会把最新帧发布到：

```text
/run/a733-camera/state.json
/run/a733-camera/frame-%05d.yv12
```

`state.json` 描述当前帧格式：

```json
{
  "device": "/dev/video0",
  "width": 640,
  "height": 480,
  "fps": 30,
  "raw_format": "YV12",
  "frame_bytes": 460800,
  "latest_pattern": "/run/a733-camera/frame-%05d.yv12",
  "rtsp": "rtsp://127.0.0.1:8554/camera",
  "webrtc": "http://127.0.0.1:8889/camera/",
  "mjpeg_decoder": "omxmjpegvideodec",
  "h264_encoder": "omxh264videoenc"
}
```

`cvpilot` 追踪相机服务的发布世代和帧号，对最新、完整的 YV12 只转换和决策一次。30 fps 下，以文件修改时间估计发布时刻，动作窗口为 100 ms。从相机读不到新帧、帧已经过期或处理超过窗口时，视觉驾驶归零。同机发送的非零动作携带单调时钟期限，底盘在写输出前再次检查。 半自动速度也要求网页持续更新，250 ms 未收到新速度就归零并清除当前避障动作。

`640x480` 的 YV12 单帧大小是 `460800` 字节。

算法需要展示 BEV 判断结果时，输出第二路视频流：

```text
rtsp://127.0.0.1:8554/bev
http://<板子IP>:8889/bev/
```

`cvpilot` 将最新诊断帧交给独立预览线程。该线程选择预览视图、生成叠加和预览 YV12，并写入 `/dev/shm/a733-bev-frame`，并把格式写到 `/run/a733-bev/state.json`。MediaMTX 的 `bev` path 会启动 `a733-bev-stream`；它读取共享内存，硬件编码成 H.264 后推到 MediaMTX。

算法叠加数据走独立 WebSocket：

```text
ws://<板子IP>:8767/ws
```

这条连接只包含矩形、曲线、信标、转向信号和当前状态。WebUI 显示 `camera` 原画和 `bev` BEV 两路 WebRTC；canvas 只叠在 BEV 画面上。算法进程不再弹 OpenCV 窗口。

## 试车记录与离线回放

`a733-cvpilot.service` 支持 `A733_RECORD_DIR=/path/to/new-run`。每次指定一个尚未创建的目录。直接启动同一个入口时也可传 `--record /path/to/new-run`。正常停止服务会写入汇总。

| 文件 | 内容 |
|---|---|
| `session.json` | 格式版本、方向、初始配置、代码哈希和运行库版本 |
| `trace.jsonl` 和编号 PNG | 无损 BGR 输入、相机帧号、改参和停车事件、动作、底盘回执 |
| `summary.json` | 记录完整性、每帧进程 CPU 时间和发布到输出的时延样本 |

从项目目录运行 `python -m cvpilot.bev_segmentation --replay <试车记录目录>`。回放使用现行驾驶代码、记录中的时间和配置，执行器只计算命令。它报告一致的决策数、过期帧数和首条差异。记录队列满时允许控制继续，整份记录会标为不完整，回放退出码为非零。

`publication_to_output_p95_ms` 用帧文件修改时间估计发布点，用同板 `chassisd` 最后一笔成功的 sysfs 写入作为终点。闭环速度目标不变时，终点通常是舵机写入。录制时的 CPU 汇总包含压缩及写盘线程。比较真正曝光到输出的 p95 需要在同一块 A733 上另取同步的曝光和执行信号，CPU 对照应使用相同录制和预览条件。

## 视觉调参

视觉算法配置文件：

```text
仓库：cvpilot/cvpilot_config.json
板端：/root/cvpilot/cvpilot_config.json
```

WebUI 的“视觉”页从 `ws://<板子IP>:8767/ws` 读取配置。页面不维护视觉字段清单，只按配置文件里的 `_ui` 元数据生成控件。要新增一个可调参数，先把参数放进 `cvpilot_config.json`，再在 `_ui` 里加入同名 dotted key、分组、标签和控件类型。

通信只有两条命令：

```json
{"config_get": true}
{"config_save": {"profiles.cw.processor.far_mask_ratio": 0.52}}
```

`config_save` 成功后，`cvpilot` 会保存 JSON 并立刻更新运行中的处理器、HSV、信标阈值、车道 ROI、曲线参数和驾驶参数。WebUI 的 `视觉` 页里有 `CW BEV` 和 `CCW BEV` 两个标签页；AUX 短按进入 CW 时使用 CW BEV 参数，长按进入 CCW 时使用 CCW BEV 参数。下一帧按当前方向的参数计算 BEV 画面、叠加线框和控制输出。`profiles.<cw/ccw>.processor.natural_bev_top_pinch` 调整远处展开程度，`0` 表示关闭；它只在处理器初始化或热更新时组合 remap 表，运行时仍只做一次 `cv2.remap`。

BEV 画面上方可以切换 `BEV / 饱和 / Sobel / 道路遮罩`。调 `sat_dilate_kernel_size` 时先看 `饱和`，确认彩色高饱和区域的扩张范围；再切到 `道路遮罩` 看最终可行驶区域。这个切换只改变 WebRTC 画面，控制和识别仍使用原始 BEV 和原始 mask。

BEV 画面会直接画出参与判断的区域：

| 画面名字 | 用途 | 主要参数 |
|---|---|---|
| 远端遮罩 | 远处 BEV 区域不参与道路判断 | `profiles.<cw/ccw>.processor.far_mask_ratio` |
| 近端遮罩 | 车头附近 BEV 区域不参与道路判断 | `profiles.<cw/ccw>.processor.near_mask_ratio` |
| 边框遮罩 | BEV 边缘不参与道路判断 | `profiles.<cw/ccw>.processor.border_thickness_px` |
| 减速区 | 统计障碍密度，降低或归零自动油门，可选择触发倒车 | `profiles.<cw/ccw>.decel_zone_y_start/end`、`decel_warn_thresh`、`decel_avoid_thresh`、`emergency.decel_reverse_enabled` |
| 底部避障区 | 信标进入底部中心区域后可选择触发倒车 | `emergency.beacon_bottom_limit`、`emergency.beacon_center_width`、`emergency.beacon_bottom_reverse_enabled` |
| 信标判断区 | 信标在这段纵向区域内才检查水平距离 | `profiles.<cw/ccw>.decel_zone_y_start/end` |
| 信标容许距离 | 信标离目标曲线允许的水平范围，超出后该信标不参与转向，可选择触发倒车 | `profiles.<cw/ccw>.beacon_avoid_h_dist_thresh`、`emergency.beacon_out_reverse_enabled` |
| 车道区 | 统计车道侧边密度，生成车道转向量 | `profiles.<cw/ccw>.lane_roi_w_ratio`、`lane_roi_h_ratio`、`lane_density_low/high` |
| 目标曲线 | 红/绿信标应贴近的目标位置 | `profiles.<cw/ccw>.strategies.<RED/GREEN>.*` |

曲线里的 `gain_y_start` 和 `gain_y_end` 只控制转向增益从 0 增长到满值的纵向区间，不控制红/绿信标检测范围。信标是否被检测由 HSV、最小面积、实心阈值和长宽比决定。

倒车动作由三个开关控制：`emergency.decel_reverse_enabled`、`emergency.beacon_bottom_reverse_enabled`、`emergency.beacon_out_reverse_enabled`。当前默认都为 `false`，所以避障结果只影响油门、转向和画面提示，不会自动后退。

当前可直接在 WebUI 修改的对象包括：

| 分组 | 内容 |
|---|---|
| 驾驶 | 底盘 WebSocket、自动速度、避障制动和后退参数 |
| 车道 | CW/CCW 的 ROI、极性、车道权重和密度阈值 |
| 信标 | 信标权重、信标容许距离、减速区和阈值 |
| 曲线 | 红绿信标目标曲线、gamma、权重和限幅 |
| 识别 | 红绿 HSV、最小面积、实心阈值和长宽比 |
| CW/CCW BEV | 输入尺寸、BEV 尺寸、透视四点、遮罩、边框、核尺寸、亮度和边缘阈值 |

部署时，`cvpilot` 代码文件按 hash 同步；`cvpilot_config.json` 单独处理：本机新就上传，板端新就把板端运行值合并回本机，并用仓库里的新字段和 `_ui` 补齐后同步回板端；时间相同但内容不同就以本机文件为准。这样 WebUI 在板端热调出的参数不会被普通部署覆盖，新版本新增参数也会出现在页面里。

BEV 当前由 Python/OpenCV 处理。推流进程和算法进程分开，硬件编码器异常时由 MediaMTX 重启推流进程，不影响 `cvpilot` 继续控制和继续写最新帧。

## 内存和性能边界

当前算法输入使用 `/run/a733-camera/frame-*.yv12`。`/run` 通常在内存里，路径短，调试简单；它不是 DMA 级零拷贝。`cvpilot` 读取最新 YV12 帧后，需要转成 BGR 给 OpenCV。

BEV 输出使用 `/dev/shm/a733-bev-frame`。共享内存前 8 字节是递增序号，后面是 YV12 帧数据；`/run/a733-bev/state.json` 写明宽高、帧率、帧大小和共享内存路径。这样避免文件轮询，也让 MediaMTX 像管理 camera 一样管理 BEV 推流。

## 本地调试

板端不用运行本节命令。本机没有 MediaMTX 时，页面视频区域没有画面，但算法叠加数据仍可通过 `ws://127.0.0.1:8767/ws` 验证。

本地仿真用两条命令：

```powershell
python cvpilot/sim.py
python cvpilot/bev_segmentation.py --camera-state .cache/cvpilot-sim/state.json
```

然后打开第一条命令输出的 `webui=` 地址。

## 板端 BEV 服务

`cvpilot` 默认作为 systemd 服务运行。服务启动后保持 CW 半自动状态：算法会计算 BEV、发布叠加数据和等待控制命令，但不会自己给出目标速度。AUX 短按进入 CW 自动，长按进入 CCW 自动；按钮按住超过 3 秒会执行 reset；光感计数达到配置值后等待 `sensor_stop_delay_ms` 再执行 reset：回到半自动并清零输出。

```powershell
@'
systemctl status a733-cvpilot --no-pager
curl -fsS http://127.0.0.1:8889/bev/ >/dev/null && echo bev_webrtc=ok
'@ | python tools/opi.py remote
```

浏览器打开：

```text
http://<板子IP>:8889/bev/
```

需要重启算法服务时：

```powershell
@'
systemctl restart a733-cvpilot
journalctl -u a733-cvpilot -n 80 --no-pager
'@ | python tools/opi.py remote
```

## 配置文件

相机运行参数在板端：

```text
/etc/a733-camera.env
```

默认内容：

```ini
CAMERA_DEVICE=/dev/video0
CAMERA_SIZE=640x480
CAMERA_FPS=30
CAMERA_STATE_DIR=/run/a733-camera
# 可选；WebUI 修改相机参数后会写入这一行
CAMERA_CONTROLS=brightness=-20,contrast=24,gamma=140
```

仓库里的对应模板是：

```text
systemd/a733-camera.env
```

服务和配置文件：

| 文件 | 板端安装位置 | 说明 |
|---|---|---|
| `systemd/mediamtx.service` | `/etc/systemd/system/mediamtx.service` | MediaMTX systemd 服务 |
| `systemd/mediamtx.yml` | `/etc/mediamtx.yml` | RTSP/WebRTC 端口和 camera path |
| `systemd/a733-cvpilot.service` | `/etc/systemd/system/a733-cvpilot.service` | BEV 算法和叠加数据服务 |
| `tools/a733_camera_stream.sh` | `/usr/local/bin/a733-camera-stream` | 摄像头采集、YV12 帧文件和 RTSP 推流 |
| `systemd/a733-camera.env` | `/etc/a733-camera.env` | 摄像头设备、分辨率、帧率和状态目录 |

WebUI 的“视觉”页可以直接修改相机 UVC 参数，例如亮度、对比度、gamma、增益和曝光。保存后立即调用 `v4l2-ctl` 作用到 `/dev/video0`，并写入 `/etc/a733-camera.env` 的 `CAMERA_CONTROLS`，相机推流服务重启后会继续应用。

MediaMTX 的 camera path 会启动 `a733-camera-stream` 并在退出后自动重启；BEV path 同样启动 `a733-bev-stream`：

```yaml
paths:
  camera:
    source: publisher
    runOnInit: /usr/local/bin/a733-camera-stream
    runOnInitRestart: yes
  bev:
    source: publisher
    runOnInit: /usr/local/bin/a733-bev-stream
    runOnInitRestart: yes
```

## 状态检查

日常检查优先使用：

```powershell
python tools/opi.py camera-status
```

它会检查 MediaMTX、camera producer、WebRTC 页面、RTSP H.264、`state.json` 和最新 YV12 帧。

板端直接检查：

```powershell
@'
systemctl status mediamtx --no-pager
curl -fsS --max-time 3 http://127.0.0.1:8889/camera/ >/dev/null && echo webrtc_page=ok
cat /run/a733-camera/state.json
latest=$(ls -t /run/a733-camera/frame-*.yv12 2>/dev/null | head -1)
[ -n "$latest" ] && stat -c 'camera_frame=%n bytes=%s' "$latest"
gst-launch-1.0 -q rtspsrc location=rtsp://127.0.0.1:8554/camera protocols=tcp timeout=3000000 ! \
  application/x-rtp,media=video,encoding-name=H264 ! rtph264depay ! fakesink num-buffers=1 sync=false && echo rtsp_h264=ok
'@ | python tools/opi.py remote
```

硬件加速判断放在这两处看：

```powershell
@'
cat /run/a733-camera/state.json
gst-inspect-1.0 omxmjpegvideodec | sed -n '1,20p'
gst-inspect-1.0 omxh264videoenc | sed -n '1,40p'
journalctl -u mediamtx -n 80 --no-pager | grep -E 'path camera|stream is available|H264|ERR|WAR' || true
'@ | python tools/opi.py remote
```

正常状态里，`state.json` 会显示：

```json
"mjpeg_decoder":"omxmjpegvideodec"
"h264_encoder":"omxh264videoenc"
```

MediaMTX 日志里能看到 camera path 上线，RTSP 检查返回 `rtsp_h264=ok`。

## 常见问题

### WebUI 没有画面

先运行：

```powershell
python tools/opi.py camera-status
```

如果 `mediamtx=inactive`，查看服务：

```powershell
@'
systemctl status mediamtx --no-pager
journalctl -u mediamtx -n 80 --no-pager
'@ | python tools/opi.py remote
```

MediaMTX v1.19.2 默认会启动 MoQ。若日志出现 `failed to find any PEM data in certificate input`，MoQ 的证书错误会让视频服务退出。项目的 systemd 服务设置 `MTX_MOQ=false`，相机继续使用 WebRTC 和 RTSP。[MediaMTX v1.19.2 配置](https://github.com/bluenviron/mediamtx/blob/v1.19.2/mediamtx.yml)

如果 `webrtc_page=fail`，检查浏览器能否打开：

```text
http://<板子IP>:8889/camera/
```

如果 `mediamtx=active`、`cvpilot=active`，但同时出现 `camera=inactive`、`rtsp=fail`、`camera_state=missing`，先按下面的设备检查走；这通常表示系统没有枚举到 USB 摄像头。

### 摄像头设备没有出现

运行：

```powershell
python tools/opi.py camera-probe
```

关注 `/dev/video0` 是否存在，以及设备是否列出 MJPG `640x480@30`。

### RTSP 没有 H.264 流

运行：

```powershell
@'
gst-inspect-1.0 omxmjpegvideodec >/dev/null && echo mjpeg_decoder=ok
gst-inspect-1.0 omxh264videoenc >/dev/null && echo h264_encoder=ok
gst-launch-1.0 -q rtspsrc location=rtsp://127.0.0.1:8554/camera protocols=tcp timeout=3000000 ! \
  application/x-rtp,media=video,encoding-name=H264 ! rtph264depay ! fakesink num-buffers=1 sync=false && echo rtsp_h264=ok
'@ | python tools/opi.py remote
```

`a733-camera-stream` 的当前部署使用 `omxh264videoenc`。硬件编码器不可用时，服务会在启动或预检阶段报错。

### 算法拿不到帧

先看状态文件和最新帧：

```powershell
@'
cat /run/a733-camera/state.json
ls -lh /run/a733-camera/frame-*.yv12 2>/dev/null | tail
'@ | python tools/opi.py remote
```

`640x480` 的帧文件应为 `460800` 字节。文件持续更新时，算法从最新 `frame-*.yv12` 读取即可。

### 修改分辨率或帧率

用部署命令重新写入 `/etc/a733-camera.env` 并重启服务：

```powershell
python tools/opi.py deploy --install-camera --device /dev/video0 --size 640x480 --fps 30
```

修改后用 `camera-status` 确认 `camera_state` 里的 `width`、`height`、`fps` 和帧大小。

## 相关文档

- [README](../README.md)：整板快速开始和 WebUI 地址。
- [底盘使用说明](chassis-subsystem.md)：底盘服务说明。
- [底盘接线和硬件检查](chassis-hardware-gpio.md)：底盘硬件接线和 GPIO/PWM 配置。
