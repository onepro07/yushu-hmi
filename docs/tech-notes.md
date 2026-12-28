# 技术原理说明

> 本文在早期技术说明《车机.docx》的基础上，按最终版代码 `src/rdk_car_hmi.py` 校对整理，GPIO 编号、阈值等均以最终代码为准。

## 1. 程序总览

整个车机是「摄像头采集 → 端侧 AI 推理 → 状态判定 → Web HMI 展示 + 蜂鸣器告警」的单体 Python 服务。进程内部按固定节奏驱动一条主循环（约 7.5 fps），对外同时输出 MJPEG 视频流与 JSON 状态接口。所有功能在一个进程内完成，不依赖 ROS / TROS。

```bash
nohup python3 -u /root/rdk_car_hmi.py > /tmp/rdk_car_hmi.log 2>&1 &
```

**运行平台**：D-Robotics RDK X5（旭日 5 SoC，8 核 Cortex-A55 + 10 TOPS BPU，4 GB LPDDR4），RDK OS 3.4.1（Ubuntu 22.04），IMX219 MIPI 摄像头。

## 2. 硬件组成

| 子系统 | 硬件 / 模块 | 在系统里的角色 |
|---|---|---|
| 计算 | RDK X5（CPU 8×A55 + BPU 10 TOPS） | 图像处理、AI 推理、HTTP 服务 |
| 视觉输入 | IMX219 MIPI CSI 摄像头（Sensor → MIPI CSI → SIF → ISP → VSE） | 目标检测、倒车、疲劳、哨兵画面 |
| 报警 | 有源蜂鸣器（GPIO 401，active-low） | 视距 / 疲劳 / 哨兵 / 倒车告警、手动喇叭 |
| 避障 | 双路红外模块（GPIO 399 左后、400 右后） | 后方障碍物检测 |
| 车灯 | LED 车灯（GPIO 402、387） | HMI 开关 |
| 底盘 | L298N + 2×TT 电机（经 `car_control` 模块） | 前进 / 后退 / 转向 / 制动，PWM 调速 |
| 网络 | Wi-Fi 6 / 千兆以太网 | 浏览器访问 `http://<board-ip>:8080` |

**BPU 端侧推理模型与标签**（板端预装）：

| 资源 | 路径 |
|---|---|
| YOLOv5s 模型（672×672，INT8，COCO 80 类） | `/opt/hobot/model/x5/basic/yolov5s_672x672_nv12.bin` |
| COCO 类别标签 | `/app/pydev_demo/09_web_display_camera_sample/coco_classes.names` |

## 3. 软件栈与数据通路

```
┌─────────────── 浏览器 (HMI) ───────────────┐
│ HTML/CSS/JS 单页应用（HMI_HTML 常量）       │
│  • MJPEG 视频流 /video_feed                │
│  • 1s 轮询 /api/car_data + /api/detections │
└────────────────────┬──────────────────────┘
                     │ HTTP :8080
┌────────────────────▼──────────────────────┐
│           Flask 主进程（多线程）             │
│  ┌──────────┐ ┌──────────┐ ┌───────────┐  │
│  │ YOLOv5s  │ │MediaPipe │ │ 单目测距  │  │
│  │  (BPU)   │ │ FaceMesh │ │ bbox/焦距 │  │
│  └────┬─────┘ └────┬─────┘ └─────┬─────┘  │
│       └────────────┴─────────────┘        │
│            主循环 ~7.5 fps                 │
│       NV12→BGR→resize 640×360             │
│       JPEG@Q70 → MJPEG multipart           │
└────────────────────┬──────────────────────┘
                     │ sysfs GPIO
      ┌──────────────┼───────────────┬─────────────┐
      ▼              ▼               ▼             ▼
   蜂鸣器 401     红外 399/400    车灯 402/387   L298N 底盘
```

**数据通路原理**：BPU 走 NV12 直送，CPU 视觉走 OpenCV BGR，全程不重新解码。视频流的瓶颈在 JPEG 编码（软件编码 Q70），所以前视 / 倒车 / 疲劳 / 哨兵页面共享同一条 MJPEG 流，前端通过 `cp`（current page）参数切换 DOM 的 `display`，不新建视频流。

**线程模型**

| 线程 | 职责 |
|---|---|
| 主线程 | Flask 0.0.0.0:8080，处理页面、视频流、JSON、瓦片与底盘指令 |
| `mipi_capture_loop` | 采集 → 推理 → 疲劳检测 → 绘制 → 编码 → 告警逻辑 |
| `Buzzer._loop` | 守护线程，按 200 ms 响 / 300 ms 停驱动蜂鸣器 |
| `run_preload` | 按需启动的后台线程，批量预载地图瓦片 |

## 4. 功能模块详解

### 4.1 主菜单与单页应用（SPA）

所有页面 HTML 都写在 Python 模块级三引号常量 `HMI_HTML` 中，由 Flask `/` 路由返回。前端用 JS 根据 `cp` 切换 DOM 显示，无路由跳转。主菜单为响应式 CSS Grid，入口包括：倒车影像、前视检测、手动泊车、疲劳检测、哨兵模式、车载 MP3、导航、系统设置、车灯开关、关于本机。

### 4.2 前视目标检测

摄像头 NV12 帧经 BPU 直送 YOLOv5s（`hbm_runtime` / `hobot_dnn`），输出 COCO 80 类目标的类别、bbox 与置信度；后处理做反量化、anchor 解码、置信度过滤（0.25）、NMS（0.45），再映射回显示分辨率。检测框、类别名与置信度叠加到 MJPEG 帧上，并通过 `/api/detections` 返回 `{count, objects[], fps}`。

- 目标按类别分组着色：人 `(0,255,0)`、车辆 `(255,0,0)`、障碍物 `(0,0,255)`，其余按 COCO 类别配色。
- 检测结果同时用于视距估算、哨兵人员计数与倒车页警示标签。

### 4.3 倒车影像与红外联动

倒车影像复用同一条 MJPEG 流，页面额外渲染红外避障 overlay：左后（r0）与右后（r3）两块状态块，触发时显示「⚠左」/「⚠右」，顶部 `revWarn` banner 显示 `rear_alarm_text`（左后方 / 右后方 / 后方两侧有障碍）。`/api/rear` 提供当前报警状态。

### 4.4 疲劳驾驶检测

基于 MediaPipe FaceMesh 468 关键点，对 640×360 BGR 帧做人脸检测与网格提取，再用几何比值判断生理状态：

- **EAR**（Eye Aspect Ratio，眼睑纵横比）= 上下眼睑距离 / 眼角水平距离，EAR 越小眼越闭。取左右眼 EAR 平均值，`EAR < 0.21` 判闭眼。
- **MAR**（Mouth Aspect Ratio，嘴部纵横比）= 上下唇距离 / 嘴角水平距离，`MAR > 0.60` 判张口。

**状态机与报警**（`process_fatigue`）

| 机制 | 参数 | 说明 |
|---|---|---|
| 眨眼计数 | 闭眼持续 80–400 ms 记 1 次 blink | 避免把长闭眼算成多次眨眼 |
| 疲劳（drowsy） | 闭眼持续 ≥ 1500 ms | 置 `state=drowsy`、`alarm=True` |
| 打哈欠 | 张口持续 ≥ 800 ms 记 1 次 yawn | 30 s 窗口内 ≥ 3 次触发 `state=yawning`、`alarm=True` |
| PERCLOS | 60 s 滑动窗口 | 闭眼帧占比，写入 `perclos` 字段 |
| 误检防护 | 无人脸时清空瞬时状态 | 保留 blinks / yawns / perclos 历史 |
| 消警确认 | `/api/fatigue/ack` | 关闭蜂鸣器、清 alarm 并标记本轮已确认；驾驶员恢复后清除确认标记，下一轮事件仍会报警 |

阈值（`FATIGUE_EAR_THRESH`、`FATIGUE_MAR_THRESH`）可在 HMI 底部滑块实时调整，无需重启服务。

**已知边界**：MediaPipe 对反光 / 类脸纹理（如冰箱 Logo）可能产生假阳性；摄像头需正对驾驶员脸部，倾斜或过远会 `face=false`。

### 4.5 哨兵模式

- `/api/sentinel?on=1` 开启后 `sentinel_mode=True`，同时暂停疲劳检测（`fatigue_paused`），避免哨兵画面中人员触发误报。
- 前端定时轮询 `/api/detections`，统计 `cls == "人"` 且 `score > 0.3` 的目标数；检测到人时显示红色边框脉冲、告警横幅并驱动蜂鸣器，人员离开且超过冷却时间后恢复。
- `/api/sentinel_buzzer?on=0|1|toggle` 可手动开关哨兵蜂鸣；`toggle` 关闭时立即消音。
- 主循环内同时维护 `sentinel_alarm`，与视距告警一起汇总到蜂鸣器控制逻辑。

### 4.6 视距感知与单目测距

单目 bbox 高度法：透视投影下，已知物体真实高度 `H`、画面像素高度 `h` 与焦距 `f`，则

```
distance_m = (REAL_HEIGHT_M × focal_y_px) / bbox_height_px
```

`REAL_HEIGHT_M = 1.7 m`，`focal_y_px` 默认 778.0，标定后写入 `/root/focal.json`。`DANGER_DISTANCE_M = 0.5 m`，小于该距离置 `vr_alarm_global=True` 驱动蜂鸣器。

**标定接口**：先让一个 1.7 m 身高的人站在已知距离 `X` 米处，调用

```
POST /api/calibrate_focal?distance_m=X&real_h_m=1.7
```

服务读取当前帧中人目标的最大 bbox 高度 `h`，反推 `focal = h × X / 1.7` 并落盘，返回 `focal_y_px`、`bbox_h_px`。无人脸 / 无人目标时返回错误。

### 4.7 蜂鸣器告警

`Buzzer` 类通过 sysfs 操作 GPIO 401：启动时拉 HIGH（静音），`on()` 置位事件，守护线程以 200 ms LOW / 300 ms HIGH 循环鸣响；`off()` 清事件并拉 HIGH。GPIO 写失败会捕获并重试，不让单次 I/O 错误杀死守护线程。告警来源：视距危险、疲劳、哨兵、后方红外、手动喇叭（按住）。

### 4.8 手动泊车（底盘控制）

- 前端虚拟 D-pad 的 `mousedown` / `touchstart` 每 120 ms 发送 `GET /api/car/control?action=forward&speed=60`，`mouseup` / `touchend` 自动发送 `stop`。
- 速度滑块范围 10–100%，对应 PWM 占空比。
- 服务端调用 `car_control.Car` 的 `forward / backward / turn_left / turn_right / stop`；模块缺失时 `_car_available=False`，接口返回 `{"ok": false, "msg": "car control not available"}`，其余功能不受影响。
- 按住式喇叭按钮通过 `_user_buzzer_hold` 与自动告警共用蜂鸣器，松开后恢复自动逻辑。

### 4.9 离线瓦片地图

- 瓦片按 `/userdata/map_tiles/{z}/{x}/{y}.png` 存放，`/tiles/<z>/<x>/<y>.png` 优先读本地，缺失时按 OSM 多源顺序下载并缓存，全部失败返回 204。
- `/api/preload_tiles?zoom=full|quick|street|<z>&scope=city|core` 在后台线程批量预载（默认石家庄市区 `SJZ_BOUNDS` / 核心区 `SJZ_CORE`），`/api/preload_progress` 查询进度，`/api/stop_preload` 中止。
- `/leaflet/<path>` 直出 `/userdata/leaflet` 下的 Leaflet 1.9.4 资源，本地缺失时重定向到 unpkg CDN。
- `/api/geocode?q=` 调用 Photon API 做地点搜索，是少数需要外网的功能之一。

### 4.10 车灯、车载 MP3、系统设置

- **车灯**：`/api/headlight?on=0|1|toggle` 同时控制 GPIO 402 与 387，HIGH 点亮。
- **MP3**：`/api/music_list` 扫描 `/music` 下的 mp3 / wav / flac / ogg / aac；前端用 `<audio>` 播放，支持歌单、上一曲 / 下一曲、进度与音量。
- **设置**：音量经 `amixer set DAC <v>%` 写入；亮度写 `/sys/class/backlight/*/brightness`（按 `max_brightness` 换算百分比）。
- **演示模式**：`/api/demo?on=1` 在无摄像头 / 模型时使用模拟车况数据，便于界面演示。

## 5. 性能与稳定性

| 项目 | 实测 / 设计值 |
|---|---|
| 综合帧率 | 7.4–7.6 fps（640×360 输出，含采集 + YOLO + FaceMesh + JPEG + 推流） |
| 连续运行 | 实测 10 小时以上无掉帧、无内存泄漏、无服务崩溃 |
| BPU 推理 | YOLOv5s 672×672 INT8，单帧数十毫秒 |
| CPU 瓶颈 | OpenCV resize 与 JPEG 软件编码；板端改用 `hobot_codec` 硬件编码可进一步降低占用 |
| 启动方式 | 单条 `nohup` 命令；模型、标签缺失或无摄像头时自动降级演示模式 |

## 6. 注意事项

- 代码内路径为板端绝对路径（`/root`、`/userdata`、`/opt/hobot`、`/app/pydev_demo`、`/music`），需在 RDK X5 上运行，普通 PC 只能进入演示模式。
- `car_control` 模块位于板端 Studio 工程目录，未随本仓库提供；如需完整手动泊车功能，请将其放到 `/userdata/rdkstudio/projects/studio-default-project/car_control`。
- 红外模块为 3.3V active-low 输出，板载已有 10 kΩ 上拉，可直接接 RDK X5 GPIO。
- 修改阈值后如需持久化，请直接改代码常量 `FATIGUE_EAR_THRESH` / `FATIGUE_MAR_THRESH`；HMI 滑块仅影响运行期。
