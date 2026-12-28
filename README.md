# 域枢 YUSHU

**基于 RDK X5 的车机互联多模态感知与全域交互系统**

> 一块 RDK X5、一个 Flask 进程、一条 MJPEG 流，把前视目标检测、驾驶员疲劳监测、驻车哨兵、红外避障、手动泊车、离线地图装进同一个浏览器 HMI。

<p>
  <img alt="platform" src="https://img.shields.io/badge/platform-RDK%20X5%20%7C%20RDK%20OS%203.4.1-0a84ff">
  <img alt="python" src="https://img.shields.io/badge/Python-3.10%2B-3776ab">
  <img alt="web" src="https://img.shields.io/badge/Web-Flask%20%2B%20SPA-00a67e">
  <img alt="inference" src="https://img.shields.io/badge/AI-YOLOv5s%20INT8%20(BPU)%20%2B%20MediaPipe-ff6b35">
</p>

![域枢 · 前视检测界面](docs/assets/screenshots/fig4-front-detection.jpg)

## 项目简介

「域枢」是一套面向智能车载场景的人机交互（HMI）系统，运行在地瓜机器人 **RDK X5** 开发板上。板端常驻一个 Flask 服务（端口 `8080`），通过 IMX219 MIPI 摄像头采集图像，调用 BPU 端侧 AI 引擎完成 YOLOv5s 目标检测，用 MediaPipe FaceMesh 468 关键点做疲劳驾驶分析，并把检测结果、车况、告警与底盘控制统一到一个单页 Web 应用里；PC / 手机浏览器打开 `http://<板端IP>:8080` 即可获得完整交互体验。

系统不依赖 ROS / TROS，**完全离线运行**（仅地图地点搜索与瓦片按需下载会访问外网），主循环稳定在 **7.4–7.6 fps**（640×360），可连续运行 **10 小时以上**无掉帧。

## 功能一览

| 模块 | 说明 | 关键实现 |
|---|---|---|
| 🛣️ 前视目标检测 | COCO 80 类实时检测，检测框 / 类别 / 置信度叠加在视频流上 | YOLOv5s 672×672 INT8，BPU 推理，NMS(0.45) |
| 📹 倒车影像 | 后视画面 + 红外避障状态联动，右下角显示「⚠左 / ⚠右」 | 共享 MJPEG 流，`/api/rear` |
| 😴 疲劳驾驶检测 | 闭眼、打哈欠、眨眼计数、PERCLOS、30 秒哈欠窗口报警 | MediaPipe FaceMesh 468 点，EAR < 0.21 / MAR > 0.60 |
| 🛡️ 哨兵模式 | 驻车时持续监测人员，检测到人即触发红框、横幅与蜂鸣器，可手动消音 | `/api/sentinel` + 前端定时轮询 `/api/detections` |
| 📏 视距感知 | 单目 bbox 高度测距，距离 < 0.5 m 触发蜂鸣器 | `distance = 1.7 × focal / bbox_h`，焦距可标定落盘 |
| 🎮 手动泊车 | Web 虚拟 D-pad + 速度滑块，控制小车前进 / 后退 / 左转 / 右转 / 停止 | `/api/car/control` → `car_control.Car`（GPIO/PWM） |
| 📡 红外避障 | 左后 / 右后双路红外，任一触发即蜂鸣 + 倒车页方位警告 | GPIO 399 / 400，active-low，sysfs 读取 |
| 💡 车灯开关 | HMI 一键开关 LED 车灯 | GPIO 402 + 387 |
| 🎵 车载 MP3 | 播放 `/music` 目录下的本地音乐，歌单 / 音量 / 进度 | `/api/music_list` |
| 🗺️ 离线瓦片地图 | Leaflet 1.9.4 + 本地 OSM 瓦片，支持平移缩放与后台批量预载 | `/tiles/{z}/{x}/{y}.png`，`/api/preload_tiles` |
| ⚙️ 系统设置 | 音量、亮度、模拟数据演示模式 | `amixer`、`/sys/class/backlight` |

## 界面预览

| 前视检测 | 疲劳检测（闭眼） | 疲劳检测（打哈欠） |
|---|---|---|
| ![](docs/assets/screenshots/fig4-front-detection.jpg) | ![](docs/assets/screenshots/fig6-fatigue-eye-closed.jpg) | ![](docs/assets/screenshots/fig7-fatigue-yawn.jpg) |
| **哨兵模式** | **倒车影像 · 右后障碍** | **离线地图** |
| ![](docs/assets/screenshots/fig3-sentinel-person.jpg) | ![](docs/assets/screenshots/fig1-reverse-ir-warning.jpg) | ![](docs/assets/screenshots/fig5-offline-map.jpg) |
| **车载 MP3** | **系统设置** | **主菜单** |
| ![](docs/assets/screenshots/fig2-mp3-player.jpg) | ![](docs/assets/screenshots/fig8-settings.jpg) | ![](docs/assets/screenshots/fig9-launcher.jpg) |

## 系统架构

```mermaid
flowchart TB
    subgraph FE["前端展示层 · 浏览器 SPA"]
        A1["HTML / CSS / JS 单页应用<br/>MJPEG 视频流 · 1s 轮询 JSON"]
    end
    subgraph WEB["Web 服务层 · Flask :8080"]
        B1["REST API<br/>/api/detections · /api/fatigue<br/>/api/car/control · /api/infrared ..."]
        B2["/video_feed<br/>MJPEG multipart"]
        B3["/tiles/* · /leaflet/*<br/>离线地图静态资源"]
    end
    subgraph AI["AI 推理层 · 主循环 ~7.5 fps"]
        C1["YOLOv5s INT8<br/>BPU 推理"]
        C2["MediaPipe FaceMesh<br/>468 关键点 · EAR/MAR"]
        C3["单目测距 · 蜂鸣/告警<br/>状态判定"]
    end
    subgraph HW["硬件层"]
        D1["RDK X5 · 旭日5 SoC<br/>8×A55 + 10 TOPS BPU"]
        D2["IMX219<br/>MIPI CSI"]
        D3["L298N + TT 电机<br/>GPIO / PWM"]
        D4["蜂鸣器 · 红外 · 车灯<br/>GPIO 401 / 399 / 400 / 402"]
    end
    FE -->|HTTP| WEB
    WEB --> AI
    AI --> HW
    D2 -->|NV12 帧| C1
    C2 --> C3
    C3 -->|JSON| B1
```

**数据流**：`MIPI 采集 → NV12 直送 BPU YOLOv5s → BGR 转换 / resize 640×360 → FaceMesh 疲劳分析 → 标注绘制 → JPEG(Q70) → MJPEG 推流 + JSON 状态接口 → 浏览器 SPA`，蜂鸣器、底盘、红外、车灯由同一进程经 sysfs GPIO 直接驱动。

## 硬件清单

| 部件 | 型号 / 规格 | 作用 |
|---|---|---|
| 主控 | RDK X5（旭日5 SoC，8 核 Cortex-A55 + 10 TOPS BPU，4 GB LPDDR4） | 图像处理、AI 推理、Web 服务 |
| 摄像头 | IMX219 MIPI CSI，1920×1080@30fps | 前视检测 / 倒车 / 疲劳 / 哨兵画面 |
| 底盘驱动 | L298N 双 H 桥 + 2×TT 直流减速电机 | 前进 / 后退 / 转向 / 制动，PWM 无级调速 |
| 蜂鸣器 | 有源蜂鸣器 + NPN 三极管驱动 | 视距告警、疲劳 / 哨兵 / 倒车报警、喇叭 |
| 红外避障 | 2×LM393 红外模块（左后 / 右后） | 后方障碍检测，active-low 数字输出 |
| 车灯 | LED 车灯 ×2 | HMI 开关控制 |
| 供电 | Type-C 5V/5A（板卡）；2×18650 锂电池（L298N 外供） | 整机供电 |
| 交互 | 板载屏幕 / PC / 手机浏览器 | 访问 `http://<IP>:8080` |

**GPIO 分配（sysfs 编号，与代码一致）**

| 功能 | GPIO | 方向 / 逻辑 | 说明 |
|---|---|---|---|
| 蜂鸣器 | 401 | 输出，active-low | 200 ms 响 / 300 ms 停 |
| 车灯 | 402、387 | 输出，HIGH 亮 | 两路联动 |
| 红外 · 左后 | 399 | 输入，active-low | 0 = 有障碍 |
| 红外 · 右后 | 400 | 输入，active-low | 0 = 有障碍 |
| 电机 | 由 `car_control` 模块封装 | 4 路方向 + 2 路 PWM | 板端路径见下方「部署」 |

> 详细的机械安装、电路原理图与 PCB 见 [docs/hardware.md](docs/hardware.md)。

## 快速开始

**环境**：RDK X5 板卡，RDK OS 3.4.1（Ubuntu 22.04），Python 3，`flask`、`opencv-python`、`numpy`、`requests`、`mediapipe`；板端已预装 `hobot_dnn` / `hbm_runtime` / `hobot_vio`（无这些库时代码自动降级为演示模式）。

```bash
# 1. 上传主程序
scp src/rdk_car_hmi.py root@<board-ip>:/root/

# 2. 板端启动（常驻后台）
ssh root@<board-ip>
nohup python3 -u /root/rdk_car_hmi.py > /tmp/rdk_car_hmi.log 2>&1 &

# 3. 浏览器访问
# http://<board-ip>:8080
```

**板端依赖路径**

| 资源 | 路径 | 说明 |
|---|---|---|
| YOLOv5s 模型 | `/opt/hobot/model/x5/basic/yolov5s_672x672_nv12.bin` | RDK OS 自带 |
| COCO 标签 | `/app/pydev_demo/09_web_display_camera_sample/coco_classes.names` | RDK OS 自带 |
| Leaflet 静态资源 | `/userdata/leaflet` | 缺失时回退 CDN |
| 离线瓦片 | `/userdata/map_tiles/{z}/{x}/{y}.png` | 可通过 HMI 批量预载（默认石家庄区域） |
| 车载音乐 | `/music/*.mp3` | 支持 mp3 / wav / flac / ogg / aac |
| 底盘驱动模块 | `/userdata/rdkstudio/projects/studio-default-project/car_control` | `car_control.py` 未随本仓库提供，缺失时手动泊车接口返回不可用，其余功能不受影响 |
| 测距标定结果 | `/root/focal.json` | 首次标定后自动写入 |

## 主要接口

| 方法 | 路径 | 功能 |
|---|---|---|
| GET | `/` | HMI 单页应用 |
| GET | `/video_feed` | MJPEG 视频流 |
| GET | `/snapshot` | 当前帧 JPEG 抓拍 |
| GET | `/api/detections` | 目标检测 + 疲劳状态 JSON |
| GET | `/api/fatigue`、`/api/fatigue/ack` | 疲劳详情 / 确认消警 |
| GET | `/api/car_data` | 车况（速度、电量、雷达、红外、倒车报警等） |
| GET | `/api/infrared`、`/api/rear` | 红外原始状态 / 倒车报警文本 |
| GET | `/api/sentinel`、`/api/sentinel_buzzer` | 哨兵模式开关 / 蜂鸣器开关 |
| GET | `/api/car/control?action=&speed=` | 底盘控制（forward / backward / turn_left / turn_right / stop） |
| GET | `/api/headlight?on=toggle` | 车灯开关 |
| POST | `/api/calibrate_focal?distance_m=&real_h_m=` | 单目测距焦距标定 |
| GET | `/tiles/{z}/{x}/{y}.png`、`/api/preload_tiles` | 离线瓦片 / 后台批量预载 |
| GET | `/api/settings`、`/api/set_volume`、`/api/set_brightness` | 系统设置 |
| GET | `/api/music_list` | 车载音乐列表 |

完整参数与返回字段见 [docs/api.md](docs/api.md)。

## 性能指标

| 指标 | 数值 |
|---|---|
| 主循环帧率（采集 + 推理 + 编码 + 推流） | 7.4–7.6 fps @ 640×360 |
| 连续运行 | ≥ 10 小时，无掉帧 / 无内存泄漏 |
| 目标检测 | YOLOv5s INT8，COCO 80 类，单帧推理数十毫秒 |
| 疲劳检测 | FaceMesh 468 关键点，EAR 阈值 0.21，MAR 阈值 0.60，闭眼 ≥ 1.5 s 判疲劳，30 s 内 ≥ 3 次哈欠报警 |
| 视距告警阈值 | 0.5 m（默认焦距 778 px，可标定） |
| 底盘调速 | PWM 10%–100% 无级调速，5 种动作 |
| 蜂鸣器节奏 | 200 ms 响 / 300 ms 停 |

## 仓库结构

```
yushu-hmi/
├─ README.md
├─ src/
│  ├─ rdk_car_hmi.py            # 最终完整版（域枢，含疲劳/哨兵/泊车/红外/车灯/地图/MP3）
│  └─ legacy/
│     ├─ rdk_car_hmi_v2.py      # 6 月版：哨兵模式 + 视距测距 + 焦距标定
│     └─ rdk1_car_hmi.py        # 初版：前视检测 + 倒车 + 离线地图 + MP3
├─ patches/
│  └─ sentinel_mode_patch.txt   # 哨兵模式增量补丁片段
├─ docs/
│  ├─ report.md                 # 作品报告（域枢.docx）
│  ├─ defense-outline.md        # 答辩 PPT 大纲（17 页）
│  ├─ tech-notes.md             # 技术原理说明
│  ├─ api.md                    # REST API 文档
│  ├─ hardware.md               # 硬件清单、引脚、电路与实物
│  ├─ version-history.md        # 文档与代码版本演进
│  ├─ adas-glossary.md          # ADAS 术语对照（参考图）
│  ├─ source/                   # 原始归档：报告 / 答辩 PPT / 历代文档 / 哨兵补丁原文
│  └─ assets/                   # 界面截图 / 实物图 / 原理图 / ADAS 参考图
├─ release/
│  └─ rdk-car-hmi-final-clean.zip   # 最终版单文件源码原始打包
└─ .gitignore
```

> **原始资料归档**：`docs/source/` 保留了提交时的 Word / PPT 原件（`域枢.docx`、`域枢-答辩ppt.pptx`、`车机.docx`、`1.docx`、`7.1版(1).docx`、哨兵补丁 `车机.txt`）；`release/rdk-car-hmi-final-clean.zip` 是最终版交付的单文件源码压缩包，解压后与 `src/rdk_car_hmi.py` 内容一致（仓库版本仅去掉了首行重复的 shebang）。

## 文档索引

- [作品报告](docs/report.md)：项目背景、系统组成、模块原理、性能参数、总结与展望
- [答辩大纲](docs/defense-outline.md)：17 页答辩 PPT 的逐页要点
- [技术说明](docs/tech-notes.md)：B/S 架构、BPU 推理通路、EAR/MAR 算法、GPIO 告警等原理说明
- [接口文档](docs/api.md)：全部 29 个 HTTP 路由
- [硬件与接线](docs/hardware.md)：物料、引脚、原理图、PCB 与实物照片
- [版本演进](docs/version-history.md)：从初版到「域枢」的迭代记录
- [ADAS 术语](docs/adas-glossary.md)：ADAS 信息辅助类 / 控制辅助类术语表
- [原始资料](docs/source/)：Word / PPT 原件与哨兵补丁原文；[发布包](release/)：最终版单文件源码压缩包

## 已知限制与后续计划

- 底盘驱动 `car_control.py` 位于板端 Studio 工程目录，未包含在本仓库；缺少它时仅手动泊车不可用。
- 当前代码只打开一路摄像头（camera 0），前视 / 倒车 / 疲劳共用同一条 MJPEG 流；第二路驾驶位摄像头的独立推流在早期报告中作为设计目标提出。
- 离线瓦片按需下载与地点搜索（Photon API）需要外网，其余功能可完全离线。
- 后续：离线语音助手（量化大模型 + 麦克风 / 扬声器）、GPS 定位与轨迹、哨兵分级报警、轻量化人脸识别区分车主与陌生人、本地录像与异常抓拍。

## 参考与致谢

- [D-Robotics RDK X5 开发者指南](https://developer.d-robotics.cc/rdk_doc/RDK)
- [D-Robotics RDK X5 系统镜像与发布说明](https://developer.d-robotics.cc/rdk_doc/RDK#rdk-x5)
- [TogetheROS.Bot 文档](https://developer.d-robotics.cc/tros_doc)
- [RDK X5 开发者社区](https://developer.d-robotics.cc/forum)
- ADAS 术语参考图来源：知乎 @小七汽车冷知识（见 [docs/adas-glossary.md](docs/adas-glossary.md)）
