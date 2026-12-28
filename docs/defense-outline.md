# 域枢 · 答辩 PPT 大纲

> 整理自《域枢-答辩ppt.pptx》，共 17 页。每页给出标题与核心要点，便于对照讲解。

| 页码 | 标题 | 核心内容 |
|---|---|---|
| 1 | 封面 | **域枢** · 基于 RDK X5 的车机互联多模态感知与全域交互系统；关键词：RDK X5 · BPU 端侧 AI 推理 · Web HMI · 离线运行 |
| 2 | 摘要 | 基于 RDK X5 的智能车载人机交互系统；板端常驻 Flask（8080）；IMX219 MIPI 采集 + BPU 推理，实现目标检测、疲劳监测、驻车哨兵；Web SPA 展示 + GPIO 蜂鸣器告警 + 底盘控制；主循环约 10 fps（640×360），连续运行 10 小时以上；YOLOv5s（BPU int8）+ MediaPipe FaceMesh 468 关键点，不依赖 ROS/TROS |
| 3 | 第一部分 · 功能与特性 | 前视目标检测（YOLOv5s，COCO 80 类，MJPEG 叠加渲染）；倒车影像（独立采集/推流通道）；疲劳驾驶检测（468 关键点 EAR/MAR，双滑块调阈值）；驻车哨兵（持续录像与异常检测，人员靠近触发蜂鸣器）；离线瓦片地图；手动泊车（虚拟 D-pad + 速度滑块 + REST API）；红外避障（双路红外，联动蜂鸣器） |
| 4 | 应用领域 | ① 智能车机与辅助驾驶；② DMS / ADAS / 座舱安全；③ 车控与车况接入（CAN FD 接入 OBD，车速/转速/胎压，数字座舱）；④ 端侧大模型交互（板端量化大模型、语音助手、多模态感知） |
| 5 | 主要技术特点 & 创新点 | 端侧 AI 加速（BPU，YOLOv5s int8 单帧数十毫秒，NV12 直送）；单一 Python 进程（采集/推理/Web/GPIO）；几何特征疲劳检测（468 点 + EAR/MAR + 实时阈值）；保守型阈值策略（单帧直接判断，降低假阳性）；远程底盘控制（car_control + REST API，0–100% 无级调速）；按住式交互（D-pad 120 ms 持续指令，松开自动 stop） |
| 6 | 设计流程 | ① 需求分析：七大功能需求；② 硬件选型：RDK X5 + IMX219 + L298N + 双路红外 + 有源蜂鸣器；③ 软件开发：BPU 推理、疲劳检测、底盘驱动、避障、Flask；④ 联调测试：浏览器验证、阈值与告警优化、稳定性实测；⑤ 底盘与避障集成：红外联动倒车影像预警 |
| 7 | 2.1 系统整体介绍 · 分层架构 | 前端展示层（SPA：前视 / 倒车 / 疲劳 / 哨兵 / 离线地图）；Web 服务层（Flask 0.0.0.0:8080，REST API、MJPEG、JSON、底盘指令）；AI 推理层（YOLOv5s BPU int8、MediaPipe FaceMesh、疲劳分析、哨兵异常检测）；硬件层（RDK X5、IMX219、L298N、有源蜂鸣器、双路红外） |
| 8 | 2.2 硬件系统 · 整体与机械设计 | 核心板卡 RDK X5（旭日5，8 核 A55 + 10 TOPS BPU，4 GB LPDDR4，Wi-Fi 6，2×MIPI CSI，40Pin GPIO）；IMX219 经 MIPI 连接；L298N 驱动 TT 电机（4 路方向 + 2 路 PWM，0–100% 调速）；有源蜂鸣器 5V 供电、NPN 三极管驱动、active-low，200 ms 响 / 300 ms 停；双路 LM393 红外模块（3.3V，active-low）；浏览器访问 8080 获取 HMI |
| 9 | 2.3 软件系统 · 整体架构 | 浏览器（PC / 手机，`http://<IP>:8080`）→ 前端 SPA（HTML/CSS/JS，多页切换）→ Flask 服务（0.0.0.0:8080，HTTP/REST）→ 多线程架构（主线程 + MIPI 采集/推理 + 蜂鸣器 + 瓦片预载）→ RDK X5 硬件（摄像头、GPIO、BPU、L298N、蜂鸣器） |
| 10 | 2.2.2 机械设计 & 2.2.3 电路模块 | 机械：四角铜柱固定亚克力底板；前端 FPC + 可调角度支架；TT 电机 + 联轴器；RDK X5 Type-C 5V 供电、L298N 外部 7–12V / 18650 供电。电路：L298N OUT1/2 左电机、OUT3/4 右电机、ENA/ENB PWM 调速；蜂鸣器经 1 kΩ 接 NPN 基极；红外 VCC/GND 接扩展板，I/O 接 RDK 29/31 |
| 11 | 2.3.2 模块一 · MIPI 采集与 YOLOv5s BPU 推理 | 核心函数 `mipi_capture_loop(model, input_W, input_H)`。① 初始化：蜂鸣器 Buzzer、打开 MIPI、硬件编码器、COCO 标签 + MediaPipe；② 推理帧：NV12 → reshape → BPU → dequantize + decode → NMS(0.45)；③ 显示帧：1920×1072 → BGR → resize 640×360 → 标注 + 距离估算 → JPEG(Q70)；④ 后处理：更新 latest_frame、`process_fatigue()`、latest_detections、告警与蜂鸣器 |
| 12 | 2.3.2 模块二 & 三 · 疲劳检测 & 视距感知 | 疲劳：`process_fatigue(bgr_small, now_ms)`，BGR→RGB，FaceMesh 468 点，左右眼 6 点 EAR 取均值、嘴部 6 点 MAR，EAR < 0.21 闭眼、MAR > 0.60 张口，提取眼/嘴边界框，滑块实时调阈值。视距：`distance = (1.7 m × 778.0) / bbox_height_px`，< 0.5 m 置 `vr_alarm_global`，哨兵检测到人置 `sentinel_alarm`，触发 `vr_buzzer.on()`，否则 `off()`；守护线程 200 ms 响 / 300 ms 停；保守阈值降低假阳性 |
| 13 | 主要性能参数 | 约 10 fps 主循环；640×360 推理分辨率；10+ 小时连续运行无掉帧；10 ms 级 YOLOv5s 单帧推理；COCO 80 类；FaceMesh 468 点；0–100% PWM 无级调速；0.5 m 视距告警阈值 |
| 14 | 2.3.2 模块四 & 四 B · 底盘控制 & 红外避障 & 离线地图 | 泊车：D-pad 按下 → 每 120 ms `GET /api/car/control` → Flask 解析 action/speed → `car.forward/backward/turn_*/stop()` → Car 类操作 GPIO/PWM → L298N；五种动作 + 0–100% 调速，松开自动 stop。红外：`InfraredRadar` 经 sysfs 读 GPIO，active-low，左后 399 / 右后 400，LM393 3.3V；任一触发 → 蜂鸣 + 倒车页「左/右」警告；`/api/infrared`、`/api/rear`。地图：OSM XYZ 瓦片按 `/tiles/{z}/{x}/{y}.png` 存放，`send_from_directory` 直出，`<canvas>` 平移缩放，`run_preload` 后台预载，唯一外网功能为地点搜索 |
| 15 | 4.1 可扩展之处 | ① 语音交互：量化大模型 + 麦克风/扬声器，离线语音控制泊车、切界面、调阈值；② GPS 定位与轨迹：经纬度 + 离线地图标注、轨迹记录；③ 分级报警：按停留距离/时长分级，区分路过与逗留；④ 人脸识别：区分车主与陌生人，降低误报，本地录像与异常抓拍 |
| 16 | 4.2 心得体会 | 完整开发流程：从需求到成品；场景驱动设计：解决开车犯困、倒车碰撞、停放安防；迭代优化：改善卡顿、误报、操控不灵敏；技术选型优势：RDK X5 算力与配套资料降低开发难度；离线与稳定：车载设备稳定、离线可用的重要性 |
| 17 | 参考文献 | [1] RDK X5 开发者指南；[2] RDK X5 系统镜像与发布说明；[3] TogetheROS.Bot 开发框架；[4] RDK X5 开发者社区 |

> 说明：PPT 第 2、13 页标注的帧率为「约 10 fps」，为早期版本口径；最终报告与实测数据为 **7.4–7.6 fps**（640×360，含采集 + 推理 + 编码 + 推流）。答辩引用时以最终实测为准。
