# 「域枢」——基于 RDK X5 的车机互联多模态感知与全域交互系统

> 作品报告 · 整理自《域枢.docx》，配图取自原文。

## 摘要

本作品基于地瓜机器人 RDK X5 开发平台，设计并实现了一套面向智能车载场景的人机交互（HMI）系统。系统核心为板端常驻 Flask 服务（端口 8080），通过 IMX219 MIPI 摄像头采集图像，利用 BPU 端侧 AI 推理引擎实现实时目标检测、疲劳驾驶监测、驻车哨兵监控等功能，并通过 Web 前端以 SPA 单页应用形式进行可视化展示，同时支持 GPIO 蜂鸣器告警。系统采用「摄像头采集 → 端侧 AI 推理 → 状态判定 → Web HMI 展示 + 蜂鸣器告警」的闭环架构，主循环帧率稳定在 7.4–7.6 fps（640×360 分辨率），可连续运行 10 小时以上无掉帧。软件栈基于 Ubuntu 22.04 + RDK OS 3.4.1，集成 YOLOv5s（BPU int8）、MediaPipe FaceMesh 468 关键点等算法，独立运行不依赖任何 ROS/TROS 包，具备良好的边缘部署能力、离线运行特性与性价比优势。

同时集成手动泊车模块，通过 Web 端虚拟 D-pad 方向键与滑块调速，经 REST API 驱动板载 GPIO/PWM 控制小车底盘前进、后退、转向与制动，并支持按住式蜂鸣器喇叭联动。在车体后方部署双路红外避障传感器（左后 GPIO 399、右后 GPIO 400），通过 active-low 数字信号实时检测后方障碍物，倒车影像页面联动显示红外报警状态。

---

## 第一部分 作品概述

### 1.1 功能与特性

1. **前视目标检测**：基于 YOLOv5s 推理，支持 COCO 80 类物体实时检测，检测框、类别名与置信度叠加渲染于 MJPEG 视频流。
2. **倒车影像**：由 MIPI 摄像头独立采集并通过独立推流通道传输。
3. **疲劳驾驶检测**：基于 468 关键点提取眼睑纵横比与嘴部纵横比，实时判断闭眼与打哈欠状态，HMI 底部提供双滑块动态调节阈值。
4. **驻车哨兵监控**：系统持续调用摄像头进行录像与异常检测，检测到人员靠近或异常停留时即刻触发 GPIO 蜂鸣器告警。
5. **离线瓦片地图**：预置瓦片静态资源，支持无网环境下地图浏览，浏览器通过 HTTP 访问即可获取完整交互体验。
6. **手动泊车控制**：通过 Web 前端虚拟方向键（上/下/左/右/停）与速度滑块，经 REST API 调用底层 `car_control` 模块驱动 GPIO/PWM，实现小车底盘前进、后退、左转、右转与制动控制；同时提供按住式喇叭按钮，松开即停。
7. **红外避障感知**：在车体后方部署双路红外避障传感器，实时检测后方障碍物。任一传感器触发时蜂鸣器自动鸣响并显示对应方位警告文字。

### 1.2 应用领域

- **智能车机与辅助驾驶**：为车辆提供前视障碍物检测、倒车影像、驾驶员疲劳监测、驻车哨兵告警等功能，提升行车与驻车安全。
- **DMS 驾驶员监测 / ADAS 辅助驾驶 / 驻车安全（哨兵模式）/ 座舱娱乐与交互**。
- **车控与车况**：通过 CAN FD 接口接入车辆 OBD 数据，融合车速、转速、胎压等信息构建数字座舱。
- **手动泊车与底盘控制**：远程操控小车底盘运动，结合前视检测与雷达感知实现辅助泊车，适用于低速场景下的车辆精确位移控制。
- **端侧大模型交互**：基于开源量化大模型，在板端部署，可进一步扩展语音助手与多模态感知能力。

### 1.3 主要技术特点

1. **端侧 AI 加速**：采用地瓜机器人自研神经网络加速架构 BPU，YOLOv5s int8 单帧推理耗时仅数十毫秒，NV12 直送无需重新解码，CPU 与 BPU 异构协同。
2. **单进程全栈**：摄像头采集、AI 推理、Web 服务、GPIO 控制全部集成于单一 Python 进程。
3. **几何特征疲劳检测**：基于 MediaPipe FaceMesh 468 面部关键点，通过自定义 EAR/MAR 几何比值算法判断生理状态，HMI 实时滑块调节阈值无需重启服务。
4. **保守型阈值策略**：取消累计眨眼与复杂状态机聚合，仅保留「原始几何 → 单帧阈值」的直接判断链路，针对反光表面与类脸纹理等边界情况设计保守阈值，有效降低假阳性。
5. **远程底盘控制**：通过 `car_control` 模块封装 GPIO/PWM 底层操作，Flask REST API 接收前端指令并转发至硬件，支持前进、后退、左转、右转、停止五种动作与 0–100% 无级调速。
6. **按住式交互设计**：D-pad 方向键与喇叭按钮采用 `mousedown` / `touchstart` 事件绑定，按住期间以 120 ms 间隔持续发送指令，松开自动发送 stop，避免误操作。

### 1.4 主要性能指标

| 指标 | 参数 | 备注 |
|---|---|---|
| 综合帧率 | 7.4–7.6 fps | 含采集 + 推理 + 编码 + 推流，640×360 输出分辨率 |
| 连续运行稳定性 | ≥ 10 小时 | 无掉帧、无内存泄漏、无服务崩溃 |
| 最大检测人脸数 | 6 | — |
| 前进方向控制动作 | 5 种 | 前进 / 后退 / 左转 / 右转 / 停止 |
| 电机控制引脚 | 4 路 GPIO + 2 路 PWM | OUT1–OUT4 方向 + ENA/ENB 使能 |
| 哨兵轮询间隔 | 400 ms | `/api/detections` 轮询频率 |
| Web 监听端口 | 8080 | — |
| 地图引擎 | Leaflet 1.9.4 | 本地离线缓存 |
| 采集分辨率 | 1920×1080 @30fps | 原始 MIPI 采集 |
| 检测模型 | YOLOv5s INT8 | — |
| 红外避障传感器 | 2 路（左后 + 右后） | 直连 RDK X5 GPIO |

### 1.5 主要创新点

1. 支持离线地图，可在无网环境下运行。
2. 部署双路红外避障传感器，实时检测后方障碍物。倒车影像页面显示红外报警状态，任一传感器触发时蜂鸣器自动鸣响并显示对应方位警告文字，实现预警功能。
3. 疲劳检测实时检测驾驶员有无闭眼、打哈欠等状态，一旦检测到驾驶员处于疲劳状态，立即报警。
4. 车机系统可手动控制车辆前进方向，进一步保证人员安全。
5. 哨兵模式检测到人立即报警，支持手动取消报警。

### 1.6 设计流程

1. **需求分析**：明确目标检测、倒车影像、疲劳监测、哨兵监控、离线地图、底盘控制与红外避障七大功能需求。
2. **硬件选型**：选用 RDK X5，搭配 IMX219 摄像头、L298N 电机驱动、双路红外避障模块与有源蜂鸣器。
3. **软件开发**：集成 BPU 推理、疲劳检测、底盘驱动与避障模块。
4. **联调测试**：浏览器访问 HMI 验证各功能，优化阈值与告警逻辑，实测连续运行稳定性。
5. **底盘与避障集成**：通过 RDK 控制小车，红外传感器联动倒车影像实现预警。

---

## 第二部分 系统组成及功能说明

### 2.1 整体介绍

本系统采用分层架构设计，自下而上分为硬件层、AI 推理层、Web 服务层和前端展示层。硬件层以 RDK X5 开发板为核心，通过 MIPI 接口连接 IMX219 摄像头获取视频，通过 40Pin GPIO 经 NPN 三极管开关电路连接有源蜂鸣器实现告警。AI 推理层调用 `hobot_dnn` 库将 NV12 格式视频帧直送 BPU 运行 YOLOv5s int8 模型进行目标检测，同时通过 OpenCV 将帧转换为 BGR 格式供 MediaPipe FaceMesh 提取 468 个面部关键点进行疲劳分析，同时进行哨兵异常检测。Web 服务层由 Flask 主进程（端口 8080）提供支持。前端展示层采用 HTML/CSS/JS 单页应用（SPA），展示前视检测、倒车影像、疲劳监测、哨兵模式和离线地图五个功能页面。各层之间通过数据流和控制流紧密耦合，形成「采集 → 推理 → 判定 → 展示 → 告警」的完整闭环。

### 2.2 硬件系统介绍

#### 2.2.1 硬件整体介绍

1. **核心板卡**：RDK X5 搭载旭日 5 SoC（8 核 Cortex-A55 + 10 TOPS BPU），4 GB LPDDR4 内存，板载 Wi-Fi 6、千兆以太网、4×USB 3.0、2×2-lane MIPI CSI、40Pin GPIO 与 CAN FD 接口，Type-C 5V/5A 供电。
2. **视觉感知**：IMX219 摄像头连接 MIPI 接口。
3. **底盘驱动**：L298N 双 H 桥模块驱动两个 TT 直流减速电机。RDK X5 GPIO 输出 4 路方向信号 + 2 路 PWM 调速信号接入 L298N 输入端，通过高低电平组合实现前进、后退、左转、右转、制动五种动作，PWM 占空比 10%～100% 无级调速。L298N 外部 7～12V 供电。
4. **蜂鸣器告警**：有源蜂鸣器 VCC 接板载 5V，GND 经 NPN 三极管接地，基极经 1 kΩ 电阻接 GPIO。Active-low 逻辑，200 ms 鸣响 / 300 ms 间歇，用于视距告警、哨兵报警与手动喇叭。
5. **人机交互**：通过屏幕打开浏览器访问板端 8080 端口，获取完整 HMI 体验。
6. **红外避障传感器模块**：双路红外避障模块分别安装于车体后方左、右两侧。传感器模块采用 LM393 比较器，工作电压 3.3V，输出为 active-low 数字信号（有障碍 = LOW，无障碍 = HIGH）。

#### 2.2.2 机械设计介绍

本作品以 RDK X5 开发板为核心，采用模块化搭积木方式组装，不涉及复杂机械结构设计。整体硬件固定于展示底板上，各模块通过标准接口线缆连接，无需额外加工或定制零件。

1. **开发板固定**：RDK X5 开发板通过四角铜柱螺柱固定于亚克力展示底板，Type-C 供电口与 GPIO 排针朝向外侧便于接线操作。
2. **摄像头安装**：将摄像头安装固定在智能小车的前端位置，通过黄色卡扣完成锁紧固定，确保摄像头安装牢固、不松动，镜头朝向小车正前方，无遮挡、角度稳定，保障后续图像采集正常。
3. **电机与底盘**：两个 TT 直流减速电机通过螺丝与卡扣安装于底板底部两侧，电机轴通过联轴器或直接插接驱动车轮。L298N 电机驱动模块通过螺柱固定于底板，就近连接电机以缩短导线长度。
4. **蜂鸣器安装**：有源蜂鸣器模块直接由杜邦线接于 40Pin GPIO 排针的 5V 与 GPIO 引脚，NPN 三极管与限流电阻构成完整驱动电路。
5. **供电走线**：RDK X5 由 Type-C 线缆供电，L298N 由外部 DC 电源供电，主板与 L298N 之间由杜邦线建立连接。整体机械结构简洁紧凑，重点在于各模块的安装位置规划与走线整理，确保摄像头视角不受遮挡、线缆不干扰运动部件。

#### 2.2.3 电路各模块介绍

RDK X5 作为主控板，外接一块扩展板，扩展板连接两节 18650 电池提供外接电源与额外 I/O 口。

- **小车底盘驱动模块**：底盘驱动采用 L298N 双 H 桥电机驱动模块驱动两个 TT 直流减速电机，实现小车的前进、后退、左右转向与制动。L298N 模块的供电端接入外部直流电源，外部电源为两节 18650 充电锂电池。RDK X5 的 40Pin GPIO 引出 4 路控制信号与 2 路 PWM 信号连接 L298N 的输入端：OUT1/OUT2 驱动左侧 TT 电机，OUT3/OUT4 驱动右侧 TT 电机，通过高低电平组合控制电机正反转实现前进、后退、左转、右转与制动。PWM 信号接入 L298N 的 ENA/ENB 使能端，通过调节占空比（0~100%）实现无级调速。
- **蜂鸣器告警模块**：有源蜂鸣器 VCC 接板载 5V 电源，GND 经 NPN 三极管发射极接地，集电极接蜂鸣器 GND，基极经 1 kΩ 限流电阻接 RDK X5 GPIO 401（X5 PAD）。
- **红外避障模块**：红外避障模块 VCC 与 GND 接扩展板，由外接电源供电，I/O 接至 RDK 29/31 I/O 口进行信号传输（代码中对应 GPIO 399 左后 / 400 右后）。

![实物 · 整车](assets/hardware/car-14.jpg)

### 2.3 软件系统介绍

#### 2.3.1 软件整体介绍

本系统软件采用「板端单体服务 + 浏览器前端」的 B/S 架构，所有计算与服务均运行在 RDK X5 板端，PC 端 / 手机端仅需通过浏览器访问即可获得完整交互体验，无需安装任何客户端软件。

**板端软件架构**

板端核心为 `rdk_car_hmi.py` 单一 Python 进程，运行于 Ubuntu 22.04（RDK OS 3.4.1）系统，独立于 ROS/TROS 框架。进程内部采用多线程架构，包含以下线程：

- **主线程**：运行 Web（`0.0.0.0:8080`），处理所有 HTTP 请求与 REST API 路由，响应前端页面、MJPEG 视频流、JSON 状态数据、地图瓦片与底盘控制指令。
- **MIPI 采集 + 推理线程（`mipi_capture_loop`）**：以约 7.5 fps 频率循环执行「MIPI 摄像头采集 → BPU YOLOv5s 推理 → OpenCV 图像处理 → MediaPipe FaceMesh 疲劳检测 → 更新共享帧缓冲」，同时驱动蜂鸣器告警逻辑。
- **蜂鸣器守护线程（`Buzzer._loop`）**：独立于主循环，以 200 ms 鸣响 / 300 ms 间歇的节奏驱动 GPIO，响应告警事件。
- **瓦片预载线程（`run_preload`）**：按需启动的后台线程，批量下载离线地图瓦片至本地存储。

系统设计为完全离线运行，不依赖云端服务。PC 端或手机端仅需通过 Wi-Fi 或有线网络在浏览器中访问 `http://<板端IP>:8080` 即可获取完整 HMI 体验。唯一涉及外网的可选功能为导航地点搜索与瓦片按需下载。

#### 2.3.2 软件各模块介绍

##### 模块一：MIPI 采集与 YOLOv5s BPU 推理模块

核心函数：`mipi_capture_loop(model, input_W, input_H)`

流程：

1. 初始化蜂鸣器 `Buzzer(GPIO 401)`；
2. `srcampy.Camera()` 打开 MIPI 摄像头（推理分辨率 `input_W×input_H` + 显示分辨率 1920×1072）；
3. `srcampy.Encoder()` 初始化硬件编码器；
4. 加载 COCO 类别标签文件，初始化 MediaPipe FaceMesh；
5. `while running` 循环：
   - `cam.get_img(2, input_W, input_H)` 获取推理帧 NV12，reshape 为 `(1, H*3/2, W, 1)` 张量；
   - `model.run(input_tensor)` BPU 推理；
   - `post_utils.dequantize_outputs()` 反量化 → `decode_outputs()` anchor 解码；
   - `filter_predictions(pred, 0.25)` 置信度过滤 → `NMS(xyxy, scores, cls_ids, 0.45)` → `scale_coords_back()` 坐标映射回显示分辨率；
   - `cam.get_img(1, 1920, 1072)` 获取显示帧，`cv2.cvtColor` NV12→BGR，`cv2.resize` 至 640×360；
   - 遍历检测结果：分类标签 + 距离估算 + 画框；`cv2.imencode` JPEG 编码（Q70）；更新 `latest_frame` 共享帧缓冲；
   - 每 N 帧调用 `process_fatigue()` 疲劳检测；计算哨兵 / 视距告警 → 驱动蜂鸣器；更新 `latest_detections` 共享检测字典。

##### 模块二：疲劳驾驶检测模块

核心函数：`process_fatigue(bgr_small, now_ms)`

流程：

```
输入 640×360 BGR 帧
→ cv2.cvtColor(BGR→RGB)
→ _face_mesh.process(rgb) MediaPipe 推理
→ 若无人脸：清空疲劳状态并返回
→ 提取 468 个 landmark
→ _ear_from_points(左眼 6 点) 计算左眼 EAR
→ _ear_from_points(右眼 6 点) 计算右眼 EAR，取平均
→ _ear_from_points(嘴部 6 点) 计算 MAR
→ ear < FATIGUE_EAR_THRESH(0.21) → eye_closed = True
→ mar > FATIGUE_MAR_THRESH(0.60) → mouth_open = True
→ _bbox(左/右眼轮廓 16 点)、_bbox(嘴部轮廓 23 点) → 边界框
→ 更新 fatigue_state 全局字典
```

| 函数 | 输入 | 输出 | 功能 |
|---|---|---|---|
| `init_face_mesh()` | 无 | FaceMesh 对象 | 初始化 MediaPipe FaceMesh |
| `_lm_xy(lms, idx, w, h)` | landmarks、索引、宽高 | (x, y) 像素坐标 | 关键点坐标转换 |
| `_bbox(lms, indices, w, h, pad)` | landmarks、索引列表、宽高、填充率 | [x1, y1, x2, y2] | 计算区域边界框 |
| `_ear_from_points(idx, lms, w, h)` | 6 点索引、landmarks、宽高 | float（EAR 值） | 计算眼睑 / 嘴部纵横比 |
| `process_fatigue(bgr_small, now_ms)` | 640×360 BGR 帧、时间戳 | 无（更新全局状态） | 疲劳检测主函数 |

##### 模块三：视距感知与蜂鸣器告警模块

核心：`Buzzer` 类 + `mipi_capture_loop` 内嵌告警逻辑。

**单目测距公式**

```
distance_m = (REAL_HEIGHT_M × focal_y_px) / bbox_height_px
```

其中 `REAL_HEIGHT_M = 1.7 m`（人体身高），`focal_y_px` 由标定接口或默认值（778.0）确定，并持久化到 `/root/focal.json`。

**告警判定流程**（嵌入 `mipi_capture_loop` 每帧循环）：

```
遍历 objects_list 中 cls == "人" 的目标
→ 提取 distance_m
→ 若 distance_m < DANGER_DISTANCE_M(0.5 m)：vr_alarm_global = True
→ 若 sentinel_mode 开启且检测到人：sentinel_alarm = True
→ 若 vr_alarm_global 或 sentinel_alarm：vr_buzzer.on()
→ 否则若用户未按住喇叭：vr_buzzer.off()
```

| 方法 | 输入 | 输出 | 功能 |
|---|---|---|---|
| `init(gpio_num)` | GPIO 引脚号 | 无 | 初始化 GPIO 为输出，拉 HIGH 静音，启动守护线程 |
| `_set(val)` | 0 或 1 | 无 | 写入 `/sys/class/gpio/gpioN/value` |
| `_loop()` | 无 | 无 | alarm 置位时 200 ms LOW / 300 ms HIGH 循环 |
| `on()` | 无 | 无 | 设置 `_alarm` 事件 → 守护线程开始闪烁 |
| `off()` | 无 | 无 | 清除 `_alarm` 事件 → 守护线程拉 HIGH 静音 |

| 全局变量 | 类型 | 说明 |
|---|---|---|
| `vr_buzzer` | Buzzer | 蜂鸣器实例 |
| `BUZZER_GPIO` | int = 401 | GPIO 引脚号 |
| `DANGER_DISTANCE_M` | float = 0.5 | 危险距离阈值（米） |
| `_user_buzzer_hold` | bool | 用户按住喇叭按钮标志 |

##### 模块四：小车底盘控制模块

**API 调用流程**：

```
前端 D-pad 按钮 mousedown / touchstart
→ 每 120 ms 发送 GET /api/car/control?action=forward&speed=60
→ Flask 路由解析 action 与 speed 参数
→ 若 _car_available 为 False：返回 {ok:false, msg:"car control not available"}
→ 调用 car.forward(speed) / backward / turn_left / turn_right / stop()
→ Car 类内部操作 GPIO/PWM 驱动 L298N 模块
→ 前端 mouseup / touchend 自动发送 action=stop
→ 返回 {ok:true, action:action, speed:speed}
```

| 变量 | 类型 | 说明 |
|---|---|---|
| `_car_available` | bool | 底盘控制是否可用（初始化成功） |
| `default_speed` | int = 60 | 默认速度百分比 |

##### 模块四 B：红外避障感知模块

核心类：`InfraredRadar(gpio_num, name)`。通过 sysfs 接口读取 RDK X5 GPIO 引脚的数字电平，实现后方障碍物实时检测。

红外避障模块输出为 active-low 数字信号（有障碍 = LOW = 0，无障碍 = HIGH = 1）。`InfraredRadar` 在初始化时将 GPIO 方向设置为输入（`direction=in`），每帧调用 `read_raw()` 读取 `/sys/class/gpio/gpioN/value` 获取原始电平值，再通过 `read_blocked()` 进行逻辑反转（raw=0 → blocked=1，raw≠0 → blocked=0），得到直观的障碍物有无状态。

| 方法 | 输入 | 输出 | 功能 |
|---|---|---|---|
| `__init__(gpio, name)` | GPIO 引脚号、名称 | 无 | 初始化 GPIO 方向为输入 |
| `read_raw()` | 无 | 0 / 1 / -1 | 读取原始电平（0 = 有障碍，1 = 无障碍） |
| `read_blocked()` | 无 | 0 / 1 | 反转逻辑（0 = 无障碍，1 = 有障碍） |
| `cleanup()` | 无 | 无 | 释放 GPIO（unexport） |

**联动逻辑**（嵌入 `mipi_capture_loop` 每帧循环）：

```
读取 ir_left_rear.read_raw() 与 ir_right_rear.read_raw()
→ 更新 car_data['infrared']['left_rear_raw'] 与 ['right_rear_raw']
→ 经 active-low 逻辑反转后写入 car_data['infrared']['left_rear'] 与 ['right_rear']
→ 若左右均触发（均为 0）：rear_alarm=True，rear_alarm_text='后方两侧有障碍'
→ 若仅左后触发：rear_alarm=True，rear_alarm_text='左后方有障碍'
→ 若仅右后触发：rear_alarm=True，rear_alarm_text='右后方有障碍'
→ 若 rear_alarm 为 True：vr_buzzer.on() 触发蜂鸣器告警
```

**前端联动**：倒车影像页面的 radar overlay 从 4 个超声波块改为 2 个红外块（r0 = 左后，r3 = 右后），触发时显示「⚠左」/「⚠右」警告文字，同时 `revWarn` banner 显示 `rear_alarm_text` 对应的文字。

**API 接口**：

- `GET /api/infrared` → 返回 `car_data['infrared']` 字典（含 `left_rear`、`right_rear`、`left_rear_raw`、`right_rear_raw`、`left_rear_gpio`、`right_rear_gpio`）。
- `GET /api/rear` → 返回 `rear_alarm`、`rear_alarm_text`、`left_rear`、`right_rear` 状态。

##### 模块五：离线地图与瓦片服务模块

预先把目标区域 OSM XYZ 瓦片按 `/tiles/{z}/{x}/{y}.png` 目录结构存放，Flask 通过 `send_from_directory` 直出。前端 `<canvas>` 实现平移缩放，无网环境可用。

| 函数 | 输入 | 输出 |
|---|---|---|
| `serve_tile(z, x, y)` | 瓦片坐标 | PNG 图片或 204 |
| `tile_xy(lat, lon, z)` | 经纬度 + 缩放级别 | (x, y) 瓦片坐标 |
| `download_tile(z, x, y)` | 瓦片坐标 | 'ok' / 'skipped' / 'error' |
| `run_preload(zoom_levels, bounds)` | 缩放级别列表 + 地理范围 | 无 |
| `api_geocode(q)` | 搜索关键词 | JSON results[] |

---

## 第三部分 完成情况及性能参数

### 3.1 整体介绍

系统实物由 RDK X5 开发板、IMX219 摄像头模块、有源蜂鸣器模块及供电线组成。开发板通过 Type-C 接口 5V/5A 供电。前视摄像头通过 FPC 软排线连接 MIPI CSI 接口，驾驶位摄像头安装于仪表盘上方朝向驾驶员。蜂鸣器模块插接于 40Pin GPIO 排针的 5V 与 GPIO 引脚，配合板外 NPN 三极管开关电路实现 GPIO 控制。整体布局紧凑，所有功能在单一板卡上完成，可通过 Wi-Fi 或有线网络由任意设备浏览器访问。

| 实物 · 俯视 | 实物 · 侧面 | 实物 · 布线 |
|---|---|---|
| ![实物](assets/hardware/car-16.jpg) | ![实物](assets/hardware/car-17.jpg) | ![实物](assets/hardware/car-19-board.jpg) |

### 3.2 工程成果

**3.2.1 机械成果**：本作品不涉及复杂机械结构，主要成果为开发板的固定安装与摄像头的可调角度支架、显示屏支架的安装。开发板固定于展示底板，摄像头模块通过支架实现前视与驾驶位双角度调节，蜂鸣器模块直接插接 GPIO 排针，无需额外机械固定。

**3.2.2 电路成果**：以 RDK X5 开发板为核心，关键外设连接包括：IMX219 通过 2-lane MIPI CSI FPC 连接板载接口；蜂鸣器由板载 5V 供电、经 NPN 三极管控制通断。整体无需额外 PCB 设计，所有信号连接均通过开发板原生接口与少量板外元件完成。

**3.2.3 软件成果**：包括完整的 Flask Web 服务与前端 HMI 界面。浏览器访问 `http://<board-ip>:8080` 即可打开单页应用，包含前视检测、倒车影像、疲劳检测、哨兵模式、离线地图、手动泊车、车载 MP3、系统设置等入口。

### 3.3 特性成果

| 图 1 倒车影像下右后出现障碍物 | 图 2 车载 MP3 界面 |
|---|---|
| ![倒车影像](assets/screenshots/fig1-reverse-ir-warning.jpg) | ![MP3](assets/screenshots/fig2-mp3-player.jpg) |
| **图 3 哨兵模式下有人物出现** | **图 4 前视检测出现人物** |
| ![哨兵](assets/screenshots/fig3-sentinel-person.jpg) | ![前视](assets/screenshots/fig4-front-detection.jpg) |
| **图 5 离线地图界面** | **图 6 疲劳检测 · 闭眼** |
| ![地图](assets/screenshots/fig5-offline-map.jpg) | ![闭眼](assets/screenshots/fig6-fatigue-eye-closed.jpg) |
| **图 7 疲劳检测 · 打哈欠** | **图 8 设置界面** |
| ![打哈欠](assets/screenshots/fig7-fatigue-yawn.jpg) | ![设置](assets/screenshots/fig8-settings.jpg) |

---

## 第四部分 总结

### 4.1 可扩展之处

在系统后续迭代升级中，我们将依托现有 RDK X5 板端算力拓展更多功能：

1. **离线语音交互**：部署量化压缩后的轻量化 AI 大模型，结合外接麦克风与扬声器硬件，搭建全离线语音交互体系，无需网络即可实现语音控制泊车、切换监测界面、调节告警阈值、查询车辆检测状态。
2. **GPS 定位与轨迹**：加装 GPS 定位模块，实时采集车辆经纬度，对接离线地图完成位置标注、行车轨迹记录。
3. **哨兵分级报警**：补齐哨兵模式完整逻辑，按照人员停留距离、时长划分多级分级报警机制，区分短时路过、长时间逗留等场景差异化触发蜂鸣告警。
4. **人脸识别与本地取证**：额外接入轻量化人脸识别算法，自动区分车主与陌生人员，降低熟人靠近时的误报警，搭配本地录像存储、异常抓拍存档功能，全方位提升驻车安防能力。

### 4.2 心得体会

通过本次项目，我们体验到了一套完整的系统开发流程，积累了十分宝贵的实操经验。在整体思路搭建阶段，小组结合日常开车的安全需求梳理项目整体框架，把图像采集、安全预警、车辆操控、网页显示分成功能要点，提前规划各类硬件的摆放和接线方式，统一用一套程序承载所有功能，提前规避画面卡顿、硬件冲突等问题，搭建出清晰完整的开发思路。

框架确定后，结合行车、倒车、停车防护等真实使用场景，提出多项实用功能，重点解决开车犯困、倒车撞障碍物、车辆停放无人看管等常见安全问题，同时设计网页远程操控小车的功能，兼顾实用性和操作便捷度。

为了将项目成功落地，我们依次完成硬件接线、图像识别程序编写、网页界面制作，开发中遇到画面不流畅、识别误报警、小车操控不灵敏等问题，不断调整优化，共享视频画面减少设备负担，调整识别判定标准降低误报，搭配后方红外感应实现倒车提醒，逐项完成全部设计功能。

整个开发全程依托 RDK X5 开发板完成，这块板子自带充足算力和完整配套资料，图像识别、硬件控制相关工具都现成可用，大幅降低了开发难度，省去大量复杂适配工作。经过这次完整开发，我们学会了从需求到成品的完整设计思路，掌握硬件接线、图像识别、网页控制等实用技能，养成提前规划、逐步调试优化的做事习惯，也明白车载设备稳定、离线可用的重要性，同时意识到了做备份的重要性，减少试错成本，为之后做智能设备相关项目打下扎实基础。

---

## 第五部分 参考文献

1. D-Robotics. RDK X5 开发者指南[EB/OL]. https://developer.d-robotics.cc/rdk_doc/RDK, 2024-2026.
2. D-Robotics. RDK X5 系统镜像与发布说明[EB/OL]. https://developer.d-robotics.cc/rdk_doc/RDK#rdk-x5, 2024-2026.
3. D-Robotics（地瓜机器人）. TogetheROS.Bot 机器人开发框架[EB/OL]. https://developer.d-robotics.cc/tros_doc, 2024.
4. D-Robotics. RDK X5 开发者社区（机器人开发板块）[EB/OL]. https://developer.d-robotics.cc/forum, 2024.
