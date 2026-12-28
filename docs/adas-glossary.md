# ADAS 术语对照表

> 整理自项目调研阶段收集的两张参考图（来源：知乎 @小七汽车冷知识，2026-06-28 保存）。用于统一功能命名、对照本项目的功能定位；**表中 ADAS 术语为该图收录的行业通用条目，不代表「域枢」实现了全部功能**。

![ADAS 信息辅助类技术](assets/adas/adas-info-aid.jpg)

![ADAS 控制辅助类技术](assets/adas/adas-control-aid.jpg)

## 1. 信息辅助类技术

| 缩写 | 英文 | 中文 | 与本项目的关系 |
|---|---|---|---|
| LDW | Lane Departure Warning | 车道偏离警示系统 | 未实现（可基于前视 YOLOv5s 扩展车道线检测） |
| FCW | Forward Collision Warning | 前向碰撞预警系统 | **部分对应**：前视目标检测 + 单目测距，距离 < 0.5 m 蜂鸣告警 |
| BSD | Blind Spot Detection | 盲区检测系统 | **近似对应**：倒车影像 + 双路后向红外避障，检测后方障碍并报警 |
| TSR | Traffic Sign Recognition | 交通标志识别 | 未实现（YOLOv5s 可识别 stop sign 等 COCO 相关类别） |
| DDW | Driver Drowsiness Warning | 驾驶员疲劳预警 | **对应**：FaceMesh 468 点 EAR/MAR，闭眼 ≥ 1.5 s 报警 |
| DFMS | Driver Fatigue Monitor System | 疲劳驾驶预警系统 | **对应**：闭眼 + 30 s 内 ≥ 3 次哈欠触发报警，PERCLOS 统计 |
| LCA | Lane Change Assistance | 变向辅助系统（车道保持系统） | 未实现 |
| NVS | Night Vision System | 夜视系统 | 未实现 |
| ALC | Adaptive Light Control | 自适应灯光控制 | 未实现（仅支持 HMI 手动开关车灯） |
| AVM | Around View Monitoring | 360° 全景影像系统 | **部分对应**：倒车影像 + 红外方位提示，非 360° 环视拼接 |

## 2. 控制辅助类技术

| 缩写 | 英文 | 中文 | 与本项目的关系 |
|---|---|---|---|
| ACC | Adaptive Cruise Control | 自适应巡航系统 | 未实现 |
| AEB | Autonomous Emergency Braking | 自动紧急制动系统 | 未实现（当前为蜂鸣告警，未联动制动） |
| LKA | Lane Keeping Assistance | 车道保持系统 | 未实现 |
| ISA | Intelligent Speed Adaptation | 智能车速控制（电子警察系统） | 未实现 |
| APA | Automatic Parking Assistance | 自动泊车系统 | **部分对应**：Web 虚拟 D-pad 手动泊车 + PWM 调速（手动远程，非自动泊车） |
| TJA | Traffic Jam Assistant | 交通拥堵辅助系统 | 未实现 |
| PCS | Pre-Collision System | 预碰撞系统 | 未实现（告警侧由视距感知覆盖） |
| PDS | Pedestrian Detection System | 人行检测系统 | **对应**：YOLOv5s 检测「人」并估算距离，触发蜂鸣 |
| RS | Remote Summon | 远程召唤 | 未实现（可通过 `/api/car/control` 扩展） |
| AFL | Adaptive Front-Lighting | 智能大灯控制 | 未实现（仅手动车灯开关） |

## 3. 对照结论

本项目已落地的 ADAS 相关能力集中在 **信息辅助类**（FCW / DDW / DFMS / PDS / BSD 近似 / AVM 近似）与 **低速远程控制**（APA 近似），定位是「座舱内多模态感知与告警」，不涉及 ACC、AEB、LKA 等纵向 / 横向控制辅助。报告「应用领域」中提到的 DMS、ADAS、哨兵模式，即对应上表 DDW / DFMS、FCW / PDS / BSD 与驻车安防场景。
