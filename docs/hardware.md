# 硬件与接线

> 整理自作品报告与最终版代码（`src/rdk_car_hmi.py`）。GPIO 编号为 RDK X5 sysfs 编号，即 `/sys/class/gpio/gpioN`。

## 1. 物料清单

| 类别 | 型号 / 规格 | 数量 | 说明 |
|---|---|---|---|
| 主控 | RDK X5 开发板（旭日 5 SoC，8×Cortex-A55，10 TOPS BPU，4 GB LPDDR4） | 1 | 板载 Wi-Fi 6、千兆网口、4×USB 3.0、2×2-lane MIPI CSI、40Pin GPIO、CAN FD |
| 摄像头 | IMX219 MIPI CSI 模组（FPC 软排线） | 1 | 1920×1080@30fps，ISP 输出 NV12 |
| 底盘驱动 | L298N 双 H 桥模块 | 1 | 外部 7–12 V 供电 |
| 电机 | TT 直流减速电机 | 2 | 左右各一，驱动车轮 |
| 蜂鸣器 | 有源蜂鸣器 | 1 | 5 V 供电，NPN 三极管驱动 |
| 三极管 / 电阻 | NPN（如 S8050）、1 kΩ | 1 组 | 蜂鸣器开关电路 |
| 红外避障 | LM393 红外避障模块 | 2 | 3.3 V，active-low 数字输出（板载 10 kΩ 上拉） |
| 车灯 | LED 车灯 | 2 | 经限流电阻接 GPIO |
| 电源 | Type-C 5V/5A（板卡）；2×18650 锂电池组（底盘） | — | 建议共地 |
| 结构 | 亚克力展示底板、铜柱、摄像头支架、黄色卡扣 | — | 模块化搭积木固定 |

## 2. GPIO 分配

| 功能 | GPIO | 方向 | 有效电平 | 代码位置 |
|---|---|---|---|---|
| 蜂鸣器 | 401 | 输出 | active-low（0 响 / 1 静音） | `BUZZER_GPIO`、`class Buzzer` |
| 车灯（正极） | 402、387 | 输出 | HIGH 点亮 | `HEADLIGHT_GPIOS`、`class Headlight` |
| 红外 · 左后 | 399 | 输入 | active-low（0 = 有障碍） | `IR_LEFT_REAR_GPIO`、`class InfraredRadar` |
| 红外 · 右后 | 400 | 输入 | active-low（0 = 有障碍） | `IR_RIGHT_REAR_GPIO` |
| L298N 方向 | 由 `car_control` 封装 | 输出 | 高低电平组合 | `car_control.py`（外部模块） |
| L298N 使能 PWM | 由 `car_control` 封装 | PWM | 占空比 10%–100% | `car_control.py`（外部模块） |

> 早期文档中出现过 GPIO 380 / GPIO17 等说法，为不同底盘接线阶段的记录；请以最终代码的 sysfs 编号为准（蜂鸣器 401，车灯 402 + 387，红外 399 / 400）。

## 3. 供电与接线

```
Type-C 5V/5A ──▶ RDK X5
                  ├─ GPIO 401 ──────▶ NPN 开关电路 ──▶ 有源蜂鸣器（5V）
                  ├─ GPIO 402 / 387 ─▶ LED 车灯
                  ├─ GPIO 399 / 400 ◀─ 左后 / 右后红外模块（3.3V 供电）
                  └─ 4×GPIO + 2×PWM ─▶ L298N ──▶ TT 电机 ×2
2×18650（7.4V）──▶ L298N 外部电源（与 RDK X5 共地）
```

**要点**

- **共地**：RDK X5 的 GND 必须与 L298N、红外模块、蜂鸣器驱动电路的 GND 相连，否则电平不可靠。
- **蜂鸣器**：VCC 接板载 5V，GND 经 NPN 三极管集电极-发射极接地，基极经 1 kΩ 接 GPIO 401；GPIO 输出 HIGH 时三极管截止（静音），LOW 时导通（鸣响），与代码 active-low 一致。
- **红外模块**：VCC / GND 接扩展板 3.3V 电源，OUT 直连 GPIO 399 / 400；模块已有 10 kΩ 上拉到 VCC，无需分压，不要接 5V 供电以免输出电平超过 3.3V。
- **车灯**：LED 正极经限流电阻接 GPIO 402，负极接 GND（或由 402、387 分别控制两路 LED），HIGH 点亮。
- **L298N**：外部 7–12V 接 `+12V` 与 `GND`，OUT1/OUT2 接左电机，OUT3/OUT4 接右电机，ENA/ENB 接 PWM；RDK 的 4 路方向线接 IN1–IN4。底盘驱动引脚定义在板端 `car_control.py` 中。

## 4. 电路原理图与 PCB

| 原理图 1 | 原理图 2 |
|---|---|
| ![](assets/circuit/schematic-01.png) | ![](assets/circuit/schematic-02.png) |
| **原理图 3** | **原理图 4** |
| ![](assets/circuit/schematic-03.png) | ![](assets/circuit/schematic-04.png) |

![PCB 3D 预览](assets/circuit/pcb-3d.png)

## 5. 机械结构

- 开发板通过四角铜柱固定在亚克力展示底板上，Type-C 口与 GPIO 排针朝外，方便接线。
- 摄像头固定在小车前端，镜头朝正前方，用黄色卡扣锁紧；通过支架可调俯仰角。
- 两个 TT 电机固定在底板底部两侧，直接或经联轴器驱动车轮；L298N 固定在底板就近位置。
- 蜂鸣器模块用杜邦线接至 40Pin 排针的 5V 与 GPIO；红外模块分别装在车尾左、右两侧，探头朝后。
- 所有模块均为标准件，无需 CNC 加工或 3D 打印。

## 6. 实物图集

| 整车 | 俯视 | 前视 |
|---|---|---|
| ![car-14](assets/hardware/car-14.jpg) | ![car-15](assets/hardware/car-15.jpg) | ![car-03](assets/hardware/car-03-front.jpg) |
| **底盘与主板** | **主板布线** | **摄像头安装** |
| ![car-22](assets/hardware/car-22-chassis.jpg) | ![car-19](assets/hardware/car-19-board.jpg) | ![car-06](assets/hardware/car-06-camera.jpg) |
| **侧面** | **前侧 45°** | **车载屏幕** |
| ![car-16](assets/hardware/car-16.jpg) | ![car-17](assets/hardware/car-17.jpg) | ![car-07](assets/hardware/car-07-stickers.jpg) |
| **布线特写** | **支架与固定** | **装配完成** |
| ![car-01](assets/hardware/car-01-wiring.jpg) | ![car-02](assets/hardware/car-02-mount.jpg) | ![car-15](assets/hardware/car-15.jpg) |
| **蜂鸣器与元件特写** | **车机主界面（板载屏幕）** | **整车俯视** |
| ![car-04](assets/hardware/car-04-buzzer.jpg) | ![car-05](assets/hardware/car-05-screen.jpg) | ![car-18](assets/hardware/car-18-top.jpg) |
| **主板与接线特写** | | |
| ![car-21](assets/hardware/car-21-closeup.jpg) | | |

## 7. 接线自检

```bash
# 蜂鸣器：强制鸣响 / 停止（需先启动主程序）
curl "http://<board-ip>:8080/api/_debug_buzzer?on=1"
curl "http://<board-ip>:8080/api/_debug_buzzer?on=0"

# 查看蜂鸣器线程与 GPIO 电平
curl "http://<board-ip>:8080/api/_debug_buzzer_status"

# 红外状态（遮挡左后 / 右后模块，对应字段应变为 1）
curl "http://<board-ip>:8080/api/infrared"

# 车灯开关
curl "http://<board-ip>:8080/api/headlight?on=toggle"
```
