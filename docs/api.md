# REST API 文档

> 对应最终版 `src/rdk_car_hmi.py`（Flask，`0.0.0.0:8080`），共 29 个路由。除特别注明外均为 `GET`，返回 JSON 或二进制流。

## 1. 页面与视频

| 方法 | 路径 | 参数 | 返回 | 说明 |
|---|---|---|---|---|
| GET | `/` | — | `text/html` | HMI 单页应用（`HMI_HTML`） |
| GET | `/video_feed` | — | `multipart/x-mixed-replace` | MJPEG 视频流，JPEG Q70，帧间隔约 30 ms |
| GET | `/snapshot` | — | `image/jpeg` | 当前最新帧抓拍；无帧时返回占位图 |

## 2. 检测与疲劳

| 方法 | 路径 | 参数 | 返回 | 说明 |
|---|---|---|---|---|
| GET | `/api/detections` | — | `{count, objects[], fps, fatigue{}, …}` | 最新检测结果。`objects[]` 字段：`id`（COCO 类别号）、`cls`（人/车辆/障碍物）、`label`（英文类名）、`score`、`bbox:[x1,y1,x2,y2]`、`distance_m`、`vr_alarm` |
| GET | `/api/fatigue` | — | `fatigue` 子集 | 字段：`face`、`ear`、`mar`、`blinks`、`yawns`、`perclos`、`state`（normal / yawning / drowsy）、`alarm`、`eye_closed`、`mouth_open`、`drowsy_hold_ms`、`have_face_mesh` |
| GET | `/api/fatigue/ack` | — | `{ok, silenced, acked}` | 确认本轮疲劳报警：关闭蜂鸣器、清 `alarm` 并标记已确认；驾驶员恢复后自动复位 |

## 3. 车况、红外与倒车

| 方法 | 路径 | 参数 | 返回 | 说明 |
|---|---|---|---|---|
| GET | `/api/car_data` | — | `car_data` | 车况：`speed`、`battery`、`gear`、`signal_left/right`、`radar[4]`、`warning`、`warning_text`、`mode`、`temp`、`weather`、`fuel`、`odo`、`infrared{}`、`rear_alarm`、`rear_alarm_text` |
| GET | `/api/infrared` | — | `car_data.infrared` | `left_rear`、`right_rear`（0 无障碍 / 1 有障碍）、`left_rear_raw`、`right_rear_raw`（原始电平，0 = 有障碍）、`left_rear_gpio`(399)、`right_rear_gpio`(400) |
| GET | `/api/rear` | — | `{rear_alarm, rear_alarm_text, left_rear, right_rear}` | 倒车红外报警状态，`rear_alarm_text` 为「左后方有障碍 / 右后方有障碍 / 后方两侧有障碍」 |
| GET | `/api/navigate` | `page` | `{ok:true}` | 将当前页面写入 `car_data.screen` |

## 4. 哨兵模式

| 方法 | 路径 | 参数 | 返回 | 说明 |
|---|---|---|---|---|
| GET | `/api/sentinel` | `on=0\|1` | `{sentinel_mode, fatigue_paused}` | 开关哨兵模式；开启时暂停疲劳检测 |
| GET | `/api/sentinel_buzzer` | `on=0\|1\|toggle` | `{ok, on}` | 哨兵蜂鸣器开关；`toggle` 关闭时立即消音 |

## 5. 底盘控制与车灯

| 方法 | 路径 | 参数 | 返回 | 说明 |
|---|---|---|---|---|
| GET | `/api/car/control` | `action`=forward\|backward\|turn_left\|turn_right\|stop，`speed`（可选，10–100） | `{ok, action, speed}` | 调用 `car_control.Car` 驱动 L298N；模块不可用时返回 `{ok:false, msg:"car control not available ..."}` |
| GET | `/api/headlight` | `on=0\|1\|toggle` | `{ok, on, gpios}` | 车灯开关，控制 GPIO 402、387 |
| GET | `/api/_debug_buzzer_status` | — | `{ok, alarm_set, thread_alive, thread_ident, gpio_value}` | 调试：蜂鸣器线程与 GPIO 状态 |
| GET | `/api/_debug_buzzer` | `on=0\|1` | `{ok, gpio, value}` | 调试：强制驱动蜂鸣器验证接线 |

## 6. 视距标定

| 方法 | 路径 | 参数 | 返回 | 说明 |
|---|---|---|---|---|
| POST | `/api/calibrate_focal` | `distance_m`（默认 2.0）、`real_h_m`（默认 1.7） | `{ok, focal_y_px, distance_m, real_h_m, bbox_h_px}` | 取当前帧中最大「人」目标 bbox 高度反推焦距，写入 `/root/focal.json`；未检测到人（bbox 高度 < 10 px）时返回 `{ok:false, msg:"no person detected"}` |

## 7. 离线地图与瓦片

| 方法 | 路径 | 参数 | 返回 | 说明 |
|---|---|---|---|---|
| GET | `/tiles/<z>/<x>/<y>.png` | 瓦片坐标 | PNG / 204 | 优先读 `/userdata/map_tiles/{z}/{x}/{y}.png`；缺失时按 OSM 多源顺序下载并缓存，全部失败返回 204 |
| GET | `/leaflet/<path>` | — | 静态文件 / 302 | 直出 `/userdata/leaflet`；缺失时 302 到 `https://unpkg.com/leaflet@1.9.4/dist/` |
| GET | `/api/tile_stats` | — | `{total_tiles, size_bytes, size_mb, by_zoom}` | 本地瓦片统计 |
| GET | `/api/preload_tiles` | `zoom`=full（8–16）\|quick（10–14）\|street（14–16）\|单个级别，`scope`=city（默认）\|core | `{ok, message, zoom_levels, estimated_tiles}` | 启动后台预载线程；已在运行时返回 `{ok:false}` |
| GET | `/api/preload_progress` | — | `{running, total, downloaded, skipped, errors, current_zoom, start_time, message}` | 预载进度 |
| GET | `/api/stop_preload` | — | `{ok, message}` | 中止预载 |
| GET | `/api/geocode` | `q` | `{results:[{lat, lon, name, city, state, country, display}]}` | 调用 Photon API（`photon.komoot.io`）地点搜索，需要外网 |

## 8. 设置与娱乐

| 方法 | 路径 | 参数 | 返回 | 说明 |
|---|---|---|---|---|
| GET | `/api/settings` | — | `{volume, brightness}` | 当前音量 / 亮度 |
| GET | `/api/set_volume` | `val`（0–100，默认 70） | `{ok, volume}` | 写入 `settings` 并执行 `amixer set DAC <v>%` |
| GET | `/api/set_brightness` | `val`（0–100，默认 80） | `{ok, brightness}` | 写入 `/sys/class/backlight/*/brightness`（按 `max_brightness` 换算） |
| GET | `/api/demo` | `on=0\|1` | `{demo}` | 演示模式开关（无摄像头 / 模型时使用模拟数据） |
| GET | `/api/music_list` | — | `[{title, file, path}]` | 扫描 `/music` 下 mp3 / wav / flac / ogg / aac 文件 |

## 9. 调用示例

```bash
# 开启哨兵模式并静音哨兵蜂鸣器
curl "http://<board-ip>:8080/api/sentinel?on=1"
curl "http://<board-ip>:8080/api/sentinel_buzzer?on=0"

# 手动泊车：前进 60% 速度，1 秒后停止
curl "http://<board-ip>:8080/api/car/control?action=forward&speed=60"
curl "http://<board-ip>:8080/api/car/control?action=stop"

# 焦距标定：人在 2 米处
curl -X POST "http://<board-ip>:8080/api/calibrate_focal?distance_m=2.0&real_h_m=1.7"

# 快速预载核心城区 z10–z14 瓦片
curl "http://<board-ip>:8080/api/preload_tiles?zoom=quick&scope=core"

# 确认疲劳报警
curl "http://<board-ip>:8080/api/fatigue/ack"
```
