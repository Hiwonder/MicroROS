# ESP32 话题 / 服务速查

传输：uXRCE-DDS（CDR）· Agent：`UDP:8888` · 同车统一 `ROS_DOMAIN_ID`  
控制：上位机逆解，ESP32 订 `/motor_cmd` 跟速

不经 ESP32：`/odom`、`/odom_raw`、`/scan_raw`、`/scan`（上位机解析/滤波/融合）

雷达：ESP32 只上发 UART **原始字节** `/esp32_scan`；上位机 `sclidar_topic` 解协议发 `/scan_raw`，再经 `laser_filters` 得 `/scan`。

摄像头：ESP32 经 micro-ROS 直接发 `/usb_cam/image_raw`（`sensor_msgs/Image`），上位机订阅即可。  
HTTP 预览（bringup 启 `web_video_server`）：`http://<本机IP>:8080/stream?topic=/usb_cam/image_raw`

> 下表接口由 ESP32（micro-ROS）提供。  
> 消息定义见 [`ros2_ws/src/driver/ros_robot_controller_msgs`](../../ros2_ws/src/driver/ros_robot_controller_msgs/)（与 ESP32 CDR 对齐）。  
> **Agent 与 ESP32 必须字段类型/顺序一致**（CDR 字节布局），否则会出现序列化长度不匹配、订阅无数据或服务调用失败。

---

# 〇、多机 / Client 隔离

同网多车时，**域隔离 + 网络通道隔离**一起用，避免一个 Agent 串控多台 Client。

## Agent 端（`.typerc`）

| 变量 | 作用 |
|------|------|
| `ROS_DOMAIN_ID` | 上位机 ROS 2 图隔离；**一车一域**，须与 Client `domain_id` **一致**（合法范围 **0–232**） |
| `MICROROS_AGENT_PORT` | Agent 监听端口；多 Agent 时各车不同端口 |

改完后重新 `source .typerc` 再启 Agent / 上位机节点。

## Client 端（ESP32）

**1. 域同步** — `rcl_init_options_set_domain_id(domain_id)`，未设置时默认为 **`0`**；合法范围 **0–232**。上层改 `.typerc` **不会**改 Client 固件里的域。

XRCE/UDP：WiFi、IP、端口对即可连上 Agent，与域是否一致无关。进 DDS 后能否和上位机互通，取决于域是否对齐：

| 条件 | 结果 |
|------|------|
| `ROS_DOMAIN_ID` 与 Client `domain_id` **一致**（均在 0–232） | 话题/服务互通 |
| **不一致** | 会话可能仍在，但话题/服务互不可见 |

**2. 网络通道隔离** — `set_microros_wifi_transports(ssid, password, agent_ip, agent_port)`：指定 WiFi 与 Agent IP/UDP 端口（`agent_port` 与 `MICROROS_AGENT_PORT` 一致）；只连本车热点与本车 Agent，物理上进不了别车。

| 层 | 手段 | 效果 |
|----|------|------|
| DDS 域 | Agent/`ROS_DOMAIN_ID` 与 Client `domain_id` 对齐（0–232） | 话题/服务隔离或互通 |
| 网络 | `set_microros_wifi_transports`（WiFi + Agent IP:port） | Client 只连指定通道，防串 Agent |

---

# 一、话题（Topic）

## 1.1 话题总表

### 订阅（上位机 → ESP32）

| 话题 | 类型 | 频率 | 用途 | 必选 |
|------|------|------|------|------|
| `/motor_cmd` | `ros_robot_controller_msgs/MotorsState` | **50 Hz** | 接收各轮目标速度（id→速度） | ✅ |
| `/ros_robot_controller/pwm_servo/set_state` | `ros_robot_controller_msgs/SetPWMServoState` | 按需 | 设置云台 / 机械臂 PWM 位置 | ✅ |
| `/ros_robot_controller/set_buzzer` | `ros_robot_controller_msgs/BuzzerState` | 按需 | 控制蜂鸣器鸣响 | 可选 |

### 发布（ESP32 → 上位机）

| 话题 | 类型 | 频率 | 用途 | 必选 |
|------|------|------|------|------|
| `/battery` | `std_msgs/UInt16` | **1–2 Hz** | 持续上报电池电压（mV） | ✅ |
| `/imu_raw` | `sensor_msgs/Imu` | **≥50 Hz** | 上报原始 IMU 加速度/角速度 | ✅ |
| `/usb_cam/image_raw` | `sensor_msgs/Image` | **~10 Hz** | 上报摄像头图像 | ✅ |
| `/esp32_scan` | `std_msgs/UInt8MultiArray` | 按串口流量 | 上报雷达 UART **原始字节流**（不解析） | 雷达接 ESP32 时 |
| `/line_sensors` | `std_msgs/Int32` | **~20 Hz** | 上报四路巡线开关量 | ✅ |

> 雷达链路（上位机）：`/esp32_scan` → `sclidar_topic` → `/scan_raw`（`LaserScan`）→ `laser_filters` → `/scan`  
> ESP32 **不发** `/scan_raw` / `/scan`。

## 1.2 订阅详情

### `/motor_cmd`（50 Hz）— 轮速指令

用途：上位机已完成运动学逆解，按 **id→速度** 下发；ESP32 按 id 跟速驱动。

`MotorsState`：`data[]`，每项 `MotorState`：

| 字段 | 类型 | 说明 |
|------|------|------|
| `id` | `uint8` | 轮号 1–4 |
| `speed` | `float32` | 目标线速度 m/s |

轮号：

| id | 位置 |
|----|------|
| `1` | 右轮（差速驱动轮 / 麦轮右后） |
| `2` | 左轮（差速驱动轮 / 麦轮左后） |
| `3` | 左前（仅麦轮） |
| `4` | 右前（仅麦轮） |

- **麦轮**：`{1: v, 2: v, 3: v, 4: v}`（四轮都发）
- **差速**：`{1: -v_r, 2: v_l}`（只用驱动轮 1、2）

例（麦轮）：`data: [{id: 1, speed: -0.1}, {id: 2, speed: 0.1}, {id: 3, speed: 0.1}, {id: 4, speed: 0.1}]`  
例（差速）：`data: [{id: 1, speed: -0.2}, {id: 2, speed: 0.2}]`

### `/ros_robot_controller/pwm_servo/set_state`（按需）— 云台 / 机械臂

用途：控制云台 / 机械臂 PWM（id **1–4**）。

`SetPWMServoState`：

| 字段 | 类型 | 说明 |
|------|------|------|
| `state[]` | `PWMServoState[]` | 舵机状态列表 |
| `duration` | `float32` | 运动时间 s |

`PWMServoState`：

| 字段 | 类型 | 说明 |
|------|------|------|
| `id[]` | `uint8[]` | 舵机 id |
| `position[]` | `uint16[]` | 脉宽，中位 **1500**，约 900–2100 |
| `offset[]` | `int16[]` | 可选偏移 |

本机常用 id（与 `servo_controller.yaml` 一致）：`1`/`2`=机械臂 · `3`=pan · `4`=tilt

常用姿态（脉宽，对应 id 1–4）：进入 `[1200, 1500, 1500, 1500]` · 退出 `[1200, 1500, 1500, 1500]`（按实际调）

### `/ros_robot_controller/set_buzzer`（按需）— 蜂鸣器

用途：上位机控制板端蜂鸣器按指定频率、时长、间隔鸣响。

`BuzzerState`：`enable` + `data[]`（`BuzzerControl`）

| 字段 | 类型 | 说明 |
|------|------|------|
| `enable` | `bool` | `true` 按 `data` 鸣响 / `false` 关闭 |
| `data[]` | `BuzzerControl[]` | 鸣响参数列表 |

`BuzzerControl`：

| 字段 | 类型 | 说明 |
|------|------|------|
| `freq` | `uint16` | 频率 Hz |
| `on_time` | `float32` | 单次鸣响时间 s |
| `off_time` | `float32` | 鸣响间隔时间 s |
| `repeat` | `uint16` | 鸣响次数 |

例：`enable=true` · `data: [{freq: 1900, on_time: 0.2, off_time: 0.01, repeat: 1}]`

## 1.3 发布详情

### `/battery`（1–2 Hz）— 电池电压

用途：持续上报当前电池电压，供上位机显示与低压判断。

`UInt16` · `data`：电压，单位 **mV**（如 `12100` = 12.1 V）  
与低压报警阈值 `set: 9000`（mV）单位一致

### `/imu_raw`（≥50 Hz）— 原始 IMU

用途：给上位机做姿态/融合（上位机再发 `/imu`）。

`Imu`，`frame_id=imu_link`  
`orientation` 全 0 · `angular_velocity` rad/s · `linear_acceleration` m/s²  
不发 `/imu`

### `/usb_cam/image_raw`（~10 Hz）— 摄像头图像

用途：经 micro-ROS 直接上报摄像头画面，上位机订阅即可。  
HTTP 预览（bringup 默认启 `web_video_server`）：`http://<本机IP>:8080/stream?topic=/usb_cam/image_raw`

`sensor_msgs/Image` · 话题名固定 `/usb_cam/image_raw`

### `/esp32_scan`（按串口流量）— 雷达 UART 原始字节

用途：ESP32 从雷达串口读到的**原始协议字节**原样上发；上位机 `sclidar_ros2`（`sclidar_topic`）按雷达协议解析后发 `/scan_raw`，再滤波得 `/scan`。

`std_msgs/UInt8MultiArray` · `data[]`：连续 UART 字节，与雷达串口协议字节流一致（无额外帧头/封装）  
- 波特率与机型对齐（如 M1CT_TOF/D2：`230400`，上位机 `version:=4`）  
- 可分包发送；上位机侧缓冲拼接后再解包  
- `frame_id` 由上位机解析节点填写（默认 `lidar_frame`）

ESP32 **不解析**点云，**不发** `/scan_raw` / `/scan`

### `/line_sensors`（~20 Hz）— 四路巡线

用途：上报四路红外是否压到线。

`Int32` · `data`：单个 int，四路编号 `0/1/2/3`，第 n 路对应 `1 << n`

例：仅第 **2** 路亮、其它全灭 → `data = 4`（`1 << 2`）；仅第 1 路亮 → `data = 2`（`1 << 1`）

## 1.4 话题消息类型（与 ESP32 CDR 对齐）

```text
ros_robot_controller_msgs/MotorsState         MotorState[] data
ros_robot_controller_msgs/MotorState          uint8 id · float32 speed
ros_robot_controller_msgs/SetPWMServoState    PWMServoState[] state · float32 duration
ros_robot_controller_msgs/PWMServoState       uint8[] id · uint16[] position · int16[] offset
ros_robot_controller_msgs/GetPWMServoCmd      uint8 id · uint8 get_position · uint8 get_offset
ros_robot_controller_msgs/BuzzerState         bool enable · BuzzerControl[] data
ros_robot_controller_msgs/BuzzerControl       uint16 freq · float32 on_time · float32 off_time · uint16 repeat
std_msgs/Int32                               data
std_msgs/UInt16                              data                 # 电压 mV
std_msgs/UInt8MultiArray                     layout · data[]     # 雷达 UART 原始字节 /esp32_scan
sensor_msgs/Image                             header · height · width · encoding · data
sensor_msgs/Imu                               header · orientation · angular_velocity · linear_acceleration · *_covariance[9]
```

> `/scan_raw`（`sensor_msgs/LaserScan`）、`/scan` 由**上位机**发布，不在 ESP32 话题表内。

完整 `.msg` 文件：[`ros2_ws/src/driver/ros_robot_controller_msgs`](./ros2_ws/src/driver/ros_robot_controller_msgs/)

---

# 二、服务（Service）

## 2.1 服务总表

| 服务 | 类型 | 用途 | 必选 |
|------|------|------|------|
| `/esp32/status` | `std_srvs/Trigger` | 探测板端是否已启动（成功即 `true`） | ✅ |
| `/esp32/low_voltage_alarm` | `ros_robot_controller_msgs/LowVoltageAlarm` | 低压报警开/关、设阈值、读状态 | ✅ |
| `/esp32/calibration` | `std_srvs/Trigger` | 触发板端校准 | 可选 |
| `/ros_robot_controller/pwm_servo/get_state` | `ros_robot_controller_msgs/GetPWMServoState` | 读取云台 / 机械臂 PWM 脉宽与偏差 | ✅ |

## 2.2 服务详情

### `/esp32/status` — 板端是否启动

用途：上位机探测 ESP32 是否已启动并挂上 micro-ROS。电压请订 `/battery`。

请求：空  
响应：`bool success`（请求成功且板端就绪固定返回 `true`）· `string message` 可空

> 能调通且 `success=true` → 已启动；服务调用失败（超时/无此服务）→ 未启动。

### `/esp32/low_voltage_alarm` — 低压报警

用途：开启/关闭板端低压报警、设置报警阈值、读取当前启用状态与阈值。

请求（字典字段，无 `cmd`）：

| 字段 | 类型 | 说明 |
|------|------|------|
| `enable` | `bool` | `true` 开启 / `false` 关闭 |
| `set` | `uint16` | 报警阈值 mV（如 `9000`） |
| `read` | `string` | 读状态发 `"NULL"`；开/关、设阈值时发 `""` |

解析约定：`read=="NULL"` → 读状态；`elif set>0` → 设阈值；`else` → 按 `enable` 开/关。

响应（当前值）：

| 字段 | 类型 | 说明 |
|------|------|------|
| `enable` | `bool` | 当前报警是否启用 |
| `set` | `uint16` | 当前报警阈值 mV |

示例：

```text
开启:  {enable: true,  set: 0,    read: ""}     → {enable: true,  set: <当前阈值>}
关闭:  {enable: false, set: 0,    read: ""}     → {enable: false, set: <当前阈值>}
设阈值: {enable: false, set: 9000, read: ""}     → {enable: <当前>, set: 9000}
读取:  {enable: false, set: 0,    read: "NULL"} → {enable: true/false, set: <当前阈值>}
```

### `/esp32/calibration` — 板端校准

用途：上位机触发一次板端校准流程。

请求：空  
响应：`bool success` · `string message`

### `/ros_robot_controller/pwm_servo/get_state` — 读云台 / 机械臂

用途：查询云台、机械臂当前脉宽与偏差（按 id：**1–4**）。

请求：`cmd[]`（`GetPWMServoCmd`）

| 字段 | 类型 | 说明 |
|------|------|------|
| `id` | `uint8` | 舵机 id（1–4） |
| `get_position` | `uint8` | 非 0 则读取脉宽 |
| `get_offset` | `uint8` | 非 0 则读取偏差（offset） |

可只读脉宽、只读偏差，或两者都读。

响应：`success` · `state[]`（`PWMServoState`，字段类型同上：`uint8[] id` / `uint16[] position` / `int16[] offset`）

例：读 id=1 的脉宽+偏差 → `cmd: [{id: 1, get_position: 1, get_offset: 1}]`  
例：只读 id=2 偏差 → `cmd: [{id: 2, get_position: 0, get_offset: 1}]`

## 2.3 服务消息类型

```text
std_srvs/Trigger
  ---
  bool success
  string message

ros_robot_controller_msgs/LowVoltageAlarm
  bool enable
  uint16 set                    # mV
  string read                   # 读时 "NULL"；其它 ""
  ---
  bool enable                   # 当前是否启用
  uint16 set                    # 当前阈值 mV

ros_robot_controller_msgs/GetPWMServoState
  GetPWMServoCmd[] cmd          # uint8 id · uint8 get_position · uint8 get_offset
  ---
  bool success
  PWMServoState[] state         # uint8[] id · uint16[] position · int16[] offset
```

完整 `.srv` / `.msg` 文件：[`ros2_ws/src/driver/ros_robot_controller_msgs`](./ros2_ws/src/driver/ros_robot_controller_msgs/)
