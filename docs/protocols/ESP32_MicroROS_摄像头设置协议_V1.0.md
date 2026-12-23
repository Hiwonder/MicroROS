# ESP32-S3 micro-ROS 摄像头设置/查询协议 V1.0

> 链路：**ROS 2 上位机 →(micro-ROS)→ ESP32-S3 →(I2C1)→ 摄像头（ESP32-P4 从机 0x28）**
> 依据：`IIC_Protocol_261019v2.md`（摄像头侧协议）、`ESP32_MicroROS_串口配置与状态协议_V1.0.md`（本项目协议风格基准）
> 状态：**已实现并编译通过，尚未烧录**（板子未接到构建机）

---

## 一、职责划分（最终形态）

| 能力 | 通道 | 理由 |
| --- | --- | --- |
| **设置 / 转发**（图像质量、摄像头自己的 agent IP/端口/域号） | **ROS 服务** `/esp32/camera_config` | 与既有的"配网成功 → 发一份给摄像头"同一条路径，属于写入类动作，需要明确的成功/失败应答 |
| **查询**（状态、IP、版本、当前质量…） | **串口 JSON** `get_camera`（UART0） | 只读、无副作用，走串口零 ROS 资源开销，一次调用返回全部可查询内容 |

> 配网凭据（`AP_ID`/`AP_KEY`/`AP_Operation:1`）仍由既有逻辑在**进入 AP/STA 模式时自动转发**，不在本协议范围内。

---

## 二、摄像头侧协议要点（必须遵守）

| 命令 | 作用 | 读响应 |
| --- | --- | --- |
| `{"AP_ID":"<ssid>"}` / `{"AP_KEY":"<pwd>"}` / `{"AP_Operation":1/2}` | 配网 | 无（32 字节 0） |
| **`{"AP_Operation":3}`** | 查询联网状态 | **`{"STATE":<n>}`** |
| `{"ROS_IP":…}` / `{"ROS_PORT":…}` / `{"ROS_ID":…}` | 暂存 agent 参数 | 无 |
| `{"ROS_Operation":1}` | 提交暂存值到摄像头 NVS | 无 |
| **`{"BASIC_INFO":1}`** | 查询基本信息 | **大 JSON** |
| **`{"CAM_QUALITY":<n>}`** | 设置 JPEG 质量（立即生效） | 无 |

**六条硬约束**：

1. 只有 `AP_Operation=3` 与 `BASIC_INFO` 有有效读响应；其余命令读回 **32 字节 0 属正常**。
2. 写与读之间必须留间隔（实现里取 **10 ms**）：摄像头在 FreeRTOS 任务里异步解析。
3. `{"BASIC_INFO":1}` / `{"ROS_Operation":1}` 走**精确字符串比较** → 不能带 `\n`、空格。
4. 字符串字段带双引号，数值字段是裸整数。
5. 命令缓冲 100 字节（最大有效 99）；响应缓冲 100 字节。
6. `STATE`：`0`=开始联网、`1`=连接成功、`2`=失败、`4`=验证中、`8`=AP 模式运行中。**只有 `1` 与 `8` 是稳态**，判断成败只看稳态。

### ⚠️ 实现时发现的坑

1. **`ROS_ID` 的"未设置"哨兵是 `-1`**，而 `0` 是合法域号。所以**只改质量时，`ros_id` 必须显式传 `-1`**，否则会被当成"把摄像头域号设为 0"。

---

## 三、ROS 服务：`/esp32/camera_config`（设置）

**类型**：`ros_robot_controller_msgs/srv/CameraConfig`

```
# 请求：留默认值表示"该项不改"
uint16 quality        # 0 = 不改；1~100 = 设置 JPEG 质量
string ros_ip         # "" = 不改；否则写入摄像头保存的 agent IP
uint16 ros_port       # 0 = 不改
int32  ros_id         # -1 = 不改
bool   set_namespace  # false = 不改命名空间；true = 写入 ros_namespace
string ros_namespace  # 仅当 set_namespace=true 时生效；"" = 根命名空间，如 "/robot_1"
---
bool   success
string message
```

### 请求 → I2C 命令映射

| 请求字段 | 条件 | 发出的命令 |
| --- | --- | --- |
| `quality` | `1 ≤ quality ≤ 100` | `{"CAM_QUALITY":<quality>}`（**只写不读**） |
| `ros_ip` | 非空（≤16 字符） | `{"ROS_IP":"<ip>"}` |
| `ros_port` | 非 0 | `{"ROS_PORT":<port>}` |
| `ros_id` | `≥ 0` | `{"ROS_ID":<id>}` |
| `set_namespace` | `true` | `{"ROS_NAMESPACE":"<ros_namespace>"}`（根命名空间发 `{"ROS_NAMESPACE":""}`） |
| 任一项 ROS 参数被下发 | — | 追加 `{"ROS_Operation":1}` 提交到摄像头 NVS |

### 响应文案

| `message` | 含义 |
| --- | --- |
| `ok` | 所有命令均已送达摄像头 |
| `invalid_params` | `quality > 100`，或四项全为"不改" |
| `camera_unavailable` | I2C1 上 0x28 无应答（未接/未上电/I2C 写失败） |

> 所有校验都在**第一次 I2C 写之前**完成，被拒绝的请求不会让摄像头处于半配置状态。
> 摄像头的 ROS 参数（`ROS_IP/PORT/ID/NAMESPACE`）**需要摄像头重启后才生效**（摄像头协议第 10.3 节）。
> `ros_namespace` 校验与串口配置协议 V2.0 一致：`""` 或 `"/"` → 根；`robot_1` / `/robot_1` → `"/robot_1"`；支持 `/fleet/robot_1`。

---

## 四、串口 JSON：`get_camera`（查询，一次返回全部）

**请求**（UART0，与其他指令同格式）：

```json
{"command": "get_camera"}
```

**响应**：

```json
{
  "code": 0,
  "msg": "ok",
  "data": {
    "state": 8,
    "sta_ssid": "Office_Router",
    "current_ip": "192.168.149.2",
    "version": "1.0.0",
    "ros_ip": "192.168.149.1",
    "ros_id": 0,
    "ros_port": 8888,
    "ros_namespace": "/robot_1",
    "ros_connect": 1,
    "cam_quality": 60
  }
}
```

| 字段 | 类型 | 说明 |
| --- | --- | --- |
| `state` | int | 摄像头联网状态码；读不到时为 `255` |
| `sta_ssid` | string | 摄像头保存的热点名，读不到为 `""` |
| `current_ip` | string | 摄像头当前 IP（未连接时为其热点 IP） |
| `version` | string | 摄像头固件版本 |
| `ros_ip` | string | 摄像头 NVS 里保存的 agent IP |
| `ros_id` | int | 摄像头 NVS 里保存的域号（读不到为 `-1`） |
| `ros_port` | int | 摄像头 NVS 里保存的 agent 端口 |
| `ros_namespace` | string | 摄像头 micro-ROS **当前实际生效**的命名空间，如 `"/robot_1"`；根命名空间为 `""`（与串口配置协议 V2.0 语义一致） |
| `ros_connect` | int | 摄像头与 agent 的连接状态（0/1） |
| `cam_quality` | int | 摄像头当前 JPEG 质量 |

**失败应答**：

```json
{"code": 500, "msg": "camera_unavailable"}
```

> 该指令一次调用内部完成**两次 I2C 往返**：`{"AP_Operation":3}` → 读 `STATE`；`{"BASIC_INFO":1}` → 读大 JSON。

---

## 五、典型时序

### 5.1 只改图像质量

```
ROS:  call /esp32/camera_config {quality: 60, ros_ip: "", ros_port: 0, ros_id: -1, set_namespace: false, ros_namespace: ""}
S3 :  探测 0x28 ✓ → 写 {"CAM_QUALITY":60}
ROS:  ← success=true, message="ok"
```

### 5.2 转发摄像头自己的 agent 参数（含命名空间）

```
ROS:  call /esp32/camera_config {quality: 0, ros_ip: "192.168.149.1", ros_port: 8888, ros_id: 0,
                                 set_namespace: true, ros_namespace: "/robot_1"}
S3 :  探测 ✓ → {"ROS_IP":"192.168.149.1"} → {"ROS_PORT":8888} → {"ROS_ID":0}
               → {"ROS_NAMESPACE":"/robot_1"} → {"ROS_Operation":1}
ROS:  ← success=true, message="ok"      （摄像头重启后生效）
```

### 5.3 查询全部信息（串口）

```
主机: {"command":"get_camera"}
S3  : {"AP_Operation":3} → 10 ms → 读 → {"STATE":8}
      {"BASIC_INFO":1}   → 10 ms → 读 → 解析
主机: ← code=0, data={state:8, ros_namespace:"/robot_1", cam_quality:60, …}
```

---

## 六、实现落点（已完成）

| 层 | 改动 |
| --- | --- |
| 接口 | 新增 `extra_ros_packages/ros_robot_controller_msgs/srv/CameraConfig.srv` + 包 `CMakeLists.txt` 注册 |
| 硬件层 | `main/robot_hardware.{h,cc}`：`RobotCameraInfo`、`robot_hardware_camera_query()`、`robot_hardware_camera_set_quality()`、`robot_hardware_camera_set_ros_params()`；新增 `i2c_master_receive` 裸读与**容错 JSON 解析** |
| 桥接层 | `main/robot_ros_bridge.cc`：第 5 个服务 `/esp32/camera_config` + 回调（沿用 calib 服务的"注册失败只告警"容错） |
| 串口 | `main/main.cc`：新增指令 `get_camera` |
| 资源上限 | `colcon.meta` 的 `RMW_UXRCE_MAX_SERVICES` **4 → 5**，已重建 libmicroros（`config.h` 已确认 5） |

**编译**：`idf.py build` 通过，**0 error**。**未烧录**（`/dev/ttyUSB*`、`/dev/ttyACM*` 均不存在）。

**上位机侧**：需重建 `ros_robot_controller_msgs`（`colcon build --packages-select ros_robot_controller_msgs`）后才能 `ros2 service call`。

---

## 七、验活与排错

| 现象 | 排查 |
| --- | --- |
| 服务调用报"service not available" | ① 设备是否已烧录；② 上位机是否重建了消息包；③ 设备日志是否有 `Camera service unavailable; raise RMW_UXRCE_MAX_SERVICES and rebuild` |
| `message="camera_unavailable"` | 0x28 是否接在 I2C1（SDA=GPIO47 / SCL=GPIO41）；摄像头是否上电；线序是否与我们 SDA/SCL 对应 |
| 串口 `get_camera` 返回 `camera_unavailable` | 同上；另可先用 `{"command":"get_status"}` 确认 S3 本身在线 |
| 查询返回的字段全是 0/空 | 摄像头可能返回了 32 字节 0（说明该命令没有读响应）→ 检查是否误把设置类命令当查询用 |
| 质量设置了但画面没变 | 摄像头对 `CAM_QUALITY` 是"立即生效"；若确实没变，用 `get_camera` 读回 `cam_quality` 确认是否写入成功 |
