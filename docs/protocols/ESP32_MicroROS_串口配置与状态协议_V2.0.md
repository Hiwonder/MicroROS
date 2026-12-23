# ESP32-S3 micro-ROS 串口配置与状态协议规范_V1.0

[TOC]

---

## 一、协议概述

本协议用于主机（如工控机、上位机、主控板）与 ESP32-S3 从机之间通过 **UART 串口**（或 USB-CDC 虚拟串口）进行运行状态监控、模式切换（AP / STA / UART）、网络与 Agent 参数配置、周边 Wi-Fi 扫描以及日志开关控制。

### 1.1 通信链路规范
* **通信接口**：标准 UART 串口（默认波特率 `115200`，8 数据位，1 停止位，无校验）。
* **字符编码**：UTF-8 文本编码。
* **数据载荷格式**：标准 JSON 格式。
* **分包与边界标志**：每条指令以换行符 `\n`（或 `\r\n` / `\0`）作为一帧的结束标志。

### 1.2 交互模型
采用典型的 **Request - Response（请求 - 应答）** 机制：
1. **主机发送请求**：发送符合规范的 JSON 文本帧；
2. **从机解析并执行**：从机接收到完整换行后解析 JSON 指令；
3. **从机回复应答**：从机在固定时间内返回处理结果 JSON 报文。

---

## 二、通用报文结构

### 2.1 主机请求帧格式（Request）
```json
{
  "command": "指令名称",
  "params": {
    "参数名1": "参数值1",
    "参数名2": 123
  }
}
```
| 字段 | 类型 | 必选 | 说明 |
| :--- | :--- | :--- | :--- |
| `command` | string | 是 | 指令名称，如 `get_status`、`set_log`、`set_config`、`get_config`、`scan_wifi`、`reboot` 等 |
| `params` | object | 视指令而定 | 指令具体携带的参数载荷（无参数指令可省略） |

### 2.2 从机响应帧格式（Response）
```json
{
  "code": 0,
  "msg": "ok",
  "data": {
    "返回字段1": "返回值1"
  }
}
```
| 字段 | 类型 | 必选 | 说明 |
| :--- | :--- | :--- | :--- |
| `code` | integer | 是 | 执行状态码：`0` 表示成功；非 `0` 表示异常错误（见第六章错误码表） |
| `msg` | string | 是 | 状态描述文本，如 `"ok"`、`"invalid_params"`、`"wifi_connect_failed"` |
| `data` | object/array | 否 | 执行结果数据区（仅在有返回内容时携带） |

---

## 三、系统监控与基础控制指令

### 3.1 设备全局状态查询 (`get_status`)

* **功能说明**：实时查询设备当前所处的工作模式、网络与 Agent 连接状态、当前 IP、Domain ID、ROS 命名空间、信号强度以及日志开关状态。

#### 主机请求
```json
{
  "command": "get_status"
}
```

#### 从机响应（示例）
```json
{
  "code": 0,
  "msg": "ok",
  "data": {
    "mode": "STA",
    "wifi_connected": true,
    "agent_connected": true,
    "ip_address": "192.168.1.105",
    "agent_ip": "192.168.1.100",
    "agent_port": 8888,
    "ros_domain_id": 0,
    "ros_namespace": "/robot_1",
    "rssi": -62,
    "free_heap": 184320,
    "log_enabled": true,
    "firmware_version": "V1.0.0"
  }
}
```

| 返回字段 | 类型 | 说明 |
| :--- | :--- | :--- |
| `mode` | string | 当前工作模式：`"AP"`（热点直连）、`"STA"`（局域网）、`"UART"`（物理串口/CDC） |
| `wifi_connected` | boolean | Wi-Fi 链路层是否已连通（AP 模式为 true，STA 模式表示是否成功连上路由器） |
| `agent_connected` | boolean | **micro-ROS XRCE-DDS 会话是否已与上位机 Agent 握手成功** |
| `ip_address` | string | ESP32-S3 本机当前 IPv4 地址（未联网时为 `"0.0.0.0"`） |
| `agent_ip` | string | 运行 micro-ROS Agent 的上位机 IPv4 地址 |
| `agent_port` | integer | micro-ROS 通信端口号（对应原稿 `host`，默认 `8888`） |
| `ros_domain_id` | integer | 当前生效的 ROS 2 域 ID (0 ~ 232) |
| `ros_namespace` | string | 当前实际生效的 ROS 命名空间，如 `"/robot_1"`；根命名空间返回 `""`，与尚未生效的已保存配置可能不同（见第四章） |
| `rssi` | integer | 当前 Wi-Fi 信号强度（单位：dBm，如 `-60`；UART 模式固定为 `0`） |
| `free_heap` | integer | 芯片当前剩余可用堆内存大小（字节） |
| `log_enabled` | boolean | 当前 UART 调试日志输出是否开启 |
| `firmware_version` | string | 当前固件版本标识 |

---

### 3.2 日志输出开关控制 (`set_log`)

* **功能说明**：动态开启或关闭串口的系统 Debug/Info 日志输出，防止自定义二进制或协议解析时被串口日志字符冲刷干扰。

#### 主机请求
```json
{
  "command": "set_log",
  "params": {
    "enable": true
  }
}
```
| 参数字段 | 类型 | 必选 | 说明 |
| :--- | :--- | :--- | :--- |
| `enable` | boolean | 是 | `true` 开启日志输出，`false` 关闭日志输出 |

#### 从机响应
```json
{
  "code": 0,
  "msg": "ok"
}
```

---

## 四、模式与参数配置（写指令 `set_config`）

> **说明**：执行 `set_config` 将把配置参数持久化写入 NVS 存储。推荐配置完成后由主机主动下发 `reboot` 指令使新配置生效，或由从机平滑重载。

### 通用 ROS 命名空间语义（AP / STA / UART）

以下为 `ros_namespace` 的协议要求，需固件按此实现；本文档的补充不表示本地固件已经实现或验证这些行为。

* **类型与默认值**：`ros_namespace` 为可选 string 字段，默认 `""`，表示 ROS 根命名空间；首次启动及恢复出厂设置时均为 `""`。
* **规范化与校验**：`"/"` 规范化为 `""`，`"robot_1"` 规范化为 `"/robot_1"`。允许嵌套命名空间（如 `"/fleet/robot_1"`）；每一级名称须匹配 `[A-Za-z_][A-Za-z0-9_]*`，即仅含英文字母、数字和下划线，且数字不能位于该级首位。非根命名空间规范化后的完整格式须匹配 `^/[A-Za-z_][A-Za-z0-9_]*(/[A-Za-z_][A-Za-z0-9_]*)*$`；不允许连续斜杠、尾部斜杠或空的层级。类型或格式非法时，沿用 `code: 400`、`msg: "invalid_params"`，不新增错误码。
* **兼容与清空**：`set_config.params` 未携带此字段时，保留已保存的命名空间，以兼容旧版主机；显式传入 `""` 时清空为根命名空间。传入 `"/"` 时按上述规范化规则同样清空。
* **持久化与查询**：规范化后的值随配置持久化到 NVS。AP、STA、UART 三种模式的 `get_config` 均返回已保存的规范化值；`get_status` 返回当前 ROS 实体实际使用的命名空间。保存后尚未生效时，两者可以不同。
* **生效与主机配合**：保存字段并不足以改变已有 ROS 实体；固件必须通过重载并重建实际 ROS 实体，或重启后以新命名空间创建实体，才能使其生效。需要命名空间前缀的 topic、service、action 等端点须使用相对名称，绝对名称不会自动附加该前缀；主机对应端点的命名空间与解析后的名称须匹配。仅运行 micro-ROS Agent 不会自动为端点添加命名空间前缀。

### 4.1 配置为 AP（热点直连）模式

* **功能说明**：设置 ESP32-S3 启动 SoftAP 热点，上位机直连该热点进行 micro-ROS 通信。

#### 主机请求
```json
{
  "command": "set_config",
  "params": {
    "mode": "AP",
    "ssid": "MR-ESP32S3",
    "password": "hiwonder",
    "port": 8888,
    "ros_domain_id": 0,
    "ros_namespace": "/robot_1",
    "ip_address": "192.168.4.1"
  }
}
```
| 参数字段 | 类型 | 必选 | 默认值 | 说明 |
| :--- | :--- | :--- | :--- | :--- |
| `mode` | string | 是 | - | 固定为 `"AP"` |
| `ssid` | string | 否 | `MR-xxxx` | 自定义热点名称（对应原稿 `hostname`） |
| `password` | string | 否 | `"hiwonder"` | 热点密码（至少 8 位；留空表示开放无密码） |
| `port` | integer | 否 | `8888` | micro-ROS 监听端口号（对应原稿 `host`） |
| `ros_domain_id` | integer | 否 | `0` | ROS 2 域 ID (0 ~ 232) |
| `ros_namespace` | string | 否 | `""` | ROS 命名空间，如 `"/robot_1"`；省略保留已保存值，显式 `""` 清空；校验、持久化及生效规则见本章通用语义 |
| `ip_address` | string | 否 | `"192.168.4.1"` | AP 模式下从机自身网关 IP |

#### 从机响应
```json
{
  "code": 0,
  "msg": "ok"
}
```

---

### 4.2 配置为 STA（局域网）模式

* **功能说明**：设置 ESP32-S3 连接外部路由器 2.4G Wi-Fi，并配置运行 micro-ROS Agent 的上位机 IP 与端口。

#### 主机请求
```json
{
  "command": "set_config",
  "params": {
    "mode": "STA",
    "ssid": "Office_Router_2.4G",
    "password": "router_password_123",
    "agent_ip": "192.168.1.100",
    "agent_port": 8888,
    "ros_domain_id": 0,
    "ros_namespace": "/robot_1",
    "hostname": "esp32_microros"
  }
}
```
| 参数字段 | 类型 | 必选 | 默认值 | 说明 |
| :--- | :--- | :--- | :--- | :--- |
| `mode` | string | 是 | - | 固定为 `"STA"` |
| `ssid` | string | 是 | - | 目标 2.4GHz Wi-Fi 名称（长度 ≤ 32） |
| `password` | string | 是 | - | Wi-Fi 密码（长度 ≤ 64；无密码传空字符串 `""`） |
| `agent_ip` | string | 是 | - | 运行 micro-ROS Agent 电脑的 IPv4 地址 |
| `agent_port` | integer | 否 | `8888` | micro-ROS Agent 监听端口号（对应原稿 `host`） |
| `ros_domain_id` | integer | 否 | `0` | ROS 2 域 ID (0 ~ 232) |
| `ros_namespace` | string | 否 | `""` | ROS 命名空间，如 `"/robot_1"`；省略保留已保存值，显式 `""` 清空；校验、持久化及生效规则见本章通用语义 |
| `hostname` | string | 否 | - | DHCP 注册的主机名（可选） |

#### 从机响应
* **配置格式正确并已开始连接**：
  ```json
  {
    "code": 0,
    "msg": "connecting"
  }
  ```
* **参数格式错误（例如 Agent IP 非合法 IPv4 地址）**：
  ```json
  {
    "code": 402,
    "msg": "invalid_agent_ip"
  }
  ```
* **Wi-Fi 连接失败（如密码错误/信号未找到）**：
  ```json
  {
    "code": 501,
    "msg": "wifi_connect_failed"
  }
  ```

---

### 4.3 配置为 UART（串口/CDC micro-ROS）模式

* **功能说明**：将 micro-ROS 通信通道切换至物理串口或 USB-CDC，并设定波特率。

#### 主机请求
```json
{
  "command": "set_config",
  "params": {
    "mode": "UART",
    "baudrate": 115200,
    "ros_domain_id": 0,
    "ros_namespace": "/robot_1"
  }
}
```
| 参数字段 | 类型 | 必选 | 默认值 | 说明 |
| :--- | :--- | :--- | :--- | :--- |
| `mode` | string | 是 | - | 固定为 `"UART"` |
| `baudrate` | integer | 是 | `115200` | 串口波特率，常用：`115200`, `460800`, `921600` |
| `ros_domain_id` | integer | 否 | `0` | ROS 2 域 ID (0 ~ 232) |
| `ros_namespace` | string | 否 | `""` | ROS 命名空间，如 `"/robot_1"`；省略保留已保存值，显式 `""` 清空；校验、持久化及生效规则见本章通用语义 |

#### 从机响应
```json
{
  "code": 0,
  "msg": "ok"
}
```

---

## 五、读取当前配置（读指令 `get_config`）

* **功能说明**：获取当前设备持久化保存的参数配置详情。

#### 主机请求
```json
{
  "command": "get_config"
}
```

#### 从机响应
从机将根据持久化保存的模式，在 `data` 中返回对应的配置明细；AP、STA、UART 均须在 `ros_domain_id` 后返回 string 字段 `ros_namespace`，其值为 NVS 中已保存并规范化的命名空间（根命名空间为 `""`）。该字段不代表新配置已生效，当前实际生效值以 `get_status` 为准（见第四章）。

* **已保存为 AP 模式时返回**：
  ```json
  {
    "code": 0,
    "msg": "ok",
    "data": {
      "mode": "AP",
      "ssid": "MR-ESP32S3",
      "password": "hiwonder",
      "port": 8888,
      "ros_domain_id": 0,
      "ros_namespace": "/robot_1",
      "ip_address": "192.168.4.1"
    }
  }
  ```

* **已保存为 STA 模式时返回**：
  ```json
  {
    "code": 0,
    "msg": "ok",
    "data": {
      "mode": "STA",
      "ssid": "Office_Router_2.4G",
      "password": "router_password_123",
      "agent_ip": "192.168.1.100",
      "agent_port": 8888,
      "ros_domain_id": 0,
      "ros_namespace": "/robot_1",
      "ip_address": "192.168.1.105",
      "hostname": "esp32_microros"
    }
  }
  ```

* **已保存为 UART 模式时返回**：
  ```json
  {
    "code": 0,
    "msg": "ok",
    "data": {
      "mode": "UART",
      "baudrate": 115200,
      "ros_domain_id": 0,
      "ros_namespace": "/robot_1"
    }
  }
  ```

---

## 六、设备运维与控制指令

### 6.1 显式系统重启 (`reboot`)

* **功能说明**：让从机延迟 200ms 优雅关闭网络连接后执行 `esp_restart()` 软重启，确保配置生效且应答已送出。

#### 主机请求
```json
{
  "command": "reboot"
}
```

#### 从机响应
```json
{
  "code": 0,
  "msg": "rebooting"
}
```

---

### 6.2 恢复出厂设置 (`factory_reset`)

* **功能说明**：擦除 NVS 中保存的 Wi-Fi 凭据、模式、Domain ID 及 ROS 命名空间，将 `ros_namespace` 恢复为 `""`（根命名空间），恢复初始 AP 模式并重启。

#### 主机请求
```json
{
  "command": "factory_reset"
}
```

#### 从机响应
```json
{
  "code": 0,
  "msg": "reset_success"
}
```

---

## 七、状态码（Code）规范定义

| 状态码 (`code`) | 文本说明 (`msg`) | 详细含义与排查建议 |
| :---: | :--- | :--- |
| `0` | `ok` / `connecting` | 指令执行成功，或操作已在后台就绪 |
| `400` | `invalid_params` | 参数缺失、包含非法字符或格式不符 |
| `401` | `invalid_command` | 不支持的未知指令名称 |
| `402` | `invalid_agent_ip` | `agent_ip` 非标准 IPv4 格式（需形如 `192.168.1.100`） |
| `403` | `invalid_domain_id` | `ros_domain_id` 超出有效范围 (0 ~ 232) |
| `404` | `invalid_baudrate` | 硬件不支持该波特率配置 |
| `405` | `invalid_port` | 端口超出有效范围 (1 ~ 65535) |
| `500` | `internal_error` | 芯片内部异常或 NVS Flash 读写失败 |
| `501` | `wifi_connect_failed` | Wi-Fi 连接失败（超时、密码错误或未找到 2.4G 信号） |
| `502` | `agent_unreachable` | Agent IP/Port 无法 ping 通或未收到 Agent 应答 |
