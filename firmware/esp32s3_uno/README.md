# ESP32-S3 micro-ROS 基础例程

这是一个面向仓库中 ESP32-S3 UNO CTRL V1 开发板的 micro-ROS 工程，使用 ESP-IDF 和本地 vendored 的 micro-ROS Humble 组件。工程集成了网页配网组件，但不包含语音和显示业务。节点默认通过 Wi-Fi UDP 连接 Linux/WSL2 上的 micro-ROS Agent，也支持通过原生 USB Serial/JTAG CDC ACM（GPIO20=D+、GPIO19=D-）连接。

运行时通过硬件 UART0（TX=GPIO43、RX=GPIO44，115200 8N1）发送协议 JSON 帧，默认日志输出关闭，只有收到 `set_log` 才会热开启。UART0 仅用于协议控制，不是 micro-ROS 数据通道；USB 模式的数据通道是 ESP32-S3 原生 USB 的 CDC/Serial-JTAG 端口。仍兼容旧文本指令 `WIFI\r\n`、`CDC\r\n`、`STATUS\r\n`。节点通过 Wi-Fi UDP 连接 Linux/WSL2 上的 micro-ROS Agent：

指令示例（**每帧必须以换行符 `\n` 或 `\r\n` 结尾**，否则固件不会解析）：

```text
{"command":"get_status"}\n
{"command":"get_config"}\n
{"command":"set_log","params":{"enable":true}}\n
{"command":"set_config","params":{"mode":"UART","ros_domain_id":0}}\n
{"command":"scan_wifi"}\n
{"command":"reboot"}\n
{"command":"factory_reset"}\n
```

配套示例：

```json
{"code":0,"msg":"ok","data":{"mode":"AP","wifi_connected":true,"agent_connected":false,
"ip_address":"192.168.149.1","agent_ip":"192.168.1.100","agent_port":8888,"ros_domain_id":0,
"rssi":0,"free_heap":8554488,"log_enabled":false,"firmware_version":"V1.0.0"}}
```

- 发布 `std_msgs/msg/Int32` 到 `/esp32/counter`，周期 1 秒；
- 订阅 `std_msgs/msg/Empty` 的 `/esp32/reset`，收到后把计数器清零；
- 不依赖传感器或电机，先验证 ESP32、Agent 和 ROS 2 之间的双向通信；
- 首次启动或保存的 Wi-Fi 连接失败时，启动 `HW-xxxxxxxx` 配网热点，浏览器访问 `http://192.168.149.1`；
- 配网页面支持配置 `ROS_DOMAIN_ID`（0-232）、STA 局域网下的 `Agent IP`，以及高级选项中的 `Agent UDP Port`（默认 8888），保存到 NVS 后自动生效，无需反复重新编译固件。

## 环境

- ESP-IDF 5.4.3（本工程的已验证目标版本）；
- ROS 2 Humble；
- Python 3，以及 IDF 虚拟环境中的 `catkin_pkg`、`colcon-common-extensions`、`lark`、`empy<4`；
- ESP32-S3 UNO CTRL V1，目标芯片为 `esp32s3`，模组规格 N16R8（16 MB Flash、8 MB Octal PSRAM）。

先在 ESP-IDF Shell 中加载环境，并安装 micro-ROS 构建依赖：

```powershell
\.\export.ps1
python -m pip install catkin_pkg colcon-common-extensions vcstool lark "empy<4"
```

Linux/Ubuntu 对应命令：

```bash
. /home/horizon/esp/esp-idf/export.sh
python -m pip install catkin_pkg colcon-common-extensions vcstool lark 'empy<4'
```

## 配置与编译

首次使用前，复制 `sdkconfig.defaults` 中的占位值，或者直接运行 `idf.py menuconfig`，设置：

- `micro-ROS Settings -> WiFi Configuration`：Wi-Fi SSID 和密码（也可通过网页配置）；
- `micro-ROS Settings -> micro-ROS Agent IP`：运行 Agent 的电脑在局域网中的默认 IPv4 地址（支持网页动态修改）；
- `micro-ROS Settings -> micro-ROS Agent Port`：编译期默认值为 `8888`；烧录后可在网页“高级选项”中动态修改。

首次烧录后，手机或电脑连接类似 `HW-A1B2C3D4` 的热点，打开 `http://192.168.149.1`，在 STA 局域网模式页填写目标路由器 WiFi、密码、Agent IP（Ubuntu 电脑 IP）以及 ROS_DOMAIN_ID。提交后设备会在后台短暂连接目标 WiFi，并由网页轮询验证结果；只有目标热点接受 STA 认证后才保存全部配置、恢复配网热点信道、进入成功页面并自动重启。密码错误或找不到热点时不会保存，也不会重启，设备继续保持 `HW-xxxxxxxx` 配网热点供用户修改。正常启动后若保存的网络在 60 秒内仍未获取 IP，设备也会回到配网热点，并在串口日志输出断开原因码和重试次数。

`sdkconfig.defaults` 已固定 16 MB Flash、8 MB Octal PSRAM（80 MHz）并启用启动内存测试。`partitions.csv` 给 factory 应用分区分配 4 MB，避免 micro-ROS 固件逼近 ESP-IDF 默认 1 MB 应用分区上限。

顶层 `CMakeLists.txt` 已设置 `IDF_COMPONENT_MANAGER=0`，并用 `COMPONENTS main` 只构建应用依赖图。工程使用本地 vendored 组件，不解析也不编译验证服务器 ESP-IDF 安装中额外存在的无关 `esp32-camera/esp_jpeg` 组件。

然后执行：

```powershell
idf.py set-target esp32s3
idf.py build
idf.py -p COMx flash monitor
```

Linux 上也可显式设置环境变量后构建：

```bash
export IDF_COMPONENT_MANAGER=0
idf.py set-target esp32s3
idf.py build
```

把 `COMx` 换成开发板实际串口。若使用板上的 USB-UART（CH340），串口通常是烧录和日志端口；ESP32-S3 原生 USB 端口则需按所选 USB 配置调整。

## 启动 Agent 与验证

Wi-Fi 模式在与 ESP32 位于同一局域网的 Linux/WSL2 主机上运行：

```bash
docker run -it --rm --net=host \\
  microros/micro-ros-agent:humble udp4 --port 8888 -v6
```

USB CDC 模式下，使用原生 USB 口枚举出的串口设备（Linux 常见为 `/dev/ttyACM0`，Windows 为设备管理器中的 COM 口）：

```bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0 -v6
```

另开一个已 `source /opt/ros/humble/setup.bash` 的终端检查：

```bash
ros2 node list
ros2 topic echo /esp32/counter
ros2 topic pub --once /esp32/reset std_msgs/msg/Empty '{}'
```

主机端也要使用相同的域 ID，例如网页中填写 `10` 时：

```bash
export ROS_DOMAIN_ID=10
ros2 node list
```

预期结果：节点列表出现 `esp32_basic_node`，`/esp32/counter` 每秒递增；执行 reset 后下一条计数从 0 开始。

## 常见问题

- **UART0 发了指令但没有任何返回**：协议以换行符 `\n`（或 `\r\n` / `\0`）作为一帧的结束标志。串口助手必须勾选「发送新行」/「加回车换行」，或在指令末尾手动补 `\r\n`。只发 `{"command":"get_status"}` 而不带结尾换行，固件会一直等待帧结束符，既不解析也不回复。
- **串口助手一打开设备就重启，或收到一大段启动日志**：板载 CH340/USB-UART 的 DTR/RTS 通常接到 ESP32-S3 的 EN/IO0，串口工具打开或关闭端口时会触发自动复位。建议打开端口后等约 5 秒（出现 `Web server started`、日志自动静默）再发指令；部分工具可以关闭「DTR/RTS 控制」来避免。
- **UART0 毫无响应，但确认发了换行**：固件启动时会从 NVS 读取 `uart_baud`（配网页面「UART 硬件串口波特率」可配置）。若之前在下拉框里选过 `460800`/`921600` 并保存，UART0 就会以那个波特率运行，用 `115200` 自然收不到。可换波特率重试，或执行 `idf.py -p <PORT> erase-flash` 清掉 NVS 重新配网。
- Agent 没有发现节点：先检查串口日志中的 Wi-Fi 是否联网、ROS_DOMAIN_ID 是否与 Agent 所在 ROS 2 环境一致，再确认 Agent IP、UDP 端口、防火墙和两端是否处于同一网段。
- 编译提示找不到 micro-ROS Python 包：确认是在 ESP-IDF Shell 中安装依赖，并删除 `build/` 后重新执行 `idf.py build`。
- 如果之前已经生成过 `build/` 或 `dependencies.lock`，切换本地组件后先删除这两个构建产物，再重新执行 `idf.py reconfigure`。
- 修改了组件版本或 ROS 2 发行版后出现 API/链接错误：本例固定使用 micro-ROS ESP-IDF 组件 `22.x`（Humble），不要与其他发行版混用。
