# 手机 App、ESP32 转发与电脑 rosbridge

数据路径是：

```text
手机 App  --连接-->  ESP32:9090  --原样转发-->  电脑 rosbridge:9090
```

手机只连板子。板子监听 9090，把这条 TCP 连接双向转到电脑的 9090。电脑在回 `101` 之前核对 domain 和端口，对不上就回 `403`。板子把电脑的响应原样交回手机，自己不另起一条 WebSocket。

核对用的两个数已经各自有一份配置，代码里不要再写一套：

| 含义 | 手机发来的查询参数 | 板子上已有的值 | 电脑上已有的值 |
| --- | --- | --- | --- |
| ROS domain | `ROS_DOMAIN_ID` | NVS 命名空间 `wifi`、键 `ros_domain_id` | `/home/ubuntu/ros2_ws/.typerc` 的 `ROS_DOMAIN_ID`，当前是 `111` |
| 端口 | `PORT` | NVS 键 `agent_port`，没有存过时用 `CONFIG_MICRO_ROS_AGENT_PORT`（`8888`） | `.typerc` 的 `MICROROS_AP_PORT`，当前是 `8888` |

手机连接板子时使用：

```text
ws://<板子IP>:9090/?ROS_DOMAIN_ID=111&PORT=8888
```

AP 模式下板子 IP 是热点网关 `192.168.149.1`。STA 模式下是板子在路由器里拿到的地址。查询参数里的 `PORT` 是 Agent 端口 `8888`，不是 `9090`。`9090` 只是手机连板子、板子连电脑时使用的 TCP 端口。

这三个地方的 domain 和端口要相同。网页上改了板子的 domain 或 Agent 端口，手机的查询参数和 `.typerc` 也要改成同一个数。

## 现在的代码在做什么

板子上的 9090 已经是给外面连的监听口，但只做回显，没有转到电脑。

- `components/esp-wifi-connect/wifi_configuration_ap.cc` 里 `kEchoServerPort = 9090`
- `EchoServerTaskEntry()` 绑定 `INADDR_ANY`（`0.0.0.0`）。AP 和 STA 下手机都能连到板子的 9090，这个绑定保留
- `HandleEchoClient()` 把收到的字节原样回给手机
- `Start()` 以及 `main/main.cc` 的 `connect_to_saved_wifi()` 都会调用 `StartEchoServer()`

电脑侧：

- `ros2_ws/src/bringup/launch/bringup.launch.py` 启动 `rosbridge_websocket`，参数只有 `port: 9090`
- 没写 `address`，所以监听所有网卡。板子要能连到这台电脑，必须保持这样
- `PYTHONPATH` 指向 `ros2_ws/src/python_overlay`，里面目前只有 `rosbridge_library`
- 安装好的握手在 `/opt/ros/humble/local/lib/python3.10/dist-packages/rosbridge_server/websocket_handler.py`。`open()` 执行时 `101` 已经发出，判断必须放在那之前

板子转到电脑时用的地址，和 micro-ROS 已经在用的 Agent 地址是同一份：

- STA：`load_agent_ip()`，NVS 键 `agent_ip`。没存过则退回 `CONFIG_MICRO_ROS_AGENT_IP`（编译默认 `192.168.1.100`）
- AP：`load_ap_agent_ip()`，NVS 键 `ap_agent_ip`。没存过则退回 `192.168.149.2`

当前 `.typerc` 是 STA，电脑在 `ens33` 上的地址是 `10.41.31.219`（`MICROROS_AGENT_IP`）。配网页里的 Agent IP 要填这个地址，否则板子会把手机的连接转到 `192.168.1.100`。AP 模式下 `.typerc` 的 `MICROROS_AP_AGENT_IP` 是 `192.168.149.5`，固件未配置时的默认值是 `192.168.149.2`。配网页要把 AP Agent IP 设成电脑连上热点后的实际地址。

## 板子怎么改

改现有的 9090 回显，不要再增加一个自己去连 rosbridge 的客户端。手机的升级请求里已经带着 `ROS_DOMAIN_ID` 和 `PORT`，板子按字节转发，电脑才能看到原始握手。

`HandleEchoClient()` 改成一对连接：

1. `accept()` 得到手机的套接字。
2. 按当前模式选出 Agent IP：STA 用 `agent_ip_`，AP 用 `ap_agent_ip_`。这两个成员就是上面的 NVS 值。
3. 再连 `Agent IP:9090`。这里的 `9090` 固定是电脑 rosbridge，不要用 `agent_port_`，那个值是 `8888`。
4. 电脑连上之后，双向拷贝字节：手机收到的转到电脑，电脑收到的转回手机。任一方关闭，就关掉另一方。
5. 连不上电脑时关掉手机这边，让手机看到连接失败。

转发过程中不要解析 WebSocket，也不要改写 `GET` 行。手机发来的：

```text
GET /?ROS_DOMAIN_ID=111&PORT=8888 HTTP/1.1
Upgrade: websocket
```

到达电脑时仍然是这一行。电脑回的 `101` 或 `403` 也原样回到手机。握上手之后的 rosbridge JSON 同样从这条管道通过，板子不取出 `bag`，也不再打包。

`esp_websocket_client` 不用加。板子如果自己再发一条升级请求，手机这条连接就没有被转发，电脑核对的也不再是手机原来的握手。

`main/CMakeLists.txt` 不用为这次转发增加组件。监听、`accept` 和回显已经在 `wifi_configuration_ap.cc`。

## 电脑怎么改

判断加在 rosbridge 进程里，在 Tornado 发出 `101` 之前。不要在 `python_overlay` 里放一份不完整的 `rosbridge_server`，那会盖住 `/opt/ros` 里的整个包。

新增 `ros2_ws/src/bringup/scripts/rosbridge_handshake_guard.py`，由它先打补丁，再执行原来的服务：

```python
#!/usr/bin/env python3
import runpy

TYPERC = "/home/ubuntu/ros2_ws/.typerc"
ROSBRIDGE = "/opt/ros/humble/lib/rosbridge_server/rosbridge_websocket.py"

def load_expected():
    domain = port = ""
    with open(TYPERC, encoding="utf-8") as handle:
        for line in handle:
            line = line.split("#", 1)[0].strip()
            if line.startswith("export ROS_DOMAIN_ID="):
                domain = line.split("=", 1)[1].strip().strip("\"'")
            elif line.startswith("export MICROROS_AP_PORT="):
                port = line.split("=", 1)[1].strip().strip("\"'")
    return domain, port

EXPECTED_DOMAIN, EXPECTED_PORT = load_expected()

import rosbridge_server.websocket_handler as handler

_orig_get = handler.RosbridgeWebSocket.get

async def _guarded_get(self, *args, **kwargs):
    domain = self.get_query_argument("ROS_DOMAIN_ID", default="").strip()
    port = self.get_query_argument("PORT", default="").strip()
    if domain != EXPECTED_DOMAIN or port != EXPECTED_PORT:
        node = handler.RosbridgeWebSocket.node_handle
        if node is not None:
            node.get_logger().error(
                f"Handshake rejected: ROS_DOMAIN_ID={domain or '-'} PORT={port or '-'} "
                f"(expect {EXPECTED_DOMAIN} / {EXPECTED_PORT})"
            )
        self.set_status(403)
        self.finish("ROS_DOMAIN_ID or PORT mismatch")
        return
    await _orig_get(self, *args, **kwargs)

handler.RosbridgeWebSocket.get = _guarded_get
runpy.run_path(ROSBRIDGE, run_name="__main__")
```

`bringup.launch.py` 里现在的 `rosbridge_websocket` 节点改成运行这个脚本，并继续带上原来的 `PYTHONPATH`：

```python
rosbridge_websocket_node = ExecuteProcess(
    cmd=[
        'python3',
        os.path.join(bringup_path, 'scripts', 'rosbridge_handshake_guard.py'),
        '--ros-args', '-p', 'port:=9090', '--log-level', 'error',
    ],
    additional_env={'PYTHONPATH': rosbridge_pythonpath},
    output='screen',
)
```

`need_compile` 为 `False` 时，`bringup_path` 用 `/home/ubuntu/ros2_ws/src/bringup`。监听地址保持默认，也就是所有网卡。

手机与板子对得上、板子与 `.typerc` 也对得上时，电脑回 `101`，随后 `on_message()` 按 rosbridge JSON 处理。对不上时电脑回 `403`，板子把这个响应转回手机，`/client_count` 不加 1。

launch 把日志级别设成了 `error`，所以拒绝日志用了 `error`。匹配成功时原来的 `Client connected` 是 INFO，终端里看不到；用 `/client_count` 变成 `1` 确认。

## 怎么确认

先在电脑上直接看核对，不经过板子：

```bash
python3 - <<'PY'
import socket
req = (
    "GET /?ROS_DOMAIN_ID=111&PORT=8888 HTTP/1.1\r\n"
    "Host: 127.0.0.1:9090\r\n"
    "Upgrade: websocket\r\n"
    "Connection: Upgrade\r\n"
    "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n"
    "Sec-WebSocket-Version: 13\r\n\r\n"
)
s = socket.create_connection(("127.0.0.1", 9090), 3)
s.sendall(req.encode())
print(s.recv(256).split(b"\r\n", 1)[0].decode())
PY
```

期望状态行是 `HTTP/1.1 101 Switching Protocols`。把 `ROS_DOMAIN_ID` 改成 `1` 或把 `PORT` 改成 `1`，期望是 `HTTP/1.1 403 Forbidden`。

再从手机所在的网络连板子的 9090，发送同一条升级请求。板子转发成功时，手机收到的状态行与上面相同，电脑上的 `/client_count` 同时变成 `1`。手机收到 `403` 时，先对查询参数、板子网页里的 Agent IP，以及 `.typerc` 里的 domain、`MICROROS_AP_PORT` 和电脑地址。
