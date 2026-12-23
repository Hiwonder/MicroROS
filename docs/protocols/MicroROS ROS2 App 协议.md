# MicroROS ROS2 APP 协议

## 1、MicroROS 版本及相关硬件概述

版本切换标识符

三轮差速 + USB相机：`MicroROS_Differential_ROS2_1.0`

设备发现完整回复格式：

    MicroROS_Differential_ROS2_1.0_320_240_cmd|Agentip|ROSid|port:{sn}

其中 `{sn}` 为网卡 MAC 后 8 位十六进制，左对齐补 `0` 到 32 位。

相机类型仅支持 `usb_cam`，分辨率 320x240。

## 2、 WiFi 连接

所有有WiFi的版本默认情况下均为直连模式，WiFi连接时 SSID 总是为 HW-XXXXXXXX 形式，默认密码为 hiwonder。 进行局域网设备发现时不同的版本返回不同的设备名称，目前暂定如下:

## 3、板子发现 / 配网 / 9090 转发

### 3.1 9027 广播（设备发现）

板子通过 **UDP 9027** 广播上传设备信息，格式与第 1 节一致：

    MicroROS_Differential_ROS2_1.0_320_240_cmd|Agentip|ROSid|port:{sn}

App 侧：监听 9027，解析上述字符串，用于发现板子，并得到后续连 9090、校验配网是否一致所需的 Agent / domain / 端口。

### 3.2 9026 监听（WiFi / Agent 配置）

板子监听 **TCP 9026**。按模式下发不同指令（字段名固定）。

#### 切局域网（STA）：setwifi

让板子连路由器，并写入局域网下的 Agent / domain / 端口：

    {
      "setwifi": {
        "ssid": "WiFi名称",
        "passwd": "WiFi密码",
        "agent_ip": "电脑IP",
        "ROS_DOMAIN_ID": "ID号",
        "PORT": "端口号"
      }
    }

| 字段                | 说明                                                                              |
| :---------------- | :------------------------------------------------------------------------------ |
| `ssid` / `passwd` | 目标路由器 WiFi                                                                      |
| `agent_ip`        | 电脑在局域网中的 IP（如 `10.41.31.219`）。板子把 9090 转到 `agent_ip:9090`，并与 micro-ROS Agent 同源 |
| `ROS_DOMAIN_ID`   | 与电脑 `.typerc` 一致，如 `"111"`                                                      |
| `PORT`            | Agent 端口，如 `"8888"`（**不是** `9090`）                                              |

#### AP 模式配置：set\_ap\_config

板子开热点时，只配电脑在热点网段的 Agent 信息（无需 ssid/passwd）：

    {
      "set_ap_config": {
        "agent_ip": "电脑IP",
        "ROS_DOMAIN_ID": "ID号",
        "PORT": "端口号"
      }
    }

| 字段              | 说明                                             |
| :-------------- | :--------------------------------------------- |
| `agent_ip`      | 电脑连上板子热点后的地址（固件未配置时常见默认 `192.168.149.2`；以实机为准） |
| `ROS_DOMAIN_ID` | 与电脑 `.typerc` 一致，如 `"111"`                     |
| `PORT`          | Agent 端口，如 `"8888"`（**不是** `9090`）             |

说明：

*   `setwifi` = 切局域网；`set_ap_config` = AP 热点下的 Agent 配置，二者不要混用
*   配好后，9027 广播里的 `Agentip` / `ROSid` / `port` 应与当前模式写入的值一致
*   `agent_ip` 填错时，手机仍可能连上板子 9090，但转发到错误主机，表现为握手超时或立刻断开

### 3.3 9090 监听（WebSocket → rosbridge）

#### 连接地址

手机连接板子时使用：

    ws://<板子IP>:9090/?ROS_DOMAIN_ID=111&PORT=8888

#### 握手结果

| 结果                        | 含义                                       | App 侧表现                      |
| :------------------------ | :--------------------------------------- | :--------------------------- |
| `101 Switching Protocols` | domain / PORT 与电脑一致                      | WebSocket `onopen`，可发业务 JSON |
| `403 Forbidden`           | 查询参数与 `.typerc` 不一致                      | 连接失败；`/client_count` 不加 1    |
| 连上板子后立刻断开 / 长时间无 `open`   | 常见：板子转不到电脑（`agent_ip` 错、电脑 rosbridge 未开） | `onerror` / `onclose`        |

#### 握手成功后发业务

文本帧，内容为 rosbridge JSON。示例（多舵机；单舵机 / 底盘 / `call_service` 等见后文章节，均走同一条已打开的 WebSocket）：

    {
      "op": "publish",
      "topic": "/ros_robot_controller/pwm_servo/set_state",
      "msg": {
        "state": [
          {"id": [1], "position": [1500]},
          {"id": [2], "position": [1500]}
        ],
        "duration": 0.5
      }
    }

| 字段                  | 说明                               |
| :------------------ | :------------------------------- |
| `op`                | 如 `"publish"` / `"call_service"` |
| `topic` / `service` | 目标话题或服务名                         |
| `msg` / `args`      | 与 ROS 消息 / 服务参数对应的 JSON          |

## 4、机体遥控

### 4.1 图传画面

显示图传画面的视频源

> **提醒：** 图传 / 结果画面的主机地址是 **Agent 端（电脑）IP**，不是板子 IP。与 9090 WebSocket（只连板子）不同；`192.168.xx.xx` 请换成 `agent_ip`（9026 / 9027 广播里的 Agentip）。

1.  视频地址: `http://192.168.xx.xx:8080/stream_viewer?topic=/usb_cam/image_raw`（`xx.xx` = Agent IP）

### 4.2 舵机控制

1.  PWM 舵机 ID 从 1 开始依次递增，常用 ID 1～2

    限位：舵机ID1：1200-2000，舵机ID2：1500-2500\
    控制单个舵机：发布 `/ros_robot_controller/pwm_servo/set_state` topic 话题类型: `ros_robot_controller_msgs/msg/SetPWMServoState` Json发送内容:

2.  控制多个舵机

    发布 `/ros_robot_controller/pwm_servo/set_state` topic 话题类型: `ros_robot_controller_msgs/msg/SetPWMServoState` Json发送内容:

           {
           "op": "publish",
           "topic": "/ros_robot_controller/pwm_servo/set_state",
           "msg": {
           "state": [
           {"id": [1], "position": [1500]},
           {"id": [2], "position": [1500]}
           ],
           "duration": 0.5
           }

    }

3.  进入机体遥控 / 右上角复位时的推荐中位姿态

    发布 `/ros_robot_controller/pwm_servo/set_state` topic 话题类型: `ros_robot_controller_msgs/msg/SetPWMServoState` Json发送内容:

           {
           "op": "publish",
           "topic": "/ros_robot_controller/pwm_servo/set_state",
           "msg": {
           "state": [
           {"id": [1], "position": [1500]},
           {"id": [2], "position": [1500]}
           ],
           "duration": 1.0
           }

    }

### 4.3 三轮差速底盘控制

三轮差速底盘控制使用 topic 形式，只有前进后退和左右旋转，没有平移。最终发送的内容为：

       {
         "op": "publish",
         "topic": "/controller/cmd_vel",
         "msg": {
           "linear":  {"x": 0.15, "y": 0.0, "z": 0.0},
           "angular": {"x": 0.0, "y": 0.0, "z": 0.0}
         }
       }

说明：

*   `linear.x`：前进为正，单位 m/s；后退为负；限幅：0.1-0.6
*   `linear.y`：固定为 0（差速无平移）
*   `angular.z`：逆时针为正，单位 rad/s；顺时针为负；限幅：0.2-2.0

停止时全部置 0。

## 5、阈值设置

参考以往阈值设置接口，总体一致。不同之处列表如下:

1.  原图与结果图分辨率均为 320x240
2.  视频源为 USB 相机

    视频地址: `http://192.168.xx.xx:8080/stream_viewer?topic=/usb_cam/image_raw`（主机为 Agent IP，非板子）
3.  在结果图上点选取色时，调用对应玩法的 `/xxx/set_target_color`（`interfaces/srv/SetPoint`），`data.x` / `data.y` 为相对画面宽高的归一化坐标（0～1）；`x=-1, y=-1` 表示清除目标色
4.  调整阈值调用 `/xxx/set_threshold`（`interfaces/srv/SetFloat64`）
5.  读取当前颜色调用 `/xxx/get_target_color`（`std_srvs/Trigger`），`message` 为 `R,G,B`

Json发送内容（以目标追踪为例）:

    {
        "op": "call_service",
        "service": "/object_tracking/set_target_color",
        "args": {
            "data": {"x": 0.5, "y": 0.5, "z": 0.0}
        }
    }



    {
        "op": "call_service",
        "service": "/object_tracking/set_threshold",
        "args": {
            "data": 0.5
        }
    }

## 6、手势控制

### 6.1 界面说明

1.  界面左侧有一个开关(switch)，为==启动控制==

    *   默认情况下进入玩法后程序即开始识别手势，但底盘不运动
    *   启动控制后，根据手势控制底盘运动（手势控制：

        比出“1”的手势 ➔ 执行前进指令。\ 比出“2”的手势 ➔ 执行后退指令。\ 比出“3”的手势 ➔ 执行左转指令。\ 比出“4”的手势 ➔ 执行右转指令。）
2.  结果画面地址 `http://192.168.xx.xx:8080/stream?topic=/gesture_control_node/image_result`（Agent IP）

### 6.2 加载玩法

调用 `/gesture_control_node/enter` 服务

    {
        "op": "call_service",
        "service": "/gesture_control_node/enter",
        "args": {}
    }

### 6.3 卸载玩法

调用 `/gesture_control_node/exit` 服务

    {
        "op": "call_service",
        "service": "/gesture_control_node/exit",
        "args": {}
    }

### 6.4 启动控制

调用 `/gesture_control_node/set_running` 服务

    {
        "op": "call_service",
        "service": "/gesture_control_node/set_running",
        "args": {
            data: true, # bool, true代表打开, false代表关闭
        }
    }

## 7、目标追踪

### 7.1 界面说明

1.  目标追踪为颜色追踪
2.  进入玩法后，在结果画面点选取色
3.  可通过开关控制==启动追踪==
4.  结果画面地址 `http://192.168.xx.xx:8080/stream?topic=/object_tracking/image_result`（Agent IP）

### 7.2 加载玩法

调用 `/object_tracking/enter` 服务

    {
        "op": "call_service",
        "service": "/object_tracking/enter",
        "args": {}
    }

### 7.3 卸载玩法

调用 `/object_tracking/exit` 服务

    {
        "op": "call_service",
        "service": "/object_tracking/exit",
        "args": {}
    }

### 7.4 启动追踪

调用 `/object_tracking/set_running` 服务

    {
        "op": "call_service",
        "service": "/object_tracking/set_running",
        "args": {
            data: true, # bool, true代表打开, false代表关闭
        }
    }

### 7.5 设置要追踪的颜色（画面点选）

调用 `/object_tracking/set_target_color` 服务

    {
        "op": "call_service",
        "service": "/object_tracking/set_target_color",
        "args": {
            "data": {"x": 0.5, "y": 0.5, "z": 0.0}
            # x,y 为归一化坐标；x=-1,y=-1 清除目标
        }
    }

## 8、视觉巡线

### 8.1 界面说明

1.  界面左侧有一个开关(switch)，为==启动巡线==

    *   默认进入玩法后可先在画面上取线颜色，底盘不运动
    *   启动巡线后按线行驶
2.  结果画面地址 `http://192.168.xx.xx:8080/stream?topic=/line_following/image_result`（Agent IP）

### 8.2 加载玩法

调用 `/line_following/enter` 服务

    {
        "op": "call_service",
        "service": "/line_following/enter",
        "args": {}
    }

### 8.3 卸载玩法

调用 `/line_following/exit` 服务

    {
        "op": "call_service",
        "service": "/line_following/exit",
        "args": {}
    }

### 8.4 启动巡线

调用 `/line_following/set_running` 服务

    {
        "op": "call_service",
        "service": "/line_following/set_running",
        "args": {
            data: true, # bool, true代表打开, false代表关闭
        }
    }

### 8.5 设置巡线颜色（画面点选）

调用 `/line_following/set_target_color` 服务

    {
        "op": "call_service",
        "service": "/line_following/set_target_color",
        "args": {
            "data": {"x": 0.5, "y": 0.5, "z": 0.0}
        }
    }

## 9、雷达玩法

### 9.1 界面说明

1.  界面需要有模式选择，对应：关 / 避障 / 跟随 / 警卫
2.  可调节距离阈值、扫描角度、速度
3.  本玩法无结果画面

### 9.2 加载玩法

调用 `/lidar_app/enter` 服务

    {
        "op": "call_service",
        "service": "/lidar_app/enter",
        "args": {}
    }

### 9.3 卸载玩法

调用 `/lidar_app/exit` 服务

    {
        "op": "call_service",
        "service": "/lidar_app/exit",
        "args": {}
    }

### 9.4 启动控制

调用 `/lidar_app/set_running` 服务

    {
        "op": "call_service",
        "service": "/lidar_app/set_running",
        "args": {
            data: 1 # int64, 0关 / 1避障 / 2跟随 / 3警卫
        }
    }

### 9.5 设置参数

调用 `/lidar_app/set_param` 服务

    {
        "op": "call_service",
        "service": "/lidar_app/set_param",
        "args": {
            data: [0.6, 90.0, 0.2]
            # float64[], [threshold(m), scan_angle(deg), speed(m/s)]
            # threshold: 0.3~1.5；scan_angle: 0~90；speed: >0
        }
    }

