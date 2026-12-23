# MicroROS

[English](README.md) | 中文

## 产品概述

### 关于 MicroROS

MicroROS 是一款基于 ROS 2 Humble 与 micro-ROS 打造的智能三轮移动机器人平台，面向嵌入式与 ROS 协同开发、自主导航、AI 视觉感知及多模态机器人教学与科研。小车以 ESP32-S3 为主控、AT32 为运动协处理器，通过 micro-ROS（uXRCE-DDS）直接与上位机 ROS 2 系统实时通信，无需在车端部署昂贵的 Linux 工控板即可构建完整的 ROS 2 机器人应用。

产品提供入门版、标准版与豪华版三档配置，支持从差速底盘控制、360° 激光雷达 SLAM 建图与自主导航，到无线图传视觉识别、2 自由度机械臂抓取、多机协同及大模型具身智能的完整学习与二次开发路径。

无论是学生、创客、高校教师还是机器人开发者，都可以借助 MicroROS 快速打通从单片机底层控制到 ROS 2 高层智能算法的全链路开发流程。

### 核心能力：嵌入式 micro-ROS 与完整 ROS 2 生态融合

MicroROS 通过清晰、稳定的软硬件分工架构，将轻量级微控制器与桌面级 ROS 2 能力无缝衔接。

**ESP32-S3 + AT32 双核电控架构**：主控板载 `ESP32-S3-WROOM-1` 模组，通过 Wi-Fi UDP（支持 AP 直连与 STA 局域网模式）或原生 USB CDC 运行 micro-ROS 客户端，并经由 I²C 与 `AT32F421K8U` 运动协处理器协同工作，完成 4 路编码电机驱动、QMI8658 六轴 IMU 姿态采集、四路巡线检测、PWM 舵机输出、蜂鸣器与电量监测。

**三轮差速移动与 360° 激光雷达**：紧凑型三轮差速底盘（后方双编码器减速电机 + 前方万向轮）搭载国科光芯 COIN-D6 360° ToF 单线激光雷达（`0.03–12 m`），结合上位机运动学解算与 EKF 里程计融合，支持雷达避障、SLAM 建图与 Nav2 自主导航。

**模块化视觉、机械臂与多机扩展**：标准版与豪华版配备 `ESP32S3-Cam`（GC2145 200 万像素）无线视觉模块，可通过 micro-ROS 发布图像流并支持网页端预览；豪华版进一步集成 2 自由度 PWM 机械夹爪与无线手柄控制。系统原生支持 `ROS_DOMAIN_ID` 与 `ROS_NAMESPACE` 隔离，便于开展多机协作与共享地图导航实验。

### 软件生态：从嵌入式固件到具身智能

MicroROS 仓库同步开源嵌入式 ESP-IDF 固件源码与上位机 ROS 2 Humble 完整工作空间。

**嵌入式 ESP-IDF 固件**：包含支持网页配网与串口 JSON 协议的 `ESP32-S3 UNO` 主控固件源码、`ESP32S3-Cam` 视觉模块固件源码、预编译 `.bin` 固件以及硬件原理图。

**SLAM 建图、导航与路网规划**：完整集成 `Gmapping`、`Cartographer`、`slam_toolbox` 建图、`AMCL` 定位、`Nav2` 单点/多点导航、路网规划以及双机/多机协同导航功能包。

**视觉识别、机器学习与大模型**：内置 OpenCV、MediaPipe、二维码与 AprilTag 识别、YOLO（YOLOv11 / YOLO26 及 OpenVINO 加速）目标检测、智能物流搬运、多模态大模型交互以及 OpenClaw 智能体技能编排示例。

### 你可以构建什么

**机器人基础** —— 三轮差速运动学控制、IMU 与线速度/角速度标定、里程计与 EKF 融合、键盘/手柄遥控、RViz URDF 模型可视化以及 WonderBot 手机 App 控制。

**激光雷达与自主导航** —— 雷达避障、跟随与警卫、2D SLAM 建图（`Gmapping` / `Cartographer` / `slam_toolbox`）、AMCL 定位、Nav2 多点导航与路网规划。

**AI 视觉与机械臂操作** —— ESP32-S3 无线图传、颜色阈值调节与色块追踪、视觉巡线、二维码/AprilTag 识别、人脸/姿态/手势识别、YOLO 路标与垃圾检测、2 自由度机械臂追踪夹取与智能物流搬运。

**多机协同与具身智能** —— 基于域与命名空间隔离的多机遥控与导航、在线/离线大模型语音与视觉理解控制，以及 OpenClaw 自然语言驱动的机器人技能调用。

## 官方资源

### 幻尔科技官方

- **官方网站**: [https://www.hiwonder.com/](https://www.hiwonder.com/)
- **官方文档**: [https://docs.hiwonder.com/](https://docs.hiwonder.com/)
- **技术支持**: support@hiwonder.com

## 快速开始

### 硬件准备

- MicroROS 智能小车（入门版 / 标准版 / 豪华版）
- ESP32-S3 UNO 主控板、AT32 电机驱动板、COIN-D6 激光雷达及 7.4V 2000mAh 锂电池
- `ESP32S3-Cam` 视觉模块（标准版/豪华版）及 2 自由度机械臂与无线手柄（豪华版）
- 运行 Ubuntu 22.04 与 ROS 2 Humble 的上位机（虚拟机或物理主机），与小车处于同一 2.4 GHz 局域网或直连小车 `HW-` 热点

### 软件环境搭建

1. 克隆本仓库（需提前启用 Git LFS，用于拉取模型权重、网格模型及预编译 `.bin` 固件）：

```bash
git lfs install
git clone https://github.com/Hiwonder/MicroROS.git ~/MicroROS
```

2. 按需检查 `ros2_ws/.typerc` 配置（出厂默认 `MACHINE_TYPE=MicroROS_Differential`、`ROS_DOMAIN_ID=0`、`MICROROS_AGENT_PORT=8888`），加载环境并编译 ROS 2 工作空间：

```bash
source ~/MicroROS/ros2_ws/env.sh
cd ~/MicroROS/ros2_ws
colcon build --event-handlers console_direct+ --cmake-args -DCMAKE_BUILD_TYPE=Release --symlink-install
source install/setup.bash
```

3. 启动 micro-ROS Agent 与机器人基础软件栈：

```bash
ros2 launch bringup bringup.launch.py start_agent:=true
```

4. 启动键盘遥控、SLAM 建图或自主导航等示例应用：

```bash
ros2 launch peripherals teleop_key_control.launch.py
ros2 launch slam slam.launch.py slam_method:=slam_toolbox
ros2 launch navigation navigation.launch.py map:=map_01
```

5. 如需二次开发或重新烧录车端固件，请参考 [`firmware/esp32s3_uno/README.md`](firmware/esp32s3_uno/README.md)（ESP-IDF 5.4.3）与 [`firmware/esp32s3_cam/`](firmware/esp32s3_cam/)（ESP-IDF >= 5.5），或直接使用 [`firmware/bin/`](firmware/bin/) 中的预编译固件。

## 仓库结构

```text
MicroROS/
├── ros2_ws/                        # ROS 2 Humble 上位机工作空间
│   ├── .typerc                     # 车型、ROS 域 ID、命名空间与通信参数配置
│   ├── env.sh                      # 一键加载 ROS 2 与第三方工作空间环境
│   └── src/
│       ├── bringup/                # 一键启动、系统服务脚本与命名空间管理
│       ├── micro_ros/              # micro-ROS XRCE-DDS Agent 与协议消息
│       ├── driver/                 # 运动学解算、EKF 里程计、SDK、舵机与底层驱动
│       ├── peripherals/            # 雷达滤波、IMU 滤波、图像解码与键盘/手柄遥控
│       ├── calibration/            # 线速度与角速度标定工具
│       ├── imu_calib/              # IMU 零偏校准功能包
│       ├── interfaces/             # 公共 ROS 2 消息与服务接口
│       ├── slam/                   # Gmapping、Cartographer 与 SLAM Toolbox 建图
│       ├── navigation/             # AMCL 定位、Nav2 导航与多机导航
│       ├── road_network/           # 路网规划与航点导航
│       ├── app/                    # 核心交互应用节点
│       ├── example/                # 视觉、MediaPipe、YOLO、机械臂与搬运示例
│       ├── factory_scene/          # 综合工厂场景任务
│       ├── smart_logistics/        # 智能物流分拣与搬运任务
│       ├── large_models/           # 大模型与语音 ROS 2 节点
│       ├── large_models_examples/  # 多模态大模型与函数调用应用示例
│       ├── simulations/            # URDF/Xacro 与 STL 机器人模型及 RViz 可视化
│       └── web_video_server/       # HTTP MJPEG 视频流预览服务
├── firmware/
│   ├── esp32s3_uno/                # ESP32-S3 主控板 ESP-IDF 固件源码
│   ├── esp32s3_cam/                # ESP32S3-Cam 视觉模块 ESP-IDF 固件源码
│   └── bin/                        # 预编译固件二进制文件 (.bin)
├── hardware/
│   └── schematics/                 # 主控板、视觉模块与扩展板硬件原理图 (PDF)
├── docs/
│   └── protocols/                  # 串口配置、摄像头、App 及 micro-ROS 话题/服务协议文档
├── software/                       # 上位机桌面工具（ESP32 Tool、Lab Tool、LabelImg 等）
├── third_party/                    # sclidar_ros2、gmapping_ws、third_party_ros2 与 YOLO 工具/权重
├── large_models/                   # 独立大模型 SDK 与离线/在线示例脚本
├── wifi_manager/                   # 设备发现与远程 Wi-Fi 配置服务
├── .openclaw/                      # OpenClaw 智能体工作区与 ROS 2 控制技能
├── LICENSE
├── README.md
└── README_cn.md
```

## 社区与支持

- **GitHub Issues**: 提交问题反馈和功能建议
- **邮件支持**: support@hiwonder.com
- **文档资料**: [https://docs.hiwonder.com/](https://docs.hiwonder.com/)

## 许可证

本项目基于 [MIT 许可证](LICENSE) 开源。

---

**幻尔科技** - 赋能机器人教育创新
