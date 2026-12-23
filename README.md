# MicroROS

English | [中文](README_cn.md)

## Product Overview

### About MicroROS

MicroROS is an intelligent three-wheel mobile robot platform built on ROS 2 Humble and micro-ROS, designed for embedded-to-ROS integration, autonomous navigation, AI vision, and multimodal robotics education. Powered by an ESP32-S3 main controller and an AT32 motion coprocessor, it connects real-time onboard hardware directly to a full ROS 2 ecosystem over micro-ROS (uXRCE-DDS) without requiring an onboard Linux single-board computer.

Available in Starter, Standard, and Deluxe hardware configurations, MicroROS scales cleanly from differential chassis control and 360° LiDAR SLAM to wireless camera perception, 2-DOF robotic arm manipulation, multi-robot coordination, and large-model AI interaction.

Whether you are a student, maker, educator, or robotics developer, MicroROS gives you an open, modular platform to learn how embedded microcontrollers and ROS 2 applications work together in real robotics projects.

### The Core: Embedded micro-ROS Meets Full ROS 2 Capability

MicroROS bridges lightweight microcontroller hardware and desktop-class ROS 2 robotics through a clean, deterministic architecture.

**ESP32-S3 + AT32 Dual-Controller Architecture**: An `ESP32-S3-WROOM-1` module runs the micro-ROS client over Wi-Fi UDP (AP direct mode or LAN STA mode) or USB CDC, communicating via I²C with an `AT32F421K8U` motion coprocessor that handles 4-channel H-bridge motor drivers with AB-phase quadrature encoders, QMI8658 6-axis IMU sensing, 4-way line sensors, PWM servos, and buzzer feedback.

**Differential Mobility & 360° LiDAR**: A compact three-wheel differential chassis (two rear encoder gear motors and a front omni caster wheel) pairs with a COIN-D6 360° ToF single-line LiDAR (`0.03–12 m`), enabling EKF sensor fusion, obstacle avoidance, SLAM mapping, and Nav2 autonomous navigation.

**Modular Vision, Arm & Multi-Robot Expansion**: Standard and Deluxe configurations add an `ESP32S3-Cam` (GC2145 2MP) wireless vision module publishing compressed ROS 2 image streams alongside an MJPEG preview server. The Deluxe edition further adds a 2-DOF PWM servo gripper arm and wireless gamepad control, while built-in `ROS_DOMAIN_ID` and `ROS_NAMESPACE` support enables isolated multi-robot deployments on a shared map.

### The Software Stack: From Firmware to Embodied AI

MicroROS provides both the embedded ESP-IDF firmware and the complete ROS 2 Humble host software workspace.

**Embedded ESP-IDF Firmware**: Includes configurable `ESP32-S3 UNO` main controller firmware (with captive-portal web provisioning, UART JSON configuration protocol, and OTA-ready partition layout) and `ESP32S3-Cam` vision bridge firmware, plus prebuilt `.bin` images and hardware schematics.

**SLAM, Navigation & Road Networks**: Full ROS 2 support for `Gmapping`, `Cartographer`, and `slam_toolbox` mapping, `AMCL` localization, `Nav2` single/multi-point navigation, road-network planning, and multi-robot coordinated navigation.

**Vision, Machine Learning & Multimodal AI**: Ready-to-run OpenCV, MediaPipe, QR/AprilTag, YOLO (YOLOv11 / YOLO26 with OpenVINO acceleration), smart logistics, multimodal LLM/VLM interaction, and OpenClaw autonomous skill workflows.

### What You Can Build

**Robot Fundamentals** — Differential chassis kinematics, IMU & velocity calibration, odometry & EKF fusion, keyboard & gamepad teleoperation, URDF visualization in RViz, and WonderBot mobile app control.

**LiDAR & Autonomous Navigation** — LiDAR obstacle avoidance, following, and sentry patrol; 2D SLAM mapping (`Gmapping`, `Cartographer`, `slam_toolbox`); AMCL localization, Nav2 waypoint navigation, and road-network routing.

**AI Vision & Manipulation** — Wireless ESP32-S3 camera streaming, color threshold tuning and tracking, line following, QR & AprilTag detection, face/pose/gesture recognition, YOLO traffic/object detection, 2-DOF arm pick-and-place, and smart logistics transport.

**Multi-Robot & Embodied AI** — Domain- and namespace-isolated multi-robot teleoperation and shared-map navigation, voice/text LLM & VLM robot control, and OpenClaw skill-driven autonomous tasks.

## Official Resources

### Official Hiwonder

- **Official Website**: [https://www.hiwonder.com/](https://www.hiwonder.com/)
- **Official Documentation**: [https://docs.hiwonder.com/](https://docs.hiwonder.com/)
- **Technical Support**: support@hiwonder.com

## Getting Started

### Hardware Requirements

- MicroROS smart robot car (Starter, Standard, or Deluxe configuration)
- ESP32-S3 UNO control board, AT32 motor driver board, COIN-D6 LiDAR, and 7.4V 2000mAh Li-ion battery
- `ESP32S3-Cam` vision module (Standard & Deluxe) and 2-DOF robotic arm + wireless gamepad (Deluxe)
- Host PC / Ubuntu 22.04 environment (native or VM) running ROS 2 Humble on the same 2.4 GHz network or connected to the robot's `HW-` AP hotspot

### Software Setup

1. Clone this repository (with Git LFS enabled for model weights, meshes, and prebuilt `.bin` firmware):

```bash
git lfs install
git clone https://github.com/Hiwonder/MicroROS.git ~/MicroROS
```

2. Configure `ros2_ws/.typerc` if needed (default factory settings use `MACHINE_TYPE=MicroROS_Differential`, `ROS_DOMAIN_ID=0`, `MICROROS_AGENT_PORT=8888`), then load the environment and build the ROS 2 workspace:

```bash
source ~/MicroROS/ros2_ws/env.sh
cd ~/MicroROS/ros2_ws
colcon build --event-handlers console_direct+ --cmake-args -DCMAKE_BUILD_TYPE=Release --symlink-install
source install/setup.bash
```

3. Start the micro-ROS Agent and bring up the robot stack:

```bash
ros2 launch bringup bringup.launch.py start_agent:=true
```

4. Run a sample application such as teleoperation, SLAM mapping, or autonomous navigation:

```bash
ros2 launch peripherals teleop_key_control.launch.py
ros2 launch slam slam.launch.py slam_method:=slam_toolbox
ros2 launch navigation navigation.launch.py map:=map_01
```

5. For firmware customization and flashing, refer to [`firmware/esp32s3_uno/README.md`](firmware/esp32s3_uno/README.md) (ESP-IDF 5.4.3) and [`firmware/esp32s3_cam/`](firmware/esp32s3_cam/) (ESP-IDF >= 5.5), or flash the prebuilt binaries in [`firmware/bin/`](firmware/bin/).

## Repository Structure

```text
MicroROS/
├── ros2_ws/                        # ROS 2 Humble host workspace
│   ├── .typerc                     # Robot type, domain ID, namespace & network config
│   ├── env.sh                      # One-step ROS 2 environment setup
│   └── src/
│       ├── bringup/                # Main launch files, systemd scripts & startup checks
│       ├── micro_ros/              # micro-ROS XRCE-DDS Agent & custom messages
│       ├── driver/                 # Kinematics, EKF odometry, SDK, servo & board drivers
│       ├── peripherals/            # LiDAR/IMU filters, image decode, keyboard & joystick teleop
│       ├── calibration/            # Linear and angular velocity calibration
│       ├── imu_calib/              # IMU bias calibration package
│       ├── interfaces/             # Shared ROS 2 messages and services
│       ├── slam/                   # Gmapping, Cartographer & SLAM Toolbox workflows
│       ├── navigation/             # AMCL localization, Nav2 & multi-robot navigation
│       ├── road_network/           # Waypoint and road-network navigation
│       ├── app/                    # Core interactive robot applications
│       ├── example/                # Vision, MediaPipe, YOLO, arm & transport examples
│       ├── factory_scene/          # Integrated factory scenario tasks
│       ├── smart_logistics/        # Smart logistics sorting & transport tasks
│       ├── large_models/           # ROS 2 multimodal AI & speech nodes
│       ├── large_models_examples/  # LLM/VLM & function-calling robot demos
│       ├── simulations/            # URDF/Xacro & STL robot description for RViz
│       └── web_video_server/       # HTTP MJPEG stream preview server
├── firmware/
│   ├── esp32s3_uno/                # ESP32-S3 main controller ESP-IDF firmware source
│   ├── esp32s3_cam/                # ESP32S3-Cam vision module ESP-IDF firmware source
│   └── bin/                        # Prebuilt firmware binaries (.bin)
├── hardware/
│   └── schematics/                 # Controller, vision module & expansion board schematics (PDF)
├── docs/
│   └── protocols/                  # UART config, camera, app & micro-ROS topic/service protocols
├── software/                       # Desktop tools (ESP32 Tool, Lab Tool, LabelImg, Servo/Motor calib)
├── third_party/                    # sclidar_ros2, gmapping_ws, third_party_ros2 & YOLO weights/tools
├── large_models/                   # Standalone multimodal AI SDK & demo scripts
├── wifi_manager/                   # Device discovery & remote Wi-Fi configuration services
├── .openclaw/                      # OpenClaw agent workspace & ROS 2 control skills
├── LICENSE
├── README.md
└── README_cn.md
```

## Community & Support

- **GitHub Issues**: Report bugs and request features
- **Email Support**: support@hiwonder.com
- **Documentation**: [https://docs.hiwonder.com/](https://docs.hiwonder.com/)

## License

This project is open-source and available for educational and research purposes.

---

**Hiwonder** - Empowering Innovation in Robotics Education
