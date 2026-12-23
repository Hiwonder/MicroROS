# Original robot bringup: namespace support

One LAN host runs one Agent and one robot. Keep the same exported `ROS_DOMAIN_ID`
on every host. Source `/home/ubuntu/ros2_ws/env.sh` to load `.typerc`; configure:

```bash
export ROS_NAMESPACE=robot1  # empty (default) keeps single-robot names
export ROS_DOMAIN_ID=111  # example: use the same value on all hosts
```

```bash
ros2 launch bringup bringup.launch.py namespace:=robot1
ros2 launch bringup bringup.launch.py namespace:=robot2 start_agent:=true
ros2 launch controller controller.launch.py namespace:=robot1 enable_servo_controller:=false
ros2 launch peripherals lidar_filter.launch.py namespace:=robot1
```

`namespace:=` overrides the environment, including `namespace:=` for the root.
Standalone controller, peripherals, servo, board, description, app and Agent
launches use the same environment default. Includes share the selected namespace;
they do not append it repeatedly. The existing `sdk.namespace` helper is installed
with `sdk` (no extra runtime package).

## Shared map contract

- `/tf` and `/tf_static` are global on all hosts. `map` is the common unprefixed
  fixed frame. Every robot frame is unique: `robot1/odom`,
  `robot1/base_footprint`, `robot1/imu_link`, `robot1/lidar_frame`, `robot1/usb_cam`.
- Business topics and services belong to the robot namespace, for example
  `/robot1/odom`, `/robot1/imu`, `/robot1/scan`,
  `/robot1/controller/cmd_vel`, `/robot1/usb_cam/image_raw`.
- A shared-map localization/navigation stack must connect `map` to each robot's
  prefixed odometry tree and consume that robot's namespaced sensor topics.
  Multiple independent map publishers must not compete for one `/map`.
- Camera decoding and IMU calibration set the configured robot frame even when
  incoming firmware headers contain an unprefixed frame.

## Firmware and Agent prerequisite

The namespace of the Agent does **not** change firmware-created ROS names.
The current device runtime does not expose a `ros_namespace` setting. For a
nonempty namespace, both firmware devices must first create topics/services in the matching
namespace and use the intended shared domain. Host-only launch changes cannot
isolate firmware that still publishes root topics. Firmware editing/flashing is
outside this change.

`start_agent` defaults to `false`: the AP-guarded `start_app_node.sh` already runs
one Agent separately and explicitly keeps the bringup Agent disabled. For manual
LAN startup either run that one Agent separately or set `start_agent:=true`.
AP/STA/UART transport, environment-selected UDP ports, UART device/baud and
`XRCE_DOMAIN_ID_OVERRIDE` remain supported by the original Agent launch. Servo
startup is owned by controller only and honors `enable_servo_controller`.
No active service is changed or restarted by these source/build changes.
