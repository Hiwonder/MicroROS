/**
 * @file robot_hardware.h
 * @brief Access the AT32 controller, QMI8658, line sensor, and lidar UART.
 *
 * 访问 AT32 控制器、QMI8658、四路巡线传感器和雷达串口。
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

/** Raw IMU sample converted to SI units (转换为 SI 单位的原始 IMU 采样). */
struct RobotImuSample {
    float acceleration_mps2[3];
    float angular_velocity_rps[3];
};

/**
 * Prepare the AT32 controller, lidar UART, and sensor I2C bus.
 *
 * 准备 AT32 控制器、雷达串口和传感器 I2C 总线。
 *
 * @return true when the AT32 safety task has confirmed zero motor/buzzer outputs
 *         (AT32 安全任务已确认电机与蜂鸣器零输出时返回 true)
 */
bool robot_hardware_prepare();

/** Allow actuator commands after the fail-safe has confirmed zero outputs (故障保护确认零输出后允许执行器指令). */
void robot_hardware_enable_outputs();

/** Lock actuator commands and keep retrying motor/buzzer shutdown (锁定执行器指令并持续重试关闭电机与蜂鸣器). */
void robot_hardware_disable_outputs();

/** Permanently block output re-enable until the ESP32 restarts (在 ESP32 重启前永久禁止重新使能输出). */
void robot_hardware_latch_shutdown();

/**
 * Wait until AT32 identity and zero motor/buzzer outputs are confirmed.
 *
 * 等待确认 AT32 身份以及电机和蜂鸣器零输出。
 *
 * @param timeout_ms Maximum wait in milliseconds (最长等待时间，单位毫秒)
 * @return true when the hardware is confirmed safe (硬件已确认安全时返回 true)
 */
bool robot_hardware_wait_safe(uint32_t timeout_ms);

/** Return whether actuator commands are enabled on a confirmed-safe AT32 link (返回已确认安全的 AT32 链路是否允许执行器指令). */
bool robot_hardware_is_ready();

/** Stop all motor targets and the ordinary buzzer output (停止全部电机目标与普通蜂鸣器输出). */
void robot_hardware_make_safe();

/**
 * Write four AT32 motor targets atomically as little-endian RPM x10 values.
 *
 * 以小端 RPM x10 数值原子写入四路 AT32 电机目标。
 *
 * @param rpm_x10 Four channel targets in M1..M4 order (按 M1..M4 排列的四路目标)
 * @return true when the I2C transaction succeeds (I2C 事务成功时返回 true)
 */
bool robot_hardware_write_motor_targets(const int16_t rpm_x10[4]);

/** Read the AT32 battery voltage in millivolts (读取 AT32 电池电压，单位 mV). */
bool robot_hardware_read_battery_mv(uint16_t *battery_mv);

/** Set the AT32 low-voltage alarm enable bit (设置 AT32 低压报警使能位). */
bool robot_hardware_set_low_voltage_enabled(bool enabled);

/** Read the AT32 low-voltage alarm enable bit (读取 AT32 低压报警使能位). */
bool robot_hardware_read_low_voltage_enabled(bool *enabled);

/** Set the AT32 low-voltage threshold in millivolts (设置 AT32 低压阈值，单位 mV). */
bool robot_hardware_set_low_voltage_threshold(uint16_t threshold_mv);

/** Read the AT32 low-voltage threshold in millivolts (读取 AT32 低压阈值，单位 mV). */
bool robot_hardware_read_low_voltage_threshold(uint16_t *threshold_mv);

/** Set one PWM-servo offset in microseconds (设置一路 PWM 舵机偏差，单位 us). */
bool robot_hardware_set_servo_offset(uint8_t id, int16_t offset_us);

/** Set one PWM-servo pulse and duration (设置一路 PWM 舵机脉宽与运行时间). */
bool robot_hardware_set_servo_pulse(uint8_t id, uint16_t pulse_us, uint16_t duration_ms);

/** Read one PWM-servo pulse in microseconds (读取一路 PWM 舵机脉宽，单位 us). */
bool robot_hardware_read_servo_pulse(uint8_t id, uint16_t *pulse_us);

/** Read one PWM-servo offset in microseconds (读取一路 PWM 舵机偏差，单位 us). */
bool robot_hardware_read_servo_offset(uint8_t id, int16_t *offset_us);

/** AT32 motor auto-calibration state (AT32 电机自动校准状态). */
enum RobotMotorCalibrationState {
    ROBOT_MOTOR_CALIB_IDLE = 0,     // 空闲，无结果 (idle, no result)
    ROBOT_MOTOR_CALIB_PENDING = 1,  // 命令已锁存，控制器尚未处理完 (command latched, not finished)
    ROBOT_MOTOR_CALIB_RUNNING = 2,  // 控制器报告校准进行中 (controller reports running)
    ROBOT_MOTOR_CALIB_SUCCESS = 3,  // 校准成功 (calibration succeeded)
    ROBOT_MOTOR_CALIB_FAILED = 4,   // 校准失败或总线读取失败 (failed, or the bus read failed)
};

/**
 * Queue one AT32 motor auto-calibration run for the given channel mask.
 *
 * 按通道掩码下发一次 AT32 电机自动校准命令。
 *
 * @param motor_mask bit0..bit3 = M1..M4, 0xFF = all, 0x00 rejected
 *                   (通道掩码，bit0~3 对应 M1~M4，0xFF 表示全部，0x00 非法)
 * @return true when the command was written (命令写入成功时返回 true)
 */
bool robot_hardware_start_motor_calibration(uint8_t motor_mask);

/** Read the current motor auto-calibration state (读取当前电机自动校准状态). */
RobotMotorCalibrationState robot_hardware_motor_calibration_state();

/**
 * Read the per-channel calibration products left by the last auto-calibration.
 *
 * 读取上一次自动校准留下的各路校准产物。
 *
 * @param min_start Per-channel start dead-zone PWM (各路启动死区 PWM)
 * @param min_run Per-channel run dead-zone PWM (各路运行死区 PWM)
 * @param ff_x10 Per-channel feed-forward slope x10 (各路前馈斜率 x10)
 * @return true when every channel was read back (全部通道读取成功时返回 true)
 */
bool robot_hardware_read_motor_calibration_products(uint16_t min_start[4],
                                                    uint16_t min_run[4],
                                                    int16_t ff_x10[4]);

/** Set the ordinary AT32 buzzer output (设置 AT32 普通蜂鸣器输出). */
bool robot_hardware_set_buzzer(uint16_t frequency_hz, uint8_t duty_percent);

/**
 * Start one short AT32 buzzer tone as press feedback.
 *
 * 通过 AT32 蜂鸣器发出一声短促的按键反馈音。
 *
 * The call returns as soon as the tone is written; the AT32 safety task writes
 * the silence once the sounding time has elapsed.
 * 写入音调后本调用立即返回，鸣响时长到期后由 AT32 安全任务写入静音。
 *
 * @param frequency_hz Tone frequency in hertz (音调频率，单位 Hz)
 * @param duty_percent Duty cycle 1-99 (占空比 1-99)
 * @param duration_ms Sounding time in milliseconds (鸣响时长，单位毫秒)
 * @return true when the tone was written (音调写入成功时返回 true)
 */
bool robot_hardware_beep_acknowledge(uint16_t frequency_hz, uint8_t duty_percent,
                                     uint16_t duration_ms);

/**
 * Report whether a press-feedback tone is still waiting for its silence.
 *
 * 查询按键反馈音是否仍在等待静音。
 *
 * @return true while the tone is sounding or its silence write keeps failing
 *         (提示音仍在鸣响或静音写入持续失败时为 true)
 */
bool robot_hardware_beep_pending();

/** Retry the sensor bus setup without touching the AT32 safety task (重试传感器总线初始化且不触碰 AT32 安全任务). */
void robot_hardware_poll_sensors();

/** Read one fresh QMI8658 acceleration/gyro sample (读取一帧新的 QMI8658 加速度与陀螺仪采样). */
bool robot_hardware_read_imu(RobotImuSample *sample);

/** Read the low four line-sensor bits from register 0x01 (从寄存器 0x01 读取巡线低四位). */
bool robot_hardware_read_line_sensor(uint8_t *line_bits);

/**
 * Forward the active Wi-Fi credentials to the vision module on the sensor I2C bus.
 *
 * 把当前生效的 Wi-Fi 凭据转发给传感器 I2C 总线上的视觉模块。
 *
 * Only stores the pair; the module starts associating when it receives the association
 * command that follows every other parameter, so nothing connects on these two writes.
 * 这里只暂存这一对凭据；模块要等到所有参数写完后收到联网命令才开始关联，这两次写入不会触发联网。
 *
 * Nothing is transmitted unless the module answers a probe at its address, so a
 * missing module is skipped quietly instead of reporting errors.
 * 只有在该地址探测到应答时才发送；模块不存在时静默跳过，不报错。
 *
 * @param ssid SSID to forward (要转发的 SSID)
 * @param password Password to forward (要转发的密码)
 * @return true when both writes reached the module (两次写入都送达时返回 true)
 */
bool robot_hardware_vision_send_credentials(const char *ssid, const char *password);

/**
 * Ask the vision module to join the hotspot it was just configured with.
 *
 * 让视觉模块开始连接它刚刚配置好的热点。
 *
 * Called once, after every credential and agent parameter has been written: the module
 * starts associating on this command and stops accepting new ones for a while.
 * 在凭据与 agent 参数全部写完之后调用一次：模块收到这条命令就开始联网，短时间内不再接收新命令。
 *
 * @return true when the request reached the module (请求送达模块时返回 true)
 */
bool robot_hardware_vision_connect();

/** Every value the camera can report (摄像头可回报的全部信息). */
struct RobotCameraInfo {
    uint8_t state;        // 1/2/4/8/16, 0xFF = 未知 (unknown)
    char sta_ssid[33];
    char current_ip[16];
    char version[16];
    char ros_ip[16];
    int32_t ros_id;
    uint16_t ros_port;
    uint8_t ros_connect;
    uint16_t cam_quality;
};

#define ROBOT_CAMERA_STATE_UNKNOWN 0xFF

/**
 * Query every value the camera can report.
 *
 * 查询摄像头能回报的全部信息。
 *
 * @param info Destination structure (目标结构体)
 * @return true when the camera answered and its reply parsed (应答且解析成功时返回 true)
 */
bool robot_hardware_camera_query(RobotCameraInfo *info);

/**
 * Set the camera JPEG quality (1~100).
 *
 * 设置摄像头 JPEG 图像质量（1~100）。
 *
 * @return true when the command reached the camera (命令送达时返回 true)
 */
bool robot_hardware_camera_set_quality(uint16_t quality);

/**
 * Stage the camera ROS parameters and optionally commit them to its NVS.
 *
 * 暂存摄像头的 ROS 参数，并可选地提交到其 NVS。
 *
 * @param ros_ip Agent IP, nullptr = leave unchanged (agent IP，nullptr = 不改)
 * @param ros_port Agent port, 0 = leave unchanged (agent 端口，0 = 不改)
 * @param ros_id Domain id, -1 = leave unchanged (域号，-1 = 不改)
 * @return true when every command reached the camera (所有命令送达时返回 true)
 */
bool robot_hardware_camera_set_ros_params(const char *ros_ip, uint16_t ros_port,
                                          int32_t ros_id);

/**
 * Drain currently available lidar UART bytes without parsing them.
 *
 * 读取当前可用的雷达串口字节，不做协议解析。
 *
 * @param data Destination buffer (目标缓冲区)
 * @param capacity Buffer capacity in bytes (缓冲区容量，单位字节)
 * @return number of bytes read, or a negative UART error (读取字节数，UART 错误时为负值)
 */
int robot_hardware_read_lidar(uint8_t *data, size_t capacity);
