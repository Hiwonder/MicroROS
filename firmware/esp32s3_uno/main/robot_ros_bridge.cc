/**
 * @file robot_ros_bridge.cc
 * @brief Implement the required micro-ROS API on top of physical robot hardware.
 *
 * 在真实机器人硬件之上实现所需的 micro-ROS 接口。
 */
#include "robot_ros_bridge.h"

#include <algorithm>
#include <math.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "rmw_microros/rmw_microros.h"
#include "rosidl_runtime_c/primitives_sequence_functions.h"
#include "rosidl_runtime_c/string_functions.h"
#include "sensor_msgs/msg/imu.h"
#include "std_msgs/msg/int32.h"
#include "std_msgs/msg/u_int16.h"
#include "std_msgs/msg/u_int8_multi_array.h"
#include "std_msgs/msg/detail/multi_array_dimension__functions.h"
#include "std_srvs/srv/trigger.h"

#include "ros_robot_controller_msgs/msg/buzzer_control.h"
#include "ros_robot_controller_msgs/msg/buzzer_state.h"
#include "ros_robot_controller_msgs/msg/get_pwm_servo_cmd.h"
#include "ros_robot_controller_msgs/msg/motor_state.h"
#include "ros_robot_controller_msgs/msg/motors_state.h"
#include "ros_robot_controller_msgs/msg/pwm_servo_state.h"
#include "ros_robot_controller_msgs/msg/set_pwm_servo_state.h"
#include "ros_robot_controller_msgs/srv/get_pwm_servo_state.h"
#include "ros_robot_controller_msgs/srv/low_voltage_alarm.h"
#include "ros_robot_controller_msgs/srv/motor_calibrate.h"
#include "ros_robot_controller_msgs/srv/camera_config.h"

#include "robot_hardware.h"

namespace {

static const char *TAG = "robot_ros_bridge";

static constexpr size_t MOTOR_COUNT = 4;
static constexpr size_t MAX_SERVO_GROUPS = 4;
static constexpr size_t MAX_SERVO_IDS_PER_GROUP = 4;
static constexpr size_t MAX_BUZZER_STEPS = 8;
// Leave room for CDR and XRCE headers inside the 512-byte transport MTU.
// 在 512 字节传输 MTU 内为 CDR 与 XRCE 头部预留空间。
static constexpr size_t MAX_LIDAR_CHUNK = 256;
static constexpr float WHEEL_DIAMETER_M = 0.065f;
static constexpr int64_t BATTERY_INTERVAL_US = 500000;
static constexpr int64_t IMU_INTERVAL_US = 10000;
static constexpr int64_t LINE_INTERVAL_US = 45000;
static constexpr int8_t MOTOR_DIRECTION[MOTOR_COUNT] = {1, 1, 1, 1};
// The service waits for the whole run so the caller receives the result directly. The
// wait scales with the channel count because this controller calibrates sequentially
// (~40 s per channel, measured); a blocking wait stops the executor, so it is capped.
// 服务等待整轮校准结束，使调用方直接拿到结果。等待时间随通道数缩放（实测每路约 40 s）；
// 阻塞期间 executor 停摆，因此设有上限。
static constexpr uint32_t MOTOR_CALIBRATION_WAIT_PER_CHANNEL_MS = 45000;
static constexpr uint32_t MOTOR_CALIBRATION_WAIT_MAX_MS = 200000;
static constexpr int64_t MOTOR_CALIBRATION_POLL_INTERVAL_US = 500000;
// Safety net: a run that never reports anything must not block later requests.
// 兜底：始终没有任何回报的校准不得阻塞后续请求。
static constexpr int64_t MOTOR_CALIBRATION_TRACK_TIMEOUT_US = 300000000;

/** Calibration session reported back to the caller (回报给调用方的校准会话状态). */
enum CalibrationSession : uint8_t {
    CALIBRATION_SESSION_IDLE = 0,      // 本会话尚无校准记录 (no run in this session)
    CALIBRATION_SESSION_RUNNING = 1,   // 校准中 (running)
    CALIBRATION_SESSION_FINISHED = 2,  // 已完成，产物可读 (finished, products available)
};

static CalibrationSession g_calibration_session = CALIBRATION_SESSION_IDLE;
static uint8_t g_calibration_mask = 0;
static int64_t g_calibration_started_us = 0;
static int64_t g_last_calibration_poll_us = 0;
static bool g_calibration_seen_busy = false;
static uint16_t g_calibration_min_start[MOTOR_COUNT] = {0, 0, 0, 0};
static uint16_t g_calibration_min_run[MOTOR_COUNT] = {0, 0, 0, 0};
static int16_t g_calibration_ff_x10[MOTOR_COUNT] = {0, 0, 0, 0};

static void store_calibration_products()
{
    if (!robot_hardware_read_motor_calibration_products(
            g_calibration_min_start, g_calibration_min_run, g_calibration_ff_x10)) {
        ESP_LOGW(TAG, "Motor calibration products could not be read");
        return;
    }
    ESP_LOGI(TAG,
             "Calibration products: min_start=%u/%u/%u/%u min_run=%u/%u/%u/%u ff_x10=%d/%d/%d/%d",
             (unsigned)g_calibration_min_start[0], (unsigned)g_calibration_min_start[1],
             (unsigned)g_calibration_min_start[2], (unsigned)g_calibration_min_start[3],
             (unsigned)g_calibration_min_run[0], (unsigned)g_calibration_min_run[1],
             (unsigned)g_calibration_min_run[2], (unsigned)g_calibration_min_run[3],
             (int)g_calibration_ff_x10[0], (int)g_calibration_ff_x10[1],
             (int)g_calibration_ff_x10[2], (int)g_calibration_ff_x10[3]);
}

static void conclude_calibration()
{
    g_calibration_session = CALIBRATION_SESSION_FINISHED;
    g_calibration_started_us = 0;
    store_calibration_products();
}

static CalibrationSession advance_calibration()
{
    if (g_calibration_session != CALIBRATION_SESSION_RUNNING) {
        return g_calibration_session;
    }
    const RobotMotorCalibrationState state = robot_hardware_motor_calibration_state();
    if (state == ROBOT_MOTOR_CALIB_SUCCESS || state == ROBOT_MOTOR_CALIB_FAILED) {
        ESP_LOGI(TAG, "Motor calibration (mask 0x%02X) reported %s", g_calibration_mask,
                 state == ROBOT_MOTOR_CALIB_SUCCESS ? "success" : "failure");
        conclude_calibration();
        return g_calibration_session;
    }
    if (state == ROBOT_MOTOR_CALIB_PENDING || state == ROBOT_MOTOR_CALIB_RUNNING) {
        g_calibration_seen_busy = true;
        return g_calibration_session;
    }
    // IDLE only means "over" once the run was seen busy: this controller clears the
    // command byte when it finishes and publishes no verdict of its own.
    // 只有观察到"忙碌"之后 IDLE 才代表结束：本板控制器结束时清掉命令字节，不单独回报结论。
    if (g_calibration_seen_busy) {
        ESP_LOGI(TAG, "Motor calibration (mask 0x%02X) finished (no verdict reported)",
                 g_calibration_mask);
        conclude_calibration();
    }
    return g_calibration_session;
}


/** One scheduled buzzer tone and its repeat timing (一个蜂鸣器音调及其重复时序). */
struct BuzzerStep {
    uint16_t frequency_hz;
    int64_t on_time_us;
    int64_t off_time_us;
    uint16_t repeat;
};

static rcl_publisher_t g_battery_publisher;
static rcl_publisher_t g_imu_publisher;
static rcl_publisher_t g_line_publisher;
static rcl_publisher_t g_lidar_publisher;
static rcl_subscription_t g_motor_subscription;
static rcl_subscription_t g_servo_subscription;
static rcl_subscription_t g_buzzer_subscription;
static rcl_service_t g_status_service;
static rcl_service_t g_low_voltage_service;
static rcl_service_t g_get_servo_service;
static rcl_service_t g_calibration_service;
static rcl_service_t g_camera_config_service;
static ros_robot_controller_msgs__srv__CameraConfig_Request g_camera_config_request;
static ros_robot_controller_msgs__srv__CameraConfig_Response g_camera_config_response;
static ros_robot_controller_msgs__srv__MotorCalibrate_Request g_calibration_request;
static ros_robot_controller_msgs__srv__MotorCalibrate_Response g_calibration_response;
static rclc_executor_t g_executor;

static size_t g_publishers_initialized = 0;
static size_t g_subscriptions_initialized = 0;
static size_t g_services_initialized = 0;
static bool g_executor_initialized = false;
static bool g_executor_ready = false;
static bool g_messages_ready = false;

static std_msgs__msg__UInt16 g_battery_message;
static sensor_msgs__msg__Imu g_imu_message;
static std_msgs__msg__Int32 g_line_message;
static std_msgs__msg__UInt8MultiArray g_lidar_message;
static ros_robot_controller_msgs__msg__MotorsState g_motor_message;
static ros_robot_controller_msgs__msg__SetPWMServoState g_servo_message;
static ros_robot_controller_msgs__msg__BuzzerState g_buzzer_message;
static std_srvs__srv__Trigger_Request g_status_request;
static std_srvs__srv__Trigger_Response g_status_response;
static ros_robot_controller_msgs__srv__LowVoltageAlarm_Request g_low_voltage_request;
static ros_robot_controller_msgs__srv__LowVoltageAlarm_Response g_low_voltage_response;
static ros_robot_controller_msgs__srv__GetPWMServoState_Request g_get_servo_request;
static ros_robot_controller_msgs__srv__GetPWMServoState_Response g_get_servo_response;

static int64_t g_last_battery_publish_us = 0;
static int64_t g_last_imu_publish_us = 0;
static int64_t g_last_line_publish_us = 0;
static uint32_t g_lidar_chunk_sequence = 0;
static uint32_t g_lidar_byte_offset = 0;

static BuzzerStep g_buzzer_steps[MAX_BUZZER_STEPS];
static size_t g_buzzer_step_count = 0;
static size_t g_buzzer_step_index = 0;
static uint16_t g_buzzer_repeats_left = 0;
static int64_t g_buzzer_deadline_us = 0;
static bool g_buzzer_phase_on = false;
static bool g_buzzer_active = false;

static bool initialize_pwm_state_storage(
    ros_robot_controller_msgs__msg__PWMServoState *state, size_t capacity)
{
    if (state == nullptr) {
        return false;
    }
    if (!rosidl_runtime_c__uint8__Sequence__init(&state->id, capacity) ||
        !rosidl_runtime_c__uint16__Sequence__init(&state->position, capacity) ||
        !rosidl_runtime_c__int16__Sequence__init(&state->offset, capacity)) {
        return false;
    }
    state->id.size = 0;
    state->position.size = 0;
    state->offset.size = 0;
    return true;
}

static bool initialize_messages()
{
    memset(&g_battery_message, 0, sizeof(g_battery_message));
    memset(&g_imu_message, 0, sizeof(g_imu_message));
    memset(&g_line_message, 0, sizeof(g_line_message));
    memset(&g_lidar_message, 0, sizeof(g_lidar_message));
    memset(&g_motor_message, 0, sizeof(g_motor_message));
    memset(&g_servo_message, 0, sizeof(g_servo_message));
    memset(&g_buzzer_message, 0, sizeof(g_buzzer_message));
    memset(&g_status_request, 0, sizeof(g_status_request));
    memset(&g_status_response, 0, sizeof(g_status_response));
    memset(&g_low_voltage_request, 0, sizeof(g_low_voltage_request));
    memset(&g_low_voltage_response, 0, sizeof(g_low_voltage_response));
    memset(&g_get_servo_request, 0, sizeof(g_get_servo_request));
    memset(&g_get_servo_response, 0, sizeof(g_get_servo_response));
    memset(&g_calibration_request, 0, sizeof(g_calibration_request));
    memset(&g_calibration_response, 0, sizeof(g_calibration_response));
    memset(&g_camera_config_request, 0, sizeof(g_camera_config_request));
    memset(&g_camera_config_response, 0, sizeof(g_camera_config_response));

    if (!std_msgs__msg__UInt16__init(&g_battery_message) ||
        !sensor_msgs__msg__Imu__init(&g_imu_message) ||
        !std_msgs__msg__Int32__init(&g_line_message) ||
        !std_msgs__msg__UInt8MultiArray__init(&g_lidar_message) ||
        !ros_robot_controller_msgs__msg__MotorsState__init(&g_motor_message) ||
        !ros_robot_controller_msgs__msg__SetPWMServoState__init(&g_servo_message) ||
        !ros_robot_controller_msgs__msg__BuzzerState__init(&g_buzzer_message) ||
        !std_srvs__srv__Trigger_Request__init(&g_status_request) ||
        !std_srvs__srv__Trigger_Response__init(&g_status_response) ||
        !ros_robot_controller_msgs__srv__LowVoltageAlarm_Request__init(&g_low_voltage_request) ||
        !ros_robot_controller_msgs__srv__LowVoltageAlarm_Response__init(&g_low_voltage_response) ||
        !ros_robot_controller_msgs__srv__GetPWMServoState_Request__init(&g_get_servo_request) ||
        !ros_robot_controller_msgs__srv__GetPWMServoState_Response__init(&g_get_servo_response) ||
        !ros_robot_controller_msgs__srv__MotorCalibrate_Request__init(&g_calibration_request) ||
        !ros_robot_controller_msgs__srv__MotorCalibrate_Response__init(&g_calibration_response) ||
        !ros_robot_controller_msgs__srv__CameraConfig_Request__init(&g_camera_config_request) ||
        !ros_robot_controller_msgs__srv__CameraConfig_Response__init(&g_camera_config_response)) {
        return false;
    }

    if (!rosidl_runtime_c__String__assign(&g_imu_message.header.frame_id, "imu_link") ||
        !rosidl_runtime_c__uint8__Sequence__init(&g_lidar_message.data, MAX_LIDAR_CHUNK) ||
        !std_msgs__msg__MultiArrayDimension__Sequence__init(&g_lidar_message.layout.dim, 2) ||
        !ros_robot_controller_msgs__msg__MotorState__Sequence__init(
            &g_motor_message.data, MOTOR_COUNT) ||
        !ros_robot_controller_msgs__msg__PWMServoState__Sequence__init(
            &g_servo_message.state, MAX_SERVO_GROUPS) ||
        !ros_robot_controller_msgs__msg__BuzzerControl__Sequence__init(
            &g_buzzer_message.data, MAX_BUZZER_STEPS) ||
        !ros_robot_controller_msgs__msg__GetPWMServoCmd__Sequence__init(
            &g_get_servo_request.cmd, MAX_SERVO_GROUPS) ||
        !ros_robot_controller_msgs__msg__PWMServoState__Sequence__init(
            &g_get_servo_response.state, MAX_SERVO_GROUPS) ||
        !rosidl_runtime_c__String__assign(&g_low_voltage_request.read, "NULL")) {
        return false;
    }

    g_lidar_message.data.size = 0;
    g_lidar_message.layout.dim.size = 2;
    g_lidar_message.layout.data_offset = 0;
    if (!rosidl_runtime_c__String__assign(
            &g_lidar_message.layout.dim.data[0].label, "chunk_seq") ||
        !rosidl_runtime_c__String__assign(
            &g_lidar_message.layout.dim.data[1].label, "byte_offset")) {
        return false;
    }
    // Metadata convention: chunk_seq starts at zero and advances per published chunk;
    // byte_offset counts raw UART bytes since boot. Both uint32 values wrap modulo 2^32.
    // 元数据约定：chunk_seq 从零开始并在每个已发布数据块后递增；
    // byte_offset 统计本次启动以来的 UART 原始字节数。两个 uint32 值均按 2^32 回绕。
    g_lidar_message.layout.dim.data[0].stride = 0;
    g_lidar_message.layout.dim.data[1].stride = 0;
    g_motor_message.data.size = 0;
    g_servo_message.state.size = 0;
    g_buzzer_message.data.size = 0;
    g_get_servo_request.cmd.size = 0;
    g_get_servo_response.state.size = 0;
    g_low_voltage_request.read.size = 0;
    g_low_voltage_request.read.data[0] = '\0';

    for (size_t i = 0; i < MAX_SERVO_GROUPS; ++i) {
        if (!initialize_pwm_state_storage(
                &g_servo_message.state.data[i], MAX_SERVO_IDS_PER_GROUP) ||
            !initialize_pwm_state_storage(&g_get_servo_response.state.data[i], 1)) {
            return false;
        }
    }

    g_imu_message.orientation_covariance[0] = -1.0;
    g_status_response.message.size = 0;
    if (g_status_response.message.data != nullptr) {
        g_status_response.message.data[0] = '\0';
    }
    g_calibration_response.message.size = 0;
    if (g_calibration_response.message.data != nullptr) {
        g_calibration_response.message.data[0] = '\0';
    }
    return true;
}

static void finalize_messages()
{
    ros_robot_controller_msgs__srv__GetPWMServoState_Response__fini(&g_get_servo_response);
    ros_robot_controller_msgs__srv__GetPWMServoState_Request__fini(&g_get_servo_request);
    ros_robot_controller_msgs__srv__LowVoltageAlarm_Response__fini(&g_low_voltage_response);
    ros_robot_controller_msgs__srv__LowVoltageAlarm_Request__fini(&g_low_voltage_request);
    std_srvs__srv__Trigger_Response__fini(&g_status_response);
    ros_robot_controller_msgs__srv__CameraConfig_Response__fini(&g_camera_config_response);
    ros_robot_controller_msgs__srv__CameraConfig_Request__fini(&g_camera_config_request);
    ros_robot_controller_msgs__srv__MotorCalibrate_Response__fini(&g_calibration_response);
    ros_robot_controller_msgs__srv__MotorCalibrate_Request__fini(&g_calibration_request);
    std_srvs__srv__Trigger_Request__fini(&g_status_request);
    ros_robot_controller_msgs__msg__BuzzerState__fini(&g_buzzer_message);
    ros_robot_controller_msgs__msg__SetPWMServoState__fini(&g_servo_message);
    ros_robot_controller_msgs__msg__MotorsState__fini(&g_motor_message);
    std_msgs__msg__UInt8MultiArray__fini(&g_lidar_message);
    std_msgs__msg__Int32__fini(&g_line_message);
    sensor_msgs__msg__Imu__fini(&g_imu_message);
    std_msgs__msg__UInt16__fini(&g_battery_message);
    g_messages_ready = false;
}

static void stop_motor_command()
{
    const int16_t zero_targets[MOTOR_COUNT] = {0, 0, 0, 0};
    if (!robot_hardware_write_motor_targets(zero_targets)) {
        ESP_LOGW(TAG, "Failed to write motor stop targets");
    }
}

static void motor_callback(const void *message)
{
    const auto *command =
        static_cast<const ros_robot_controller_msgs__msg__MotorsState *>(message);
    int16_t targets[MOTOR_COUNT] = {0, 0, 0, 0};
    bool seen[MOTOR_COUNT] = {false, false, false, false};
    bool valid = command != nullptr && command->data.size <= MOTOR_COUNT;

    for (size_t i = 0; valid && i < command->data.size; ++i) {
        const uint8_t id = command->data.data[i].id;
        const float speed = command->data.data[i].speed;
        if (id < 1 || id > MOTOR_COUNT || seen[id - 1] || !isfinite(speed)) {
            valid = false;
            break;
        }
        seen[id - 1] = true;
        const float rpm_x10 = MOTOR_DIRECTION[id - 1] * speed * 600.0f /
                              (3.14159265358979323846f * WHEEL_DIAMETER_M);
        if (rpm_x10 < -32768.0f || rpm_x10 > 32767.0f) {
            valid = false;
            break;
        }
        targets[id - 1] = static_cast<int16_t>(lroundf(rpm_x10));
    }

    if (!valid || !robot_hardware_write_motor_targets(targets)) {
        ESP_LOGW(TAG, "Rejected /motor_cmd or AT32 write failed; stopping motors");
        stop_motor_command();
        return;
    }
    // The last accepted command stays in effect until another command arrives or
    // an explicit stop / safe-shutdown path clears the outputs.
    // 最后一条被接受的指令持续生效，直到下一条指令到达或被显式停止/安全关断清除。
}

static bool validate_servo_command(
    const ros_robot_controller_msgs__msg__SetPWMServoState *command,
    uint16_t *duration_ms)
{
    if (command == nullptr || duration_ms == nullptr || !isfinite(command->duration) ||
        command->duration < 0.0f || command->duration > 65.535f ||
        command->state.size > MAX_SERVO_GROUPS) {
        return false;
    }
    *duration_ms = static_cast<uint16_t>(lroundf(command->duration * 1000.0f));

    for (size_t group_index = 0; group_index < command->state.size; ++group_index) {
        const auto &state = command->state.data[group_index];
        // The position and offset arrays are optional per group: an empty array
        // leaves that parameter untouched, while a non-empty one must match the
        // id count. A group with both arrays empty changes nothing.
        // position 与 offset 数组按组各自可选：空数组表示本组不改动该项，非空时必须与
        // id 数量一致；两个数组都为空的分组不产生任何动作。
        if (state.id.size == 0 || state.id.size > MAX_SERVO_IDS_PER_GROUP ||
            (state.position.size != 0 && state.position.size != state.id.size) ||
            (state.offset.size != 0 && state.offset.size != state.id.size)) {
            return false;
        }
        for (size_t i = 0; i < state.id.size; ++i) {
            const uint8_t id = state.id.data[i];
            const uint16_t position = state.position.size != 0 ? state.position.data[i] : 0;
            if (id < 1 || id > 4 ||
                (position != 0 && (position < 500 || position > 2500)) ||
                (state.offset.size != 0 &&
                 (state.offset.data[i] < -1000 || state.offset.data[i] > 1000))) {
                return false;
            }
        }
    }
    return true;
}

static void servo_callback(const void *message)
{
    const auto *command =
        static_cast<const ros_robot_controller_msgs__msg__SetPWMServoState *>(message);
    uint16_t duration_ms = 0;
    if (!validate_servo_command(command, &duration_ms)) {
        ESP_LOGW(TAG, "Rejected invalid PWM servo command");
        return;
    }

    for (size_t group_index = 0; group_index < command->state.size; ++group_index) {
        const auto &state = command->state.data[group_index];
        for (size_t i = 0; i < state.id.size; ++i) {
            const uint8_t id = state.id.data[i];
            if (state.offset.size != 0 &&
                !robot_hardware_set_servo_offset(id, state.offset.data[i])) {
                ESP_LOGW(TAG, "PWM servo offset write failed for id %u", id);
                return;
            }
            // An absent position array skips the pulse write so offset-only
            // commands still take effect.
            // position 数组缺省时跳过脉宽写入，使只带偏差的指令仍然生效。
            if (state.position.size != 0 &&
                !robot_hardware_set_servo_pulse(id, state.position.data[i], duration_ms)) {
                ESP_LOGW(TAG, "PWM servo pulse write failed for id %u", id);
                return;
            }
        }
    }
}

static void cancel_buzzer()
{
    g_buzzer_active = false;
    g_buzzer_step_count = 0;
    robot_hardware_set_buzzer(0, 0);
}

static void buzzer_callback(const void *message)
{
    const auto *command =
        static_cast<const ros_robot_controller_msgs__msg__BuzzerState *>(message);
    if (command == nullptr || !command->enable) {
        cancel_buzzer();
        return;
    }
    if (command->data.size == 0 || command->data.size > MAX_BUZZER_STEPS) {
        ESP_LOGW(TAG, "Rejected empty or oversized buzzer command");
        cancel_buzzer();
        return;
    }

    for (size_t i = 0; i < command->data.size; ++i) {
        const auto &source = command->data.data[i];
        if (source.freq == 0 || source.repeat == 0 || !isfinite(source.on_time) ||
            !isfinite(source.off_time) || source.on_time <= 0.0f ||
            source.off_time < 0.0f || source.on_time > 3600.0f ||
            source.off_time > 3600.0f) {
            ESP_LOGW(TAG, "Rejected invalid buzzer timing");
            cancel_buzzer();
            return;
        }
        g_buzzer_steps[i] = {
            source.freq,
            static_cast<int64_t>(source.on_time * 1000000.0f),
            static_cast<int64_t>(source.off_time * 1000000.0f),
            source.repeat,
        };
    }

    g_buzzer_step_count = command->data.size;
    g_buzzer_step_index = 0;
    g_buzzer_repeats_left = g_buzzer_steps[0].repeat;
    g_buzzer_phase_on = true;
    g_buzzer_active = robot_hardware_set_buzzer(g_buzzer_steps[0].frequency_hz, 50);
    g_buzzer_deadline_us = esp_timer_get_time() + g_buzzer_steps[0].on_time_us;
    if (!g_buzzer_active) {
        ESP_LOGW(TAG, "Failed to start buzzer sequence");
    }
}

static void status_service_callback(const void *, void *response)
{
    auto *status = static_cast<std_srvs__srv__Trigger_Response *>(response);
    status->success = robot_hardware_is_ready();
    status->message.size = 0;
    if (status->message.data != nullptr) {
        status->message.data[0] = '\0';
    }
}

static void calibration_service_callback(const void *request, void *response)
{
    const auto *command =
        static_cast<const ros_robot_controller_msgs__srv__MotorCalibrate_Request *>(request);
    auto *result =
        static_cast<ros_robot_controller_msgs__srv__MotorCalibrate_Response *>(response);
    result->success = false;
    result->message.size = 0;
    if (result->message.data != nullptr) {
        result->message.data[0] = '\0';
    }

    const uint8_t mask = (command != nullptr) ? command->mask : 0;
    bool accepted = false;
    const char *text = "invalid motor mask";
    bool start_new_run = false;

    if (mask == 0) {
        // mask = 0 reports the current state and the last products without starting.
        // mask = 0 只回报当前状态与上次校准产物，不启动校准。
        const CalibrationSession session = advance_calibration();
        accepted = true;
        text = (session == CALIBRATION_SESSION_RUNNING)    ? "motor calibration running"
               : (session == CALIBRATION_SESSION_FINISHED) ? "motor calibration finished"
                                                          : "motor calibration idle";
    } else if (mask > 0x0F && mask != 0xFF) {
        ESP_LOGW(TAG, "Motor calibration rejected: mask=0x%02X", mask);
    } else if (g_calibration_session == CALIBRATION_SESSION_RUNNING) {
        // A run is already in flight, so report it instead of starting a second one.
        // 已有校准在跑：回报其状态，而不是再启动一次。
        const CalibrationSession session = advance_calibration();
        accepted = true;
        text = (session == CALIBRATION_SESSION_RUNNING) ? "motor calibration running"
                                                        : "motor calibration finished";
    } else if (!robot_hardware_is_ready()) {
        text = "actuators are locked";
        ESP_LOGW(TAG, "Motor calibration refused: the AT32 link is not ready");
    } else {
        start_new_run = true;
    }

    if (start_new_run) {
        // Settle any pending stop target first, otherwise the safety task could write a
        // zero motor target while the controller is measuring its own dead zones.
        // 先结算待处理的停机目标，避免安全任务在校准测量死区期间写入零目标。
        const int16_t stopped[MOTOR_COUNT] = {0, 0, 0, 0};
        robot_hardware_write_motor_targets(stopped);
        if (!robot_hardware_start_motor_calibration(mask)) {
            text = "motor calibration command rejected";
            ESP_LOGW(TAG, "Motor calibration could not be queued for mask 0x%02X", mask);
        } else {
            g_calibration_session = CALIBRATION_SESSION_RUNNING;
            g_calibration_mask = mask;
            g_calibration_started_us = esp_timer_get_time();
            g_calibration_seen_busy = false;
            g_last_calibration_poll_us = 0;
            ESP_LOGI(TAG, "Motor calibration started, mask=0x%02X", mask);

            const uint32_t channels =
                static_cast<uint32_t>(__builtin_popcount(mask == 0xFF ? 0x0F : mask));
            uint32_t wait_ms = channels * MOTOR_CALIBRATION_WAIT_PER_CHANNEL_MS;
            if (wait_ms > MOTOR_CALIBRATION_WAIT_MAX_MS) {
                wait_ms = MOTOR_CALIBRATION_WAIT_MAX_MS;
            }
            const TickType_t start_tick = xTaskGetTickCount();
            CalibrationSession session = CALIBRATION_SESSION_RUNNING;
            while ((xTaskGetTickCount() - start_tick) < pdMS_TO_TICKS(wait_ms)) {
                session = advance_calibration();
                if (session != CALIBRATION_SESSION_RUNNING) {
                    break;
                }
                vTaskDelay(pdMS_TO_TICKS(50));
            }
            accepted = true;
            if (session == CALIBRATION_SESSION_RUNNING) {
                text = "motor calibration running";
                ESP_LOGI(TAG, "Motor calibration still running after %u ms; poll with mask 0",
                         (unsigned)wait_ms);
            } else {
                text = "motor calibration finished";
            }
        }
    }

    result->state = static_cast<uint8_t>(g_calibration_session);
    for (size_t i = 0; i < MOTOR_COUNT; ++i) {
        result->min_start[i] = g_calibration_min_start[i];
        result->min_run[i] = g_calibration_min_run[i];
        result->ff_x10[i] = g_calibration_ff_x10[i];
    }
    result->success = accepted;
    rosidl_runtime_c__String__assign(&result->message, text);
}

static void poll_motor_calibration(int64_t now_us)
{
    if (g_calibration_session != CALIBRATION_SESSION_RUNNING ||
        now_us - g_last_calibration_poll_us < MOTOR_CALIBRATION_POLL_INTERVAL_US) {
        return;
    }
    g_last_calibration_poll_us = now_us;
    if (g_calibration_started_us != 0 &&
        now_us - g_calibration_started_us >= MOTOR_CALIBRATION_TRACK_TIMEOUT_US) {
        ESP_LOGW(TAG, "Motor calibration (mask 0x%02X) reported nothing within %d s",
                 g_calibration_mask, (int)(MOTOR_CALIBRATION_TRACK_TIMEOUT_US / 1000000));
        conclude_calibration();
        return;
    }
    (void)advance_calibration();
}

static void camera_config_service_callback(const void *request, void *response)
{
    const auto *command =
        static_cast<const ros_robot_controller_msgs__srv__CameraConfig_Request *>(request);
    auto *result =
        static_cast<ros_robot_controller_msgs__srv__CameraConfig_Response *>(response);
    result->success = false;
    result->message.size = 0;
    if (result->message.data != nullptr) {
        result->message.data[0] = '\0';
    }

    const uint16_t quality = (command != nullptr) ? command->quality : 0;
    const char *ros_ip = nullptr;
    uint16_t ros_port = 0;
    int32_t ros_id = -1;
    if (command != nullptr) {
        if (command->ros_ip.data != nullptr && command->ros_ip.size > 0) {
            ros_ip = command->ros_ip.data;
        }
        ros_port = command->ros_port;
        ros_id = command->ros_id;
    }

    // Everything is validated before the first I2C write, so a rejected request
    // never leaves the camera half configured.
    // 所有校验都在第一次 I2C 写之前完成，被拒绝的请求不会让摄像头处于半配置状态。
    if (quality > 100) {
        rosidl_runtime_c__String__assign(&result->message, "invalid_params");
        ESP_LOGW(TAG, "Camera settings rejected: quality=%u", (unsigned)quality);
        return;
    }
    const bool wants_quality = quality >= 1;
    const bool wants_ros = (ros_ip != nullptr) || (ros_port != 0) || (ros_id >= 0);
    if (!wants_quality && !wants_ros) {
        rosidl_runtime_c__String__assign(&result->message, "invalid_params");
        return;
    }

    if (wants_quality && !robot_hardware_camera_set_quality(quality)) {
        rosidl_runtime_c__String__assign(&result->message, "camera_unavailable");
        return;
    }
    if (wants_ros && !robot_hardware_camera_set_ros_params(ros_ip, ros_port, ros_id)) {
        rosidl_runtime_c__String__assign(&result->message, "camera_unavailable");
        return;
    }

    result->success = true;
    rosidl_runtime_c__String__assign(&result->message, "ok");
    ESP_LOGI(TAG, "Camera settings forwarded: quality=%u ros_ip=%s ros_port=%u ros_id=%ld",
             (unsigned)quality, (ros_ip != nullptr) ? ros_ip : "(unchanged)",
             (unsigned)ros_port, (long)ros_id);
}

static bool request_is_read(const rosidl_runtime_c__String &value)
{
    return value.size == 4 && value.data != nullptr &&
           memcmp(value.data, "NULL", 4) == 0;
}

static void low_voltage_service_callback(const void *request, void *response)
{
    const auto *command =
        static_cast<const ros_robot_controller_msgs__srv__LowVoltageAlarm_Request *>(request);
    auto *state =
        static_cast<ros_robot_controller_msgs__srv__LowVoltageAlarm_Response *>(response);

    bool operation_ok = true;
    if (!request_is_read(command->read)) {
        if (command->set > 0) {
            operation_ok = robot_hardware_set_low_voltage_threshold(command->set);
        } else {
            operation_ok = robot_hardware_set_low_voltage_enabled(command->enable);
        }
    }

    bool enabled = false;
    uint16_t threshold_mv = 0;
    const bool read_ok = robot_hardware_read_low_voltage_enabled(&enabled) &&
                         robot_hardware_read_low_voltage_threshold(&threshold_mv);
    state->enable = enabled;
    state->set = threshold_mv;
    if (!operation_ok || !read_ok) {
        ESP_LOGW(TAG, "Low-voltage service operation failed");
    }
}

static void get_servo_service_callback(const void *request, void *response)
{
    const auto *command =
        static_cast<const ros_robot_controller_msgs__srv__GetPWMServoState_Request *>(request);
    auto *result =
        static_cast<ros_robot_controller_msgs__srv__GetPWMServoState_Response *>(response);
    result->success = false;
    result->state.size = 0;

    if (command == nullptr || command->cmd.size > MAX_SERVO_GROUPS) {
        return;
    }

    for (size_t i = 0; i < command->cmd.size; ++i) {
        const auto &query = command->cmd.data[i];
        if (query.id < 1 || query.id > 4) {
            return;
        }
        auto &state = result->state.data[i];
        state.id.data[0] = query.id;
        state.id.size = 1;
        state.position.size = 0;
        state.offset.size = 0;

        if (query.get_position != 0) {
            uint16_t position = 0;
            if (!robot_hardware_read_servo_pulse(query.id, &position)) {
                return;
            }
            state.position.data[0] = position;
            state.position.size = 1;
        }
        if (query.get_offset != 0) {
            int16_t offset = 0;
            if (!robot_hardware_read_servo_offset(query.id, &offset)) {
                return;
            }
            state.offset.data[0] = offset;
            state.offset.size = 1;
        }
    }

    result->state.size = command->cmd.size;
    result->success = true;
}

static void set_imu_timestamp()
{
    int64_t now_ns = rmw_uros_epoch_nanos();
    if (now_ns <= 0) {
        now_ns = esp_timer_get_time() * 1000;
    }
    g_imu_message.header.stamp.sec = static_cast<int32_t>(now_ns / 1000000000LL);
    g_imu_message.header.stamp.nanosec = static_cast<uint32_t>(now_ns % 1000000000LL);
}

static void poll_buzzer(int64_t now_us)
{
    if (!g_buzzer_active || now_us < g_buzzer_deadline_us) {
        return;
    }
    BuzzerStep &step = g_buzzer_steps[g_buzzer_step_index];
    if (g_buzzer_phase_on) {
        robot_hardware_set_buzzer(0, 0);
        g_buzzer_phase_on = false;
        g_buzzer_deadline_us = now_us + step.off_time_us;
        return;
    }

    if (g_buzzer_repeats_left > 1) {
        --g_buzzer_repeats_left;
    } else {
        ++g_buzzer_step_index;
        if (g_buzzer_step_index >= g_buzzer_step_count) {
            cancel_buzzer();
            return;
        }
        g_buzzer_repeats_left = g_buzzer_steps[g_buzzer_step_index].repeat;
    }

    BuzzerStep &next_step = g_buzzer_steps[g_buzzer_step_index];
    if (!robot_hardware_set_buzzer(next_step.frequency_hz, 50)) {
        cancel_buzzer();
        return;
    }
    g_buzzer_phase_on = true;
    g_buzzer_deadline_us = now_us + next_step.on_time_us;
}

}  // namespace

bool robot_ros_bridge_init(rcl_node_t *node, rclc_support_t *support,
                           rcl_allocator_t *allocator)
{
    if (node == nullptr || support == nullptr || allocator == nullptr) {
        return false;
    }

    g_battery_publisher = rcl_get_zero_initialized_publisher();
    g_imu_publisher = rcl_get_zero_initialized_publisher();
    g_line_publisher = rcl_get_zero_initialized_publisher();
    g_lidar_publisher = rcl_get_zero_initialized_publisher();
    g_motor_subscription = rcl_get_zero_initialized_subscription();
    g_servo_subscription = rcl_get_zero_initialized_subscription();
    g_buzzer_subscription = rcl_get_zero_initialized_subscription();
    g_status_service = rcl_get_zero_initialized_service();
    g_low_voltage_service = rcl_get_zero_initialized_service();
    g_get_servo_service = rcl_get_zero_initialized_service();
    g_calibration_service = rcl_get_zero_initialized_service();
    g_camera_config_service = rcl_get_zero_initialized_service();
    g_executor = rclc_executor_get_zero_initialized_executor();
    g_publishers_initialized = 0;
    g_subscriptions_initialized = 0;
    g_services_initialized = 0;
    g_executor_initialized = false;
    g_executor_ready = false;
    g_messages_ready = false;

    if (!initialize_messages()) {
        ESP_LOGE(TAG, "ROS message storage initialization failed");
        finalize_messages();
        return false;
    }
    g_messages_ready = true;

    rcl_ret_t rc = rclc_publisher_init_default(
        &g_battery_publisher, node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt16), "/battery");
    if (rc == RCL_RET_OK) {
        ++g_publishers_initialized;
        rc = rclc_publisher_init_best_effort(
            &g_imu_publisher, node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "/imu_raw");
    }
    if (rc == RCL_RET_OK) {
        ++g_publishers_initialized;
        rc = rclc_publisher_init_best_effort(
            &g_line_publisher, node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), "/line_sensors");
    }
    if (rc == RCL_RET_OK) {
        ++g_publishers_initialized;
        // Raw lidar UART bytes for the host-side parser, per the interface spec.
        // 雷达 UART 原始字节，供上位机解析节点使用。
        rc = rclc_publisher_init_best_effort(
            &g_lidar_publisher, node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt8MultiArray), "/esp32_scan");
    }
    if (rc == RCL_RET_OK) {
        ++g_publishers_initialized;
    } else {
        ESP_LOGE(TAG, "Publisher initialization failed: %d", static_cast<int>(rc));
        robot_ros_bridge_fini(node);
        return false;
    }

    rc = rclc_subscription_init_default(
        &g_motor_subscription, node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(ros_robot_controller_msgs, msg, MotorsState),
        "/motor_cmd");
    if (rc == RCL_RET_OK) {
        ++g_subscriptions_initialized;
        rc = rclc_subscription_init_default(
            &g_servo_subscription, node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(ros_robot_controller_msgs, msg, SetPWMServoState),
            "/ros_robot_controller/pwm_servo/set_state");
    }
    if (rc == RCL_RET_OK) {
        ++g_subscriptions_initialized;
        rc = rclc_subscription_init_default(
            &g_buzzer_subscription, node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(ros_robot_controller_msgs, msg, BuzzerState),
            "/ros_robot_controller/set_buzzer");
    }
    if (rc == RCL_RET_OK) {
        ++g_subscriptions_initialized;
    } else {
        ESP_LOGE(TAG, "Subscription initialization failed: %d", static_cast<int>(rc));
        robot_ros_bridge_fini(node);
        return false;
    }

    rc = rclc_service_init_default(
        &g_status_service, node,
        ROSIDL_GET_SRV_TYPE_SUPPORT(std_srvs, srv, Trigger), "/esp32/status");
    if (rc == RCL_RET_OK) {
        ++g_services_initialized;
        rc = rclc_service_init_default(
            &g_low_voltage_service, node,
            ROSIDL_GET_SRV_TYPE_SUPPORT(ros_robot_controller_msgs, srv, LowVoltageAlarm),
            "/esp32/low_voltage_alarm");
    }
    if (rc == RCL_RET_OK) {
        ++g_services_initialized;
        rc = rclc_service_init_default(
            &g_get_servo_service, node,
            ROSIDL_GET_SRV_TYPE_SUPPORT(ros_robot_controller_msgs, srv, GetPWMServoState),
            "/ros_robot_controller/pwm_servo/get_state");
    }
    // The calibration service needs one slot more than the three that shipped before
    // it, so it is registered last and tolerated: a library still capped at three
    // services keeps every other interface alive instead of tearing the node down.
    // 校准服务需要比原先三个服务多一个槽位，因此最后注册并允许失败：
    // 若库的服务上限仍为 3，其余接口保持可用，而不是整节点被拆除。
    bool calibration_service_ready = false;
    if (rc == RCL_RET_OK) {
        if (rclc_service_init_default(
                &g_calibration_service, node,
                ROSIDL_GET_SRV_TYPE_SUPPORT(ros_robot_controller_msgs, srv, MotorCalibrate),
                "/esp32/calibration") == RCL_RET_OK) {
            ++g_services_initialized;
            calibration_service_ready = true;
        } else {
            ESP_LOGW(TAG,
                     "Calibration service unavailable; raise RMW_UXRCE_MAX_SERVICES and rebuild");
        }
    }
    // The camera service needs one slot more as well, so it is tolerated the same way.
    // 摄像头服务同样需要再多一个槽位，因此同样允许注册失败。
    bool camera_config_ready = false;
    if (rc == RCL_RET_OK) {
        if (rclc_service_init_default(
                &g_camera_config_service, node,
                ROSIDL_GET_SRV_TYPE_SUPPORT(ros_robot_controller_msgs, srv, CameraConfig),
                "/esp32/camera_config") == RCL_RET_OK) {
            ++g_services_initialized;
            camera_config_ready = true;
        } else {
            ESP_LOGW(TAG,
                     "Camera service unavailable; raise RMW_UXRCE_MAX_SERVICES and rebuild");
        }
    }
    if (rc != RCL_RET_OK) {
        ESP_LOGE(TAG, "Service initialization failed: %d", static_cast<int>(rc));
        robot_ros_bridge_fini(node);
        return false;
    }

    const size_t executor_handles =
        6 + (calibration_service_ready ? 1 : 0) + (camera_config_ready ? 1 : 0);
    rc = rclc_executor_init(&g_executor, &support->context, executor_handles, allocator);
    if (rc == RCL_RET_OK) {
        g_executor_initialized = true;
        rc = rclc_executor_set_timeout(&g_executor, RCL_MS_TO_NS(10));
    }
    rc = rc == RCL_RET_OK ? rclc_executor_add_subscription(
        &g_executor, &g_motor_subscription, &g_motor_message,
        motor_callback, ON_NEW_DATA) : rc;
    rc = rc == RCL_RET_OK ? rclc_executor_add_subscription(
        &g_executor, &g_servo_subscription, &g_servo_message,
        servo_callback, ON_NEW_DATA) : rc;
    rc = rc == RCL_RET_OK ? rclc_executor_add_subscription(
        &g_executor, &g_buzzer_subscription, &g_buzzer_message,
        buzzer_callback, ON_NEW_DATA) : rc;
    rc = rc == RCL_RET_OK ? rclc_executor_add_service(
        &g_executor, &g_status_service, &g_status_request, &g_status_response,
        status_service_callback) : rc;
    rc = rc == RCL_RET_OK ? rclc_executor_add_service(
        &g_executor, &g_low_voltage_service,
        &g_low_voltage_request, &g_low_voltage_response,
        low_voltage_service_callback) : rc;
    rc = rc == RCL_RET_OK ? rclc_executor_add_service(
        &g_executor, &g_get_servo_service,
        &g_get_servo_request, &g_get_servo_response,
        get_servo_service_callback) : rc;
    if (calibration_service_ready) {
        rc = rc == RCL_RET_OK ? rclc_executor_add_service(
            &g_executor, &g_calibration_service,
            &g_calibration_request, &g_calibration_response,
            calibration_service_callback) : rc;
    }
    if (camera_config_ready) {
        rc = rc == RCL_RET_OK ? rclc_executor_add_service(
            &g_executor, &g_camera_config_service,
            &g_camera_config_request, &g_camera_config_response,
            camera_config_service_callback) : rc;
    }
    if (rc != RCL_RET_OK) {
        ESP_LOGE(TAG, "Executor initialization failed: %d", static_cast<int>(rc));
        robot_ros_bridge_fini(node);
        return false;
    }
    g_executor_ready = true;

    if (rmw_uros_sync_session(1000) != RMW_RET_OK) {
        ESP_LOGW(TAG, "Agent time synchronization failed; IMU stamps use local monotonic time");
    }
    g_last_battery_publish_us = 0;
    g_last_imu_publish_us = 0;
    g_last_line_publish_us = 0;
    cancel_buzzer();
    return true;
}

rcl_ret_t robot_ros_bridge_spin_some(int64_t timeout_ns)
{
    if (!g_executor_ready) {
        return RCL_RET_ERROR;
    }
    return rclc_executor_spin_some(&g_executor, timeout_ns);
}

void robot_ros_bridge_poll()
{
    if (!g_executor_ready) {
        return;
    }
    const int64_t now_us = esp_timer_get_time();

    poll_motor_calibration(now_us);
    poll_buzzer(now_us);

    if (now_us - g_last_battery_publish_us >= BATTERY_INTERVAL_US) {
        uint16_t battery_mv = 0;
        if (robot_hardware_read_battery_mv(&battery_mv)) {
            g_battery_message.data = battery_mv;
            rcl_publish(&g_battery_publisher, &g_battery_message, nullptr);
        }
        g_last_battery_publish_us = now_us;
    }

    if (now_us - g_last_imu_publish_us >= IMU_INTERVAL_US) {
        RobotImuSample sample = {};
        if (robot_hardware_read_imu(&sample)) {
            set_imu_timestamp();
            g_imu_message.linear_acceleration.x = sample.acceleration_mps2[0];
            g_imu_message.linear_acceleration.y = sample.acceleration_mps2[1];
            g_imu_message.linear_acceleration.z = sample.acceleration_mps2[2];
            g_imu_message.angular_velocity.x = sample.angular_velocity_rps[0];
            g_imu_message.angular_velocity.y = sample.angular_velocity_rps[1];
            g_imu_message.angular_velocity.z = sample.angular_velocity_rps[2];
            rcl_publish(&g_imu_publisher, &g_imu_message, nullptr);
        }
        g_last_imu_publish_us = now_us;
    }

    if (now_us - g_last_line_publish_us >= LINE_INTERVAL_US) {
        uint8_t line_bits = 0;
        if (robot_hardware_read_line_sensor(&line_bits)) {
            g_line_message.data = line_bits;
            rcl_publish(&g_line_publisher, &g_line_message, nullptr);
        }
        g_last_line_publish_us = now_us;
    }

    const int lidar_bytes = robot_hardware_read_lidar(
        g_lidar_message.data.data, g_lidar_message.data.capacity);
    if (lidar_bytes > 0) {
        g_lidar_message.data.size = static_cast<size_t>(lidar_bytes);
        g_lidar_message.layout.dim.data[0].size = g_lidar_chunk_sequence;
        g_lidar_message.layout.dim.data[1].size = g_lidar_byte_offset;
        rcl_publish(&g_lidar_publisher, &g_lidar_message, nullptr);
        g_lidar_chunk_sequence += 1;
        g_lidar_byte_offset += static_cast<uint32_t>(lidar_bytes);
        g_lidar_message.data.size = 0;
    }
}

void robot_ros_bridge_make_safe()
{
    // Revoke hardware permission first; the safety task owns all shutdown retries.
    // 先撤销硬件许可；后续全部停机重试由安全任务负责。
    robot_hardware_disable_outputs();
    g_buzzer_active = false;
    g_buzzer_step_count = 0;
    g_calibration_session = CALIBRATION_SESSION_IDLE;
    g_calibration_mask = 0;
    g_calibration_started_us = 0;
}

void robot_ros_bridge_fini(rcl_node_t *node)
{
    robot_ros_bridge_make_safe();
    g_executor_ready = false;
    if (g_executor_initialized) {
        rclc_executor_fini(&g_executor);
        g_executor_initialized = false;
    }
    if (node != nullptr) {
        if (g_services_initialized >= 5) {
            rcl_service_fini(&g_camera_config_service, node);
        }
        if (g_services_initialized >= 4) {
            rcl_service_fini(&g_calibration_service, node);
        }
        if (g_services_initialized >= 3) {
            rcl_service_fini(&g_get_servo_service, node);
        }
        if (g_services_initialized >= 2) {
            rcl_service_fini(&g_low_voltage_service, node);
        }
        if (g_services_initialized >= 1) {
            rcl_service_fini(&g_status_service, node);
        }
        g_services_initialized = 0;

        if (g_subscriptions_initialized >= 3) {
            rcl_subscription_fini(&g_buzzer_subscription, node);
        }
        if (g_subscriptions_initialized >= 2) {
            rcl_subscription_fini(&g_servo_subscription, node);
        }
        if (g_subscriptions_initialized >= 1) {
            rcl_subscription_fini(&g_motor_subscription, node);
        }
        g_subscriptions_initialized = 0;

        if (g_publishers_initialized >= 4) {
            rcl_publisher_fini(&g_lidar_publisher, node);
        }
        if (g_publishers_initialized >= 3) {
            rcl_publisher_fini(&g_line_publisher, node);
        }
        if (g_publishers_initialized >= 2) {
            rcl_publisher_fini(&g_imu_publisher, node);
        }
        if (g_publishers_initialized >= 1) {
            rcl_publisher_fini(&g_battery_publisher, node);
        }
        g_publishers_initialized = 0;
    }
    if (g_messages_ready) {
        finalize_messages();
    }
}
