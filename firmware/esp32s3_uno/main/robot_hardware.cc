/**
 * @file robot_hardware.cc
 * @brief Implement the physical I2C and UART links used by the ROS bridge.
 *
 * 实现 ROS 桥接所需的真实 I2C 与 UART 硬件链路。
 */
#include "robot_hardware.h"

#include <algorithm>
#include <atomic>
#include <stdio.h>
#include <cJSON.h>
#include <math.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

namespace {

static const char *TAG = "robot_hardware";

static constexpr i2c_port_t AT32_I2C_PORT = I2C_NUM_0;
static constexpr gpio_num_t AT32_I2C_SDA = GPIO_NUM_8;
static constexpr gpio_num_t AT32_I2C_SCL = GPIO_NUM_9;
static constexpr uint8_t AT32_I2C_ADDRESS = 0x24;

static constexpr i2c_port_t SENSOR_I2C_PORT = I2C_NUM_1;
static constexpr gpio_num_t SENSOR_I2C_SDA = GPIO_NUM_47;
static constexpr gpio_num_t SENSOR_I2C_SCL = GPIO_NUM_41;
static constexpr uint8_t QMI8658_I2C_ADDRESS = 0x6A;
static constexpr uint8_t LINE_SENSOR_I2C_ADDRESS = 0x78;
// 视觉模块是挂在传感器 I2C 总线上的纯从机，命令为无寄存器地址的 ASCII 字符串。
// / The vision module is a pure slave on the sensor I2C bus and takes register-less
// ASCII command strings.
static constexpr uint8_t VISION_I2C_ADDRESS = 0x28;
static constexpr int VISION_PROBE_TIMEOUT_MS = 50;

static constexpr uart_port_t LIDAR_UART = UART_NUM_1;
static constexpr gpio_num_t LIDAR_UART_RX = GPIO_NUM_40;
static constexpr gpio_num_t LIDAR_UART_TX = GPIO_NUM_38;
static constexpr int LIDAR_UART_BAUD = 230400;

static constexpr uint32_t I2C_CLOCK_HZ = 100000;
// Bus transaction timeouts in milliseconds (总线事务超时，单位毫秒).
static constexpr uint32_t AT32_I2C_TIMEOUT_MS = 10;
static constexpr uint32_t SENSOR_I2C_TIMEOUT_MS = 50;
static constexpr TickType_t AT32_I2C_TIMEOUT_TICKS = pdMS_TO_TICKS(10);
// Configuration actions must never block a web or serial reply for long, yet one camera
// exchange already waits 10 ms for the module to parse its command.
// 配置动作不应长时间阻塞网页或串口应答，而一次相机交互本身就要等模块解析 10 ms。
static constexpr TickType_t VISION_LOCK_TIMEOUT_TICKS = pdMS_TO_TICKS(300);
// Transient AT32 bus errors are retried before the safety fault latch is set.
// AT32 偶发总线错误先重试，之后才置位安全故障锁存。
static constexpr int AT32_WRITE_ATTEMPTS = 3;
static constexpr TickType_t AT32_WRITE_RETRY_DELAY_TICKS = pdMS_TO_TICKS(2);
static constexpr TickType_t SAFETY_RETRY_TICKS = pdMS_TO_TICKS(10);
static constexpr TickType_t IMU_RETRY_DELAY_TICKS = pdMS_TO_TICKS(1000);
static constexpr uint8_t IMU_READ_FAILURE_LIMIT = 3;
static constexpr uint16_t IMU_NO_DATA_LIMIT = 25;

static constexpr uint8_t AT32_REG_MOTOR_TARGET = 0x18;
static constexpr uint8_t AT32_REG_SERVO_TIME = 0x80;
static constexpr uint8_t AT32_REG_SERVO_PULSE = 0x88;
static constexpr uint8_t AT32_REG_SERVO_OFFSET = 0x90;
static constexpr uint8_t AT32_REG_LOW_VOLTAGE_CTRL = 0xF8;
static constexpr uint8_t AT32_REG_LOW_VOLTAGE_MV = 0xF9;
static constexpr uint8_t AT32_REG_BATTERY_MV = 0xFB;
static constexpr uint8_t AT32_REG_BUZZER = 0xFD;
static constexpr uint16_t LOW_VOLTAGE_MIN_MV = 3200;
static constexpr uint16_t LOW_VOLTAGE_MAX_MV = 12600;

// Motor auto-calibration registers: the controller only accepts the command right
// after the safety key, and reports progress in a shared status byte.
// 电机自动校准寄存器：控制器仅在写入安全钥匙后接受命令，并在共享状态字节里回报进度。
static constexpr uint8_t AT32_REG_MOTOR_CALIB = 0x3A;
static constexpr uint8_t AT32_REG_DIST_STATUS = 0x3C;
static constexpr uint8_t AT32_REG_SAFETY_KEY = 0xCA;
static constexpr uint8_t AT32_SAFETY_KEY_VALUE = 0xA5;
static constexpr uint8_t AT32_STATUS_CALIBRATION_SUCCESS = 0x20;
static constexpr uint8_t AT32_STATUS_CALIBRATION_FAILED = 0x40;
static constexpr uint8_t AT32_STATUS_CALIBRATION_RUNNING = 0x80;
// Settle time between clearing the previous result and issuing the command.
// 清除上次结果与下发命令之间的等待时间。
static constexpr TickType_t AT32_CALIB_SETTLE_TICKS = pdMS_TO_TICKS(2);
static constexpr TickType_t AT32_CALIB_POLL_TICKS = pdMS_TO_TICKS(50);
// Calibration products are reached through the MOTOR_SEL indirect index.
// 校准产物通过 MOTOR_SEL 间接索引访问。
static constexpr uint8_t AT32_REG_MOTOR_SEL = 0x5D;
static constexpr uint8_t AT32_REG_CAL_MIN_START = 0x7A;
static constexpr uint8_t AT32_REG_CAL_MIN_RUN = 0x7C;
static constexpr uint8_t AT32_REG_CAL_FF_X10 = 0x7E;

static constexpr uint8_t QMI8658_REG_WHO_AM_I = 0x00;
static constexpr uint8_t QMI8658_REG_CTRL1 = 0x02;
static constexpr uint8_t QMI8658_REG_CTRL2 = 0x03;
static constexpr uint8_t QMI8658_REG_CTRL3 = 0x04;
static constexpr uint8_t QMI8658_REG_CTRL5 = 0x06;
static constexpr uint8_t QMI8658_REG_CTRL7 = 0x08;
static constexpr uint8_t QMI8658_REG_CTRL8 = 0x09;
static constexpr uint8_t QMI8658_REG_CTRL9 = 0x0A;
static constexpr uint8_t QMI8658_REG_STATUS0 = 0x2E;
static constexpr uint8_t QMI8658_REG_AX_L = 0x35;
static constexpr uint8_t QMI8658_REG_RESET = 0x60;
static constexpr uint8_t QMI8658_WHO_AM_I = 0x05;

static bool g_at32_i2c_installed = false;
static std::atomic<bool> g_at32_ready{false};
static bool g_sensor_i2c_installed = false;
static bool g_lidar_uart_installed = false;
static bool g_imu_initialized = false;
static TickType_t g_last_imu_attempt_tick = 0;
static uint8_t g_imu_read_failures = 0;
static uint16_t g_imu_no_data_reads = 0;
static SemaphoreHandle_t g_at32_mutex = nullptr;
// The vision module answers through one shared request/reply channel on the sensor bus.
// 视觉模块在传感器总线上只有一条共享的请求/应答通道。
static SemaphoreHandle_t g_vision_mutex = nullptr;
static TaskHandle_t g_safety_task = nullptr;
static std::atomic<bool> g_safety_task_started{false};
static std::atomic<bool> g_shutdown_latched{false};
static std::atomic<bool> g_outputs_requested{false};
static std::atomic<bool> g_outputs_enabled{false};
static std::atomic<bool> g_motor_stop_pending{true};
static std::atomic<bool> g_buzzer_stop_pending{true};
// Tick at which the acknowledged press tone must be silenced; zero means no tone
// is waiting to be stopped. The safety task writes that silence.
// 已确认的按键提示音需要静音的节拍；为 0 表示没有等待关闭的提示音。
// 到期后的静音由安全任务写入。
static std::atomic<TickType_t> g_buzzer_beep_deadline{0};
// True while a non-zero motor target is latched at the AT32 and no stop has been
// written yet; a latched command stays active until a new target or a stop arrives.
// AT32 已锁存非零电机目标且尚未写入停机时为 true；锁存指令会一直生效，直到收到新目标或停机。
static std::atomic<bool> g_motor_command_live{false};

// Cached handles for the current I2C master driver (当前 I2C 主机驱动的句柄缓存).
struct I2cDeviceSlot {
    bool used;
    i2c_port_t port;
    uint8_t address;
    i2c_master_dev_handle_t handle;
};

static constexpr size_t I2C_DEVICE_SLOTS = 4;
static i2c_master_bus_handle_t g_i2c_bus[I2C_NUM_MAX] = {};
static I2cDeviceSlot g_i2c_devices[I2C_DEVICE_SLOTS] = {};

static uint32_t i2c_timeout_ms(i2c_port_t port)
{
    return port == AT32_I2C_PORT ? AT32_I2C_TIMEOUT_MS : SENSOR_I2C_TIMEOUT_MS;
}

static bool configure_i2c(i2c_port_t port, gpio_num_t sda, gpio_num_t scl)
{
    if (port < 0 || port >= I2C_NUM_MAX) {
        return false;
    }
    if (g_i2c_bus[port] != nullptr) {
        return true;
    }

    i2c_master_bus_config_t bus_config = {};
    bus_config.i2c_port = port;
    bus_config.sda_io_num = sda;
    bus_config.scl_io_num = scl;
    bus_config.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_config.glitch_ignore_cnt = 7;
    bus_config.intr_priority = 0;
    bus_config.trans_queue_depth = 0;
    bus_config.flags.enable_internal_pullup = true;

    const esp_err_t result = i2c_new_master_bus(&bus_config, &g_i2c_bus[port]);
    if (result != ESP_OK) {
        g_i2c_bus[port] = nullptr;
        ESP_LOGE(TAG, "I2C%d bus install failed: %s", port, esp_err_to_name(result));
        return false;
    }
    return true;
}

static i2c_master_dev_handle_t i2c_device(i2c_port_t port, uint8_t address)
{
    if (port < 0 || port >= I2C_NUM_MAX || g_i2c_bus[port] == nullptr) {
        return nullptr;
    }
    for (const auto &slot : g_i2c_devices) {
        if (slot.used && slot.port == port && slot.address == address) {
            return slot.handle;
        }
    }

    i2c_device_config_t device_config = {};
    device_config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    device_config.device_address = address;
    device_config.scl_speed_hz = I2C_CLOCK_HZ;

    i2c_master_dev_handle_t handle = nullptr;
    if (i2c_master_bus_add_device(g_i2c_bus[port], &device_config, &handle) != ESP_OK) {
        return nullptr;
    }
    for (auto &slot : g_i2c_devices) {
        if (!slot.used) {
            slot.used = true;
            slot.port = port;
            slot.address = address;
            slot.handle = handle;
            return handle;
        }
    }
    i2c_master_bus_rm_device(handle);
    return nullptr;
}

static bool i2c_write(i2c_port_t port, uint8_t address, uint8_t reg,
                      const uint8_t *data, size_t length)
{
    if (data == nullptr || length == 0 || length > 16) {
        return false;
    }
    i2c_master_dev_handle_t device = i2c_device(port, address);
    if (device == nullptr) {
        return false;
    }
    uint8_t frame[17];
    frame[0] = reg;
    memcpy(&frame[1], data, length);
    return i2c_master_transmit(device, frame, length + 1,
                               i2c_timeout_ms(port)) == ESP_OK;
}

static bool i2c_read(i2c_port_t port, uint8_t address, uint8_t reg,
                     uint8_t *data, size_t length)
{
    if (data == nullptr || length == 0) {
        return false;
    }
    i2c_master_dev_handle_t device = i2c_device(port, address);
    if (device == nullptr) {
        return false;
    }
    return i2c_master_transmit_receive(device, &reg, 1, data, length,
                                       i2c_timeout_ms(port)) == ESP_OK;
}

static bool i2c_read_after_stop(i2c_port_t port, uint8_t address, uint8_t reg,
                                uint8_t *data, size_t length)
{
    if (data == nullptr || length == 0) {
        return false;
    }
    i2c_master_dev_handle_t device = i2c_device(port, address);
    if (device == nullptr) {
        return false;
    }
    // Complete register selection before the separate sensor read transaction.
    // 在独立读取传感器前先完成寄存器选择事务。
    return i2c_master_transmit(device, &reg, 1, i2c_timeout_ms(port)) == ESP_OK &&
           i2c_master_receive(device, data, length, i2c_timeout_ms(port)) == ESP_OK;
}

static bool lock_at32()
{
    return g_at32_mutex != nullptr &&
           xSemaphoreTakeRecursive(g_at32_mutex, AT32_I2C_TIMEOUT_TICKS) == pdTRUE;
}

static void unlock_at32()
{
    xSemaphoreGiveRecursive(g_at32_mutex);
}

/**
 * Take the vision-module channel so one caller owns it until unlocked.
 *
 * 取得视觉模块通道，使一个调用方独占至解锁。
 *
 * The mutex is created once during hardware start-up, and creation is retried here so a
 * configuration action cannot fail merely because that step has not run yet.
 * 该互斥量在硬件启动时创建一次，此处再兜底创建，使配置动作不会因为该步骤尚未执行而失败。
 *
 * @return true when the channel is held (持有时返回 true)
 */
static bool lock_vision()
{
    if (g_vision_mutex == nullptr) {
        g_vision_mutex = xSemaphoreCreateRecursiveMutex();
        if (g_vision_mutex == nullptr) {
            ESP_LOGE(TAG, "Failed to create the vision channel mutex");
            return false;
        }
    }
    return xSemaphoreTakeRecursive(g_vision_mutex, VISION_LOCK_TIMEOUT_TICKS) == pdTRUE;
}

static void unlock_vision()
{
    if (g_vision_mutex != nullptr) {
        xSemaphoreGiveRecursive(g_vision_mutex);
    }
}

static bool i2c_write_raw(i2c_port_t port, uint8_t address, const char *data, size_t length)
{
    if (data == nullptr || length == 0 || length > 100) {
        return false;
    }
    i2c_master_dev_handle_t device = i2c_device(port, address);
    if (device == nullptr) {
        return false;
    }
    // Trace every command handed to the vision module, so a silent slave can be told
    // apart from bytes that never left the bus.
    // 打印真正交给视觉模块的每条命令，便于区分"从机没响应"与"字节根本没发出去"。
    ESP_LOGI(TAG, "I2C%d -> 0x%02X: %.*s", port, address, static_cast<int>(length), data);
    return i2c_master_transmit(device, reinterpret_cast<const uint8_t *>(data), length,
                               i2c_timeout_ms(port)) == ESP_OK;
}

static void mark_at32_fault()
{
    g_at32_ready.store(false);
    // Require a fresh ROS session to explicitly re-enable outputs after a bus fault.
    // 总线故障后必须由新的 ROS 会话显式重新使能输出。
    g_outputs_requested.store(false);
    g_outputs_enabled.store(false);
    g_motor_command_live.store(false);
    g_motor_stop_pending.store(true);
    g_buzzer_stop_pending.store(true);
}

static bool at32_i2c_write(uint8_t reg, const uint8_t *data, size_t length)
{
    if (!g_at32_i2c_installed || !lock_at32()) {
        return false;
    }
    // Retry transient bus errors before latching a fault, otherwise a single
    // glitch locks every actuator until the ROS session is rebuilt.
    // 先重试偶发总线错误再判定故障，否则一次抖动就会锁死执行器直到会话重建。
    bool ok = false;
    for (int attempt = 0; attempt < AT32_WRITE_ATTEMPTS && !ok; ++attempt) {
        ok = i2c_write(AT32_I2C_PORT, AT32_I2C_ADDRESS, reg, data, length);
        if (!ok && attempt + 1 < AT32_WRITE_ATTEMPTS) {
            vTaskDelay(AT32_WRITE_RETRY_DELAY_TICKS);
        }
    }
    if (!ok) {
        mark_at32_fault();
    }
    unlock_at32();
    return ok;
}

static bool at32_i2c_read(uint8_t reg, uint8_t *data, size_t length)
{
    if (!g_at32_i2c_installed || !lock_at32()) {
        return false;
    }
    const bool ok = i2c_read(
        AT32_I2C_PORT, AT32_I2C_ADDRESS, reg, data, length);
    if (!ok) {
        mark_at32_fault();
    }
    unlock_at32();
    return ok;
}

static bool at32_read_u16_raw(uint8_t reg, uint16_t *value)
{
    if (value == nullptr || !g_at32_i2c_installed) {
        return false;
    }
    uint8_t bytes[2];
    if (!at32_i2c_read(reg, bytes, sizeof(bytes))) {
        return false;
    }
    *value = static_cast<uint16_t>(bytes[0] | (static_cast<uint16_t>(bytes[1]) << 8));
    return true;
}

static bool ensure_at32_ready()
{
    if (g_at32_ready) {
        return true;
    }
    uint16_t device_id = 0;
    if (!at32_read_u16_raw(0x00, &device_id) || device_id != 0x4555) {
        return false;
    }
    g_at32_ready = true;
    ESP_LOGI(TAG, "AT32 controller ready on I2C%d address 0x%02X",
             AT32_I2C_PORT, AT32_I2C_ADDRESS);
    return true;
}

static bool at32_write_u16(uint8_t reg, uint16_t value)
{
    const uint8_t bytes[2] = {
        static_cast<uint8_t>(value & 0xFF),
        static_cast<uint8_t>((value >> 8) & 0xFF),
    };
    return ensure_at32_ready() &&
           at32_i2c_write(reg, bytes, sizeof(bytes));
}

static bool at32_read_u16(uint8_t reg, uint16_t *value)
{
    return ensure_at32_ready() && at32_read_u16_raw(reg, value);
}

static bool write_motor_targets_raw(const int16_t rpm_x10[4])
{
    uint8_t bytes[8];
    for (size_t i = 0; i < 4; ++i) {
        const uint16_t raw = static_cast<uint16_t>(rpm_x10[i]);
        bytes[i * 2] = static_cast<uint8_t>(raw & 0xFF);
        bytes[i * 2 + 1] = static_cast<uint8_t>((raw >> 8) & 0xFF);
    }
    return ensure_at32_ready() &&
           at32_i2c_write(AT32_REG_MOTOR_TARGET, bytes, sizeof(bytes));
}

static bool write_buzzer_raw(uint16_t frequency_hz, uint8_t duty_percent)
{
    const uint8_t bytes[3] = {
        static_cast<uint8_t>(frequency_hz & 0xFF),
        static_cast<uint8_t>((frequency_hz >> 8) & 0xFF),
        duty_percent,
    };
    return ensure_at32_ready() &&
           at32_i2c_write(AT32_REG_BUZZER, bytes, sizeof(bytes));
}

static bool output_interlocks_clear()
{
    return g_safety_task_started.load() && g_at32_ready.load() &&
           !g_motor_stop_pending.load() &&
           !g_buzzer_stop_pending.load();
}

static bool output_shutdown_confirmed()
{
    return !g_outputs_requested.load() && !g_outputs_enabled.load() &&
           !g_motor_command_live.load() && output_interlocks_clear();
}

static void process_output_safety()
{
    if (!lock_at32()) {
        return;
    }
    if (g_motor_stop_pending.load()) {
        const int16_t stopped[4] = {0, 0, 0, 0};
        if (write_motor_targets_raw(stopped)) {
            g_motor_command_live.store(false);
            g_motor_stop_pending.store(false);
        }
    }
    if (g_buzzer_stop_pending.load() && write_buzzer_raw(0, 0)) {
        g_buzzer_stop_pending.store(false);
        // A latched stop also ends a tone that was still waiting for its silence.
        // 锁存停机同时结束仍在等待静音的提示音。
        g_buzzer_beep_deadline.store(0);
    }
    // Expire a press-feedback tone here, so its caller never has to sleep and no
    // UART or ROS work waits for the tone.
    // 按键提示音在此到期静音，调用者因此无需休眠，串口与 ROS 工作也不必等待提示音。
    const TickType_t beep_deadline = g_buzzer_beep_deadline.load();
    if (beep_deadline != 0 &&
        static_cast<int32_t>(xTaskGetTickCount() - beep_deadline) >= 0) {
        if (write_buzzer_raw(0, 0)) {
            g_buzzer_beep_deadline.store(0);
        } else {
            // Keep the deadline pending so the next cycle retries the silence.
            // 保留到期时刻，让下一轮继续重试静音。
            g_buzzer_stop_pending.store(true);
        }
    }

    g_outputs_enabled.store(
        g_outputs_requested.load() && output_interlocks_clear());
    unlock_at32();
}

/** Retry latched-output shutdowns independently of ROS and telemetry work. */
/** 独立于 ROS 与遥测任务，持续重试锁存输出的关闭操作。 */
static void safety_task(void *)
{
    while (true) {
        process_output_safety();
        vTaskDelay(SAFETY_RETRY_TICKS);
    }
}

static bool qmi8658_write(uint8_t reg, uint8_t value)
{
    return i2c_write(SENSOR_I2C_PORT, QMI8658_I2C_ADDRESS, reg, &value, 1);
}

static bool initialize_qmi8658()
{
    uint8_t who_am_i = 0;
    if (!i2c_read(SENSOR_I2C_PORT, QMI8658_I2C_ADDRESS,
                  QMI8658_REG_WHO_AM_I, &who_am_i, 1) || who_am_i != QMI8658_WHO_AM_I) {
        ESP_LOGW(TAG, "QMI8658 not detected at 0x%02X", QMI8658_I2C_ADDRESS);
        return false;
    }

    // Run the chip's on-demand gyro calibration while the chassis is stationary.
    // 车体静止时执行芯片按需陀螺仪校准。
    if (!qmi8658_write(QMI8658_REG_RESET, 0xB0)) {
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
    if (!qmi8658_write(QMI8658_REG_CTRL9, 0xA2)) {
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(2200));
    if (!qmi8658_write(QMI8658_REG_CTRL9, 0x00)) {
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(100));

    // Configure little-endian auto-increment output, +/-8 g and +/-1024 dps at 250 Hz.
    // 配置小端自增输出，并以 250 Hz 使用 +/-8 g 与 +/-1024 dps 量程。
    const bool configured =
        qmi8658_write(QMI8658_REG_CTRL1, 0x78) &&
        qmi8658_write(QMI8658_REG_CTRL7, 0x00) &&
        qmi8658_write(QMI8658_REG_CTRL8, 0xC0) &&
        qmi8658_write(QMI8658_REG_CTRL2, 0x25) &&
        qmi8658_write(QMI8658_REG_CTRL5, 0x00) &&
        qmi8658_write(QMI8658_REG_CTRL3, 0x65) &&
        qmi8658_write(QMI8658_REG_CTRL7, 0x03);
    if (!configured) {
        ESP_LOGW(TAG, "QMI8658 configuration failed");
        return false;
    }

    ESP_LOGI(TAG, "QMI8658 ready on I2C%d address 0x%02X",
             SENSOR_I2C_PORT, QMI8658_I2C_ADDRESS);
    return true;
}

static bool configure_lidar_uart()
{
    uart_config_t config = {};
    config.baud_rate = LIDAR_UART_BAUD;
    config.data_bits = UART_DATA_8_BITS;
    config.parity = UART_PARITY_DISABLE;
    config.stop_bits = UART_STOP_BITS_1;
    config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    config.source_clk = UART_SCLK_DEFAULT;

    esp_err_t result = uart_driver_install(LIDAR_UART, 4096, 0, 0, nullptr, 0);
    if (result != ESP_OK && result != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "Lidar UART install failed: %s", esp_err_to_name(result));
        return false;
    }
    if (uart_param_config(LIDAR_UART, &config) != ESP_OK ||
        uart_set_pin(LIDAR_UART, LIDAR_UART_TX, LIDAR_UART_RX,
                     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
        ESP_LOGE(TAG, "Lidar UART configuration failed");
        return false;
    }
    uart_flush_input(LIDAR_UART);
    ESP_LOGI(TAG, "Lidar UART ready: RX=GPIO40 TX=GPIO38 230400 8N1");
    return true;
}

static int16_t decode_i16_le(const uint8_t *data)
{
    return static_cast<int16_t>(static_cast<uint16_t>(data[0]) |
                                (static_cast<uint16_t>(data[1]) << 8));
}

}  // namespace

bool robot_hardware_prepare()
{
    if (g_at32_mutex == nullptr) {
        g_at32_mutex = xSemaphoreCreateRecursiveMutex();
        if (g_at32_mutex == nullptr) {
            ESP_LOGE(TAG, "Failed to create the AT32 bus mutex");
            return false;
        }
    }
    if (g_vision_mutex == nullptr) {
        g_vision_mutex = xSemaphoreCreateRecursiveMutex();
        if (g_vision_mutex == nullptr) {
            ESP_LOGE(TAG, "Failed to create the vision channel mutex");
            return false;
        }
    }
    if (!g_at32_i2c_installed) {
        g_at32_i2c_installed = configure_i2c(AT32_I2C_PORT, AT32_I2C_SDA, AT32_I2C_SCL);
    }
    if (!g_at32_i2c_installed) {
        return false;
    }

    if (g_safety_task == nullptr &&
        xTaskCreate(safety_task, "robot_safety", 3072, nullptr,
                    configMAX_PRIORITIES - 2, &g_safety_task) != pdPASS) {
        g_safety_task = nullptr;
        ESP_LOGE(TAG, "Failed to create the hardware safety task");
        return false;
    }
    g_safety_task_started.store(true);

    process_output_safety();
    if (!g_at32_ready.load()) {
        ESP_LOGW(TAG, "AT32 controller did not return device ID 0x4555");
    }

    if (!g_lidar_uart_installed) {
        g_lidar_uart_installed = configure_lidar_uart();
        if (!g_lidar_uart_installed) {
            ESP_LOGW(TAG, "Raw lidar UART is unavailable; actuator safety remains active");
        }
    }

    robot_hardware_poll_sensors();
    return output_interlocks_clear();
}

void robot_hardware_poll_sensors()
{
    if (!g_sensor_i2c_installed) {
        g_sensor_i2c_installed = configure_i2c(
            SENSOR_I2C_PORT, SENSOR_I2C_SDA, SENSOR_I2C_SCL);
        if (g_sensor_i2c_installed) {
            g_last_imu_attempt_tick =
                xTaskGetTickCount() - IMU_RETRY_DELAY_TICKS;
            ESP_LOGI(TAG, "Line sensor configured for address 0x78 register 0x01");
        }
    }
    if (!g_sensor_i2c_installed || g_imu_initialized) {
        return;
    }

    const TickType_t now_tick = xTaskGetTickCount();
    if (now_tick - g_last_imu_attempt_tick < IMU_RETRY_DELAY_TICKS) {
        return;
    }
    g_last_imu_attempt_tick = now_tick;
    g_imu_initialized = initialize_qmi8658();
    if (g_imu_initialized) {
        g_imu_read_failures = 0;
        g_imu_no_data_reads = 0;
    }
}

void robot_hardware_enable_outputs()
{
    if (g_shutdown_latched.load() || !lock_at32()) {
        g_outputs_requested.store(false);
        g_outputs_enabled.store(false);
        return;
    }
    g_outputs_requested.store(!g_shutdown_latched.load());
    g_outputs_enabled.store(g_outputs_requested.load() && output_interlocks_clear());
    unlock_at32();
}

void robot_hardware_disable_outputs()
{
    // Clear permission before acquiring the lock so queued callbacks fail closed.
    // 获取锁前先撤销许可，使排队中的回调按关闭状态拒绝执行。
    g_outputs_requested.store(false);
    g_outputs_enabled.store(false);
    g_motor_command_live.store(false);
    g_motor_stop_pending.store(true);
    g_buzzer_stop_pending.store(true);

    // Serialize the first stop attempt after any in-flight actuator transaction.
    // 等待正在执行的执行器事务结束后，串行执行首次停机尝试。
    process_output_safety();
    // A concurrent enable request cannot make this disable call return permissive.
    // 并发使能请求不能让本次禁用调用以允许输出的状态返回。
    g_outputs_requested.store(false);
    g_outputs_enabled.store(false);
}

void robot_hardware_latch_shutdown()
{
    g_shutdown_latched.store(true);
    robot_hardware_disable_outputs();
}

bool robot_hardware_wait_safe(uint32_t timeout_ms)
{
    const TickType_t start_tick = xTaskGetTickCount();
    const TickType_t timeout_ticks = pdMS_TO_TICKS(timeout_ms);
    while (true) {
        process_output_safety();
        if (output_shutdown_confirmed()) {
            return true;
        }
        if (xTaskGetTickCount() - start_tick >= timeout_ticks) {
            return false;
        }
        vTaskDelay(SAFETY_RETRY_TICKS);
    }
}

bool robot_hardware_is_ready()
{
    return g_outputs_requested.load() && g_outputs_enabled.load() &&
           output_interlocks_clear();
}

void robot_hardware_make_safe()
{
    robot_hardware_disable_outputs();
}

bool robot_hardware_write_motor_targets(const int16_t rpm_x10[4])
{
    if (rpm_x10 == nullptr || !lock_at32()) {
        return false;
    }

    bool all_zero = true;
    for (size_t i = 0; i < 4; ++i) {
        all_zero = all_zero && rpm_x10[i] == 0;
    }
    if (!all_zero && !g_outputs_enabled.load()) {
        unlock_at32();
        return false;
    }
    if (all_zero) {
        g_motor_command_live.store(false);
        g_motor_stop_pending.store(true);
    }

    const bool ok = write_motor_targets_raw(rpm_x10);
    if (ok) {
        g_motor_stop_pending.store(false);
        if (!all_zero) {
            g_motor_command_live.store(true);
        }
    }
    unlock_at32();
    return ok;
}

bool robot_hardware_read_battery_mv(uint16_t *battery_mv)
{
    return at32_read_u16(AT32_REG_BATTERY_MV, battery_mv);
}

bool robot_hardware_set_low_voltage_enabled(bool enabled)
{
    const uint8_t value = enabled ? 1 : 0;
    return ensure_at32_ready() &&
           at32_i2c_write(AT32_REG_LOW_VOLTAGE_CTRL, &value, 1);
}

bool robot_hardware_read_low_voltage_enabled(bool *enabled)
{
    if (enabled == nullptr || !ensure_at32_ready()) {
        return false;
    }
    uint8_t value = 0;
    if (!at32_i2c_read(AT32_REG_LOW_VOLTAGE_CTRL, &value, 1)) {
        return false;
    }
    *enabled = (value & 0x01) != 0;
    return true;
}

bool robot_hardware_set_low_voltage_threshold(uint16_t threshold_mv)
{
    if (threshold_mv < LOW_VOLTAGE_MIN_MV || threshold_mv > LOW_VOLTAGE_MAX_MV) {
        return false;
    }
    return at32_write_u16(AT32_REG_LOW_VOLTAGE_MV, threshold_mv);
}

bool robot_hardware_read_low_voltage_threshold(uint16_t *threshold_mv)
{
    return at32_read_u16(AT32_REG_LOW_VOLTAGE_MV, threshold_mv);
}

bool robot_hardware_set_servo_offset(uint8_t id, int16_t offset_us)
{
    if (id < 1 || id > 4 || offset_us < -1000 || offset_us > 1000 ||
        !lock_at32()) {
        return false;
    }
    if (!g_outputs_enabled.load()) {
        unlock_at32();
        return false;
    }
    const bool ok = at32_write_u16(
        static_cast<uint8_t>(AT32_REG_SERVO_OFFSET + (id - 1) * 2),
        static_cast<uint16_t>(offset_us));
    unlock_at32();
    return ok;
}

bool robot_hardware_set_servo_pulse(uint8_t id, uint16_t pulse_us, uint16_t duration_ms)
{
    if (id < 1 || id > 4 ||
        (pulse_us != 0 && (pulse_us < 500 || pulse_us > 2500)) ||
        !lock_at32()) {
        return false;
    }
    if (!g_outputs_enabled.load()) {
        unlock_at32();
        return false;
    }
    const uint8_t offset = static_cast<uint8_t>((id - 1) * 2);
    const bool ok =
        at32_write_u16(static_cast<uint8_t>(AT32_REG_SERVO_TIME + offset), duration_ms) &&
        at32_write_u16(static_cast<uint8_t>(AT32_REG_SERVO_PULSE + offset), pulse_us);
    unlock_at32();
    return ok;
}

bool robot_hardware_read_servo_pulse(uint8_t id, uint16_t *pulse_us)
{
    if (id < 1 || id > 4) {
        return false;
    }
    return at32_read_u16(
        static_cast<uint8_t>(AT32_REG_SERVO_PULSE + (id - 1) * 2), pulse_us);
}

bool robot_hardware_read_servo_offset(uint8_t id, int16_t *offset_us)
{
    if (id < 1 || id > 4 || offset_us == nullptr) {
        return false;
    }
    uint16_t raw = 0;
    if (!at32_read_u16(
            static_cast<uint8_t>(AT32_REG_SERVO_OFFSET + (id - 1) * 2), &raw)) {
        return false;
    }
    *offset_us = static_cast<int16_t>(raw);
    return true;
}

bool robot_hardware_start_motor_calibration(uint8_t motor_mask)
{
    // Only the defined channel masks are accepted; 0x00 is explicitly rejected.
    // 只接受已定义的通道掩码；0x00 明确拒绝。
    if (motor_mask != 0xFF && (motor_mask == 0 || motor_mask > 0x0F)) {
        return false;
    }
    if (!ensure_at32_ready() || !g_outputs_enabled.load()) {
        return false;
    }

    // Clear the previous result and release the identical-mask command latch first.
    // 先清除上次结果并解除同掩码命令锁存。
    const uint8_t clear_command = 0;
    if (!at32_i2c_write(AT32_REG_MOTOR_CALIB, &clear_command, 1)) {
        return false;
    }
    vTaskDelay(AT32_CALIB_SETTLE_TICKS);

    // The controller only accepts the calibration command right after the safety key.
    // 控制器仅在写入安全钥匙后才接受校准命令。
    const uint8_t safety_key = AT32_SAFETY_KEY_VALUE;
    const uint8_t mask = motor_mask;
    return at32_i2c_write(AT32_REG_SAFETY_KEY, &safety_key, 1) &&
           at32_i2c_write(AT32_REG_MOTOR_CALIB, &mask, 1);
}

RobotMotorCalibrationState robot_hardware_motor_calibration_state()
{
    uint8_t pending = 0;
    uint8_t status = 0;
    if (!at32_i2c_read(AT32_REG_MOTOR_CALIB, &pending, 1) ||
        !at32_i2c_read(AT32_REG_DIST_STATUS, &status, 1)) {
        return ROBOT_MOTOR_CALIB_FAILED;
    }
    // Terminal bits win: they are the only verdict this controller publishes.
    // 终态位优先：本控制器只发布终态结论。
    if ((status & AT32_STATUS_CALIBRATION_SUCCESS) != 0) {
        return ROBOT_MOTOR_CALIB_SUCCESS;
    }
    if ((status & AT32_STATUS_CALIBRATION_FAILED) != 0) {
        return ROBOT_MOTOR_CALIB_FAILED;
    }
    if ((status & AT32_STATUS_CALIBRATION_RUNNING) != 0) {
        return ROBOT_MOTOR_CALIB_RUNNING;
    }
    // A command byte that is still latched means the controller has not finished it.
    // 命令字节仍被锁存，说明控制器还没有处理完。
    if (pending != 0) {
        return ROBOT_MOTOR_CALIB_PENDING;
    }
    return ROBOT_MOTOR_CALIB_IDLE;
}

bool robot_hardware_read_motor_calibration_products(uint16_t min_start[4],
                                                    uint16_t min_run[4],
                                                    int16_t ff_x10[4])
{
    if (min_start == nullptr || min_run == nullptr || ff_x10 == nullptr) {
        return false;
    }
    // The three product registers follow the channel chosen through MOTOR_SEL, so the
    // previous selection is restored afterwards to keep this read side-effect free.
    // 三个产物寄存器跟随 MOTOR_SEL 选择的通道，因此读完后恢复原选择，保持只读无副作用。
    uint8_t previous_selection = 0;
    const bool selection_known =
        at32_i2c_read(AT32_REG_MOTOR_SEL, &previous_selection, 1);
    bool ok = true;
    for (uint8_t channel = 0; channel < 4 && ok; ++channel) {
        uint16_t start = 0;
        uint16_t run = 0;
        uint16_t feed_forward = 0;
        ok = at32_i2c_write(AT32_REG_MOTOR_SEL, &channel, 1) &&
             at32_read_u16(AT32_REG_CAL_MIN_START, &start) &&
             at32_read_u16(AT32_REG_CAL_MIN_RUN, &run) &&
             at32_read_u16(AT32_REG_CAL_FF_X10, &feed_forward);
        if (ok) {
            min_start[channel] = start;
            min_run[channel] = run;
            ff_x10[channel] = static_cast<int16_t>(feed_forward);
        }
    }
    if (selection_known && !at32_i2c_write(AT32_REG_MOTOR_SEL, &previous_selection, 1)) {
        ok = false;
    }
    return ok;
}

bool robot_hardware_set_buzzer(uint16_t frequency_hz, uint8_t duty_percent)
{
    if (duty_percent > 99 || !lock_at32()) {
        return false;
    }
    const bool stopping = frequency_hz == 0 || duty_percent == 0;
    if (!stopping && !g_outputs_enabled.load()) {
        unlock_at32();
        return false;
    }
    if (stopping) {
        g_buzzer_stop_pending.store(true);
    }

    const bool ok = write_buzzer_raw(
        stopping ? 0 : frequency_hz, stopping ? 0 : duty_percent);
    if (ok) {
        // An explicit buzzer command takes over the output, so a tone that was
        // still waiting for its automatic silence is cancelled.
        // 显式蜂鸣指令接管蜂鸣器输出，因此取消仍在等待自动静音的提示音。
        g_buzzer_beep_deadline.store(0);
    }
    if (ok && stopping) {
        g_buzzer_stop_pending.store(false);
    }
    unlock_at32();
    return ok;
}

bool robot_hardware_beep_acknowledge(uint16_t frequency_hz, uint8_t duty_percent,
                                     uint16_t duration_ms)
{
    if (frequency_hz == 0 || duty_percent == 0 || duty_percent > 99 || duration_ms == 0) {
        return false;
    }
    // Press feedback is not a motion command, so it deliberately skips the
    // actuator enable gate and only requires a responding AT32.
    // 按键反馈不属于运动指令，因此刻意不经过执行器使能门控，仅要求 AT32 有应答。
    if (!lock_at32()) {
        return false;
    }
    const bool started = write_buzzer_raw(frequency_hz, duty_percent);
    if (started) {
        // Arm only the expiry tick: the safety task writes the silence, so the
        // caller returns at once instead of sleeping through the whole tone.
        // 只登记到期节拍：静音由安全任务写入，调用方立即返回，不再为整段提示音休眠。
        g_buzzer_beep_deadline.store(xTaskGetTickCount() + pdMS_TO_TICKS(duration_ms));
    }
    unlock_at32();
    return started;
}

bool robot_hardware_beep_pending()
{
    return g_buzzer_beep_deadline.load() != 0;
}

bool robot_hardware_read_imu(RobotImuSample *sample)
{
    if (sample == nullptr || !g_sensor_i2c_installed || !g_imu_initialized) {
        return false;
    }

    uint8_t status = 0;
    if (!i2c_read(SENSOR_I2C_PORT, QMI8658_I2C_ADDRESS,
                  QMI8658_REG_STATUS0, &status, 1)) {
        if (++g_imu_read_failures >= IMU_READ_FAILURE_LIMIT) {
            g_imu_initialized = false;
            g_last_imu_attempt_tick = xTaskGetTickCount();
        }
        return false;
    }
    if ((status & 0x03) == 0) {
        if (++g_imu_no_data_reads >= IMU_NO_DATA_LIMIT) {
            g_imu_initialized = false;
            g_last_imu_attempt_tick = xTaskGetTickCount();
        }
        return false;
    }

    uint8_t bytes[12];
    if (!i2c_read(SENSOR_I2C_PORT, QMI8658_I2C_ADDRESS,
                  QMI8658_REG_AX_L, bytes, sizeof(bytes))) {
        if (++g_imu_read_failures >= IMU_READ_FAILURE_LIMIT) {
            g_imu_initialized = false;
            g_last_imu_attempt_tick = xTaskGetTickCount();
        }
        return false;
    }

    static constexpr float ACCEL_SCALE = 9.807f / 4096.0f;
    static constexpr float GYRO_SCALE = 3.14159265358979323846f / (32.0f * 180.0f);
    for (size_t axis = 0; axis < 3; ++axis) {
        sample->acceleration_mps2[axis] = decode_i16_le(&bytes[axis * 2]) * ACCEL_SCALE;
        sample->angular_velocity_rps[axis] = decode_i16_le(&bytes[6 + axis * 2]) * GYRO_SCALE;
    }
    g_imu_read_failures = 0;
    g_imu_no_data_reads = 0;
    return true;
}

bool robot_hardware_read_line_sensor(uint8_t *line_bits)
{
    if (line_bits == nullptr || !g_sensor_i2c_installed) {
        return false;
    }
    uint8_t raw = 0;
    if (!i2c_read_after_stop(
            SENSOR_I2C_PORT, LINE_SENSOR_I2C_ADDRESS, 0x01, &raw, 1)) {
        return false;
    }
    *line_bits = raw & 0x0F;
    return true;
}

/**
 * Send the Wi-Fi credentials to the vision module under the channel lock.
 *
 * 在通道锁保护下把 Wi-Fi 凭据下发给视觉模块。
 *
 * @param ssid Target Wi-Fi name (目标 Wi-Fi 名称)
 * @param password Target Wi-Fi password (目标 Wi-Fi 密码)
 * @return true after the module acknowledged all three commands (三条命令均成功时返回 true)
 */
static bool vision_send_credentials_locked(const char *ssid, const char *password)
{
    if (ssid == nullptr || ssid[0] == '\0' || password == nullptr) {
        return false;
    }
    if (!configure_i2c(SENSOR_I2C_PORT, SENSOR_I2C_SDA, SENSOR_I2C_SCL)) {
        return false;
    }
    // Only transmit when the module actually answers; an absent module is skipped.
    // 只有在模块真的应答时才发送；模块不在就跳过。
    if (i2c_master_probe(g_i2c_bus[SENSOR_I2C_PORT], VISION_I2C_ADDRESS,
                         VISION_PROBE_TIMEOUT_MS) != ESP_OK) {
        ESP_LOGI(TAG, "Vision module not found at 0x%02X; credentials not forwarded",
                 VISION_I2C_ADDRESS);
        return false;
    }

    // AP_ID and AP_KEY must be write-only: reading them back returns placeholder zeros
    // and makes the module report an invalid command.
    // AP_ID 与 AP_KEY 必须只写不读：回读会拿到占位 0，并让模块报无效命令。
    char command[96];
    const int id_length = snprintf(command, sizeof(command), "{\"AP_ID\":\"%.49s\"}", ssid);
    if (id_length <= 0 || id_length >= static_cast<int>(sizeof(command)) ||
        !i2c_write_raw(SENSOR_I2C_PORT, VISION_I2C_ADDRESS, command,
                       static_cast<size_t>(id_length))) {
        ESP_LOGW(TAG, "Failed to forward the SSID to the vision module");
        return false;
    }
    const int key_length =
        snprintf(command, sizeof(command), "{\"AP_KEY\":\"%.63s\"}", password);
    if (key_length <= 0 || key_length >= static_cast<int>(sizeof(command)) ||
        !i2c_write_raw(SENSOR_I2C_PORT, VISION_I2C_ADDRESS, command,
                       static_cast<size_t>(key_length))) {
        ESP_LOGW(TAG, "Failed to forward the password to the vision module");
        return false;
    }
    ESP_LOGI(TAG, "Vision module credentials written (ssid=%s)", ssid);
    return true;
}

/**
 * Ask the module to join the hotspot it has just been configured with.
 *
 * 让模块开始连接它刚刚配置好的热点。
 *
 * The association runs asynchronously inside the module, so a successful write only means
 * the request was accepted.
 * 关联在模块内部异步执行，写成功只代表请求已被接受。
 *
 * @return true when the request reached the module (请求送达模块时返回 true)
 */
static bool vision_connect_locked()
{
    if (!configure_i2c(SENSOR_I2C_PORT, SENSOR_I2C_SDA, SENSOR_I2C_SCL)) {
        return false;
    }
    if (i2c_master_probe(g_i2c_bus[SENSOR_I2C_PORT], VISION_I2C_ADDRESS,
                         VISION_PROBE_TIMEOUT_MS) != ESP_OK) {
        ESP_LOGI(TAG, "Vision module not found at 0x%02X; connect not requested",
                 VISION_I2C_ADDRESS);
        return false;
    }
    // Association starts here, so this command stays last in the whole flow.
    // 联网从这里开始，因此这条命令留在整段流程的最后。
    static const char connect_command[] = "{\"AP_Operation\":1}";
    if (!i2c_write_raw(SENSOR_I2C_PORT, VISION_I2C_ADDRESS, connect_command,
                       sizeof(connect_command) - 1)) {
        ESP_LOGW(TAG, "Failed to ask the vision module to connect");
        return false;
    }
    ESP_LOGI(TAG, "Vision module asked to join the configured hotspot");
    return true;
}

static bool camera_write_text(const char *text)
{
    if (text == nullptr) {
        return false;
    }
    const size_t length = strlen(text);
    return length > 0 && length <= 99 &&
           i2c_write_raw(SENSOR_I2C_PORT, VISION_I2C_ADDRESS, text, length);
}

static bool camera_read_text(char *buffer, size_t capacity)
{
    if (buffer == nullptr || capacity < 2) {
        return false;
    }
    i2c_master_dev_handle_t device = i2c_device(SENSOR_I2C_PORT, VISION_I2C_ADDRESS);
    if (device == nullptr) {
        return false;
    }
    memset(buffer, 0, capacity);
    if (i2c_master_receive(device, reinterpret_cast<uint8_t *>(buffer), capacity - 1,
                           i2c_timeout_ms(SENSOR_I2C_PORT)) != ESP_OK) {
        return false;
    }
    return buffer[0] != '\0';
}

/**
 * Write one command, let the camera parse it, then read its reply.
 *
 * 写一条命令，等摄像头解析完后再读回响应。
 *
 * @return malloc'ed parsed JSON, or nullptr (解析后的 JSON，失败为 nullptr)
 */
static cJSON *camera_exchange(const char *command, bool read_reply)
{
    if (!camera_write_text(command)) {
        return nullptr;
    }
    if (!read_reply) {
        return nullptr;
    }
    // The camera parses commands in a FreeRTOS task, so reading immediately would
    // return the previous reply.
    // 摄像头在 FreeRTOS 任务里异步解析命令，立刻读会读到上一条响应。
    vTaskDelay(pdMS_TO_TICKS(10));
    // The v4 protocol sizes the slave response buffer at 256 bytes and BASIC_INFO
    // grows with the IP/SSID lengths, so the whole window is read instead of the
    // legacy 100 bytes that truncated the reply.
    // v4 协议将从机响应缓冲区定为 256 字节，BASIC_INFO 长度随 IP/SSID 变化，
    // 因此读取完整窗口，不再用会截断响应的旧 100 字节。
    char response[256];
    if (!camera_read_text(response, sizeof(response))) {
        return nullptr;
    }
    // Some replies carry a trailing comma before the closing brace, which is not
    // valid JSON; drop those commas so cJSON can parse the text.
    // 部分响应在收尾大括号前多一个逗号，不是合法 JSON；先去掉再交给 cJSON 解析。
    char *write = response;
    for (char *read = response; *read != '\0'; ++read) {
        if (*read == ',') {
            const char *next = read + 1;
            while (*next == ' ' || *next == '\t') {
                ++next;
            }
            if (*next == '}' || *next == ']') {
                continue;
            }
        }
        *write++ = *read;
    }
    *write = '\0';
    return cJSON_Parse(response);
}

static void copy_camera_string(cJSON *root, const char *key, char *destination, size_t capacity)
{
    cJSON *item = cJSON_GetObjectItemCaseSensitive(root, key);
    if (cJSON_IsString(item) && item->valuestring != nullptr) {
        snprintf(destination, capacity, "%s", item->valuestring);
    }
}

static bool camera_query_locked(RobotCameraInfo *info)
{
    if (info == nullptr) {
        return false;
    }
    memset(info, 0, sizeof(*info));
    info->state = ROBOT_CAMERA_STATE_UNKNOWN;
    info->ros_id = -1;
    if (!configure_i2c(SENSOR_I2C_PORT, SENSOR_I2C_SDA, SENSOR_I2C_SCL)) {
        return false;
    }
    if (i2c_master_probe(g_i2c_bus[SENSOR_I2C_PORT], VISION_I2C_ADDRESS,
                         VISION_PROBE_TIMEOUT_MS) != ESP_OK) {
        ESP_LOGW(TAG, "Camera not found at 0x%02X; query aborted", VISION_I2C_ADDRESS);
        return false;
    }

    cJSON *state_root = camera_exchange("{\"AP_Operation\":3}", true);
    if (state_root != nullptr) {
        cJSON *state = cJSON_GetObjectItemCaseSensitive(state_root, "STATE");
        if (cJSON_IsNumber(state)) {
            info->state = static_cast<uint8_t>(state->valueint);
        }
        cJSON_Delete(state_root);
    }

    cJSON *info_root = camera_exchange("{\"BASIC_INFO\":1}", true);
    if (info_root == nullptr) {
        ESP_LOGW(TAG, "Camera did not return BASIC_INFO");
        return false;
    }
    cJSON *basic = cJSON_GetObjectItemCaseSensitive(info_root, "BASIC_INFO");
    if (basic == nullptr) {
        basic = info_root;
    }
    copy_camera_string(basic, "STA_SSID", info->sta_ssid, sizeof(info->sta_ssid));
    copy_camera_string(basic, "CURRENT_IP", info->current_ip, sizeof(info->current_ip));
    copy_camera_string(basic, "VERSION", info->version, sizeof(info->version));
    copy_camera_string(basic, "ROS_IP", info->ros_ip, sizeof(info->ros_ip));
    cJSON *item = nullptr;
    if (cJSON_IsNumber((item = cJSON_GetObjectItemCaseSensitive(basic, "ROS_ID")))) {
        info->ros_id = item->valueint;
    }
    if (cJSON_IsNumber((item = cJSON_GetObjectItemCaseSensitive(basic, "ROS_PORT")))) {
        info->ros_port = static_cast<uint16_t>(item->valueint);
    }
    if (cJSON_IsNumber((item = cJSON_GetObjectItemCaseSensitive(basic, "ROS_CONNECT")))) {
        info->ros_connect = static_cast<uint8_t>(item->valueint);
    }
    if (cJSON_IsNumber((item = cJSON_GetObjectItemCaseSensitive(basic, "CAM_QUALITY")))) {
        info->cam_quality = static_cast<uint16_t>(item->valueint);
    }
    cJSON_Delete(info_root);
    return true;
}

static bool camera_set_quality_locked(uint16_t quality)
{
    if (quality < 1 || quality > 100) {
        return false;
    }
    if (!configure_i2c(SENSOR_I2C_PORT, SENSOR_I2C_SDA, SENSOR_I2C_SCL)) {
        return false;
    }
    if (i2c_master_probe(g_i2c_bus[SENSOR_I2C_PORT], VISION_I2C_ADDRESS,
                         VISION_PROBE_TIMEOUT_MS) != ESP_OK) {
        ESP_LOGW(TAG, "Camera not found at 0x%02X; quality not sent", VISION_I2C_ADDRESS);
        return false;
    }
    char command[32];
    const int length = snprintf(command, sizeof(command), "{\"CAM_QUALITY\":%u}",
                                static_cast<unsigned>(quality));
    // The camera replies with 32 zero bytes to this command, so it is write-only.
    // 该命令的响应是 32 字节 0，因此只写不读。
    return length > 0 && camera_write_text(command);
}

static bool camera_set_ros_params_locked(const char *ros_ip, uint16_t ros_port,
                                        int32_t ros_id)
{
    if (!configure_i2c(SENSOR_I2C_PORT, SENSOR_I2C_SDA, SENSOR_I2C_SCL)) {
        return false;
    }
    if (i2c_master_probe(g_i2c_bus[SENSOR_I2C_PORT], VISION_I2C_ADDRESS,
                         VISION_PROBE_TIMEOUT_MS) != ESP_OK) {
        ESP_LOGW(TAG, "Camera not found at 0x%02X; ROS parameters not sent", VISION_I2C_ADDRESS);
        return false;
    }
    char command[64];
    bool staged = false;
    if (ros_ip != nullptr && ros_ip[0] != '\0') {
        const int length = snprintf(command, sizeof(command), "{\"ROS_IP\":\"%.16s\"}", ros_ip);
        if (length <= 0 || !camera_write_text(command)) {
            return false;
        }
        staged = true;
    }
    if (ros_port != 0) {
        const int length = snprintf(command, sizeof(command), "{\"ROS_PORT\":%u}",
                                    static_cast<unsigned>(ros_port));
        if (length <= 0 || !camera_write_text(command)) {
            return false;
        }
        staged = true;
    }
    if (ros_id >= 0) {
        const int length = snprintf(command, sizeof(command), "{\"ROS_ID\":%ld}",
                                    static_cast<long>(ros_id));
        if (length <= 0 || !camera_write_text(command)) {
            return false;
        }
        staged = true;
    }
    if (!staged) {
        return true;
    }
    // Commit the staged values to the camera NVS; it applies them after a restart.
    // 把暂存值提交到摄像头 NVS；摄像头重启后才生效。
    return camera_write_text("{\"ROS_Operation\":1}");
}

bool robot_hardware_vision_send_credentials(const char *ssid, const char *password)
{
    if (!lock_vision()) {
        ESP_LOGW(TAG, "Vision channel busy; credentials not forwarded");
        return false;
    }
    const bool sent = vision_send_credentials_locked(ssid, password);
    unlock_vision();
    return sent;
}

bool robot_hardware_vision_connect()
{
    if (!lock_vision()) {
        ESP_LOGW(TAG, "Vision channel busy; connect not requested");
        return false;
    }
    const bool sent = vision_connect_locked();
    unlock_vision();
    return sent;
}

bool robot_hardware_camera_query(RobotCameraInfo *info)
{
    if (!lock_vision()) {
        ESP_LOGW(TAG, "Vision channel busy; camera query skipped");
        return false;
    }
    const bool queried = camera_query_locked(info);
    unlock_vision();
    return queried;
}

bool robot_hardware_camera_set_quality(uint16_t quality)
{
    if (!lock_vision()) {
        ESP_LOGW(TAG, "Vision channel busy; quality not sent");
        return false;
    }
    const bool sent = camera_set_quality_locked(quality);
    unlock_vision();
    return sent;
}

bool robot_hardware_camera_set_ros_params(const char *ros_ip, uint16_t ros_port, int32_t ros_id)
{
    if (!lock_vision()) {
        ESP_LOGW(TAG, "Vision channel busy; ROS parameters not sent");
        return false;
    }
    const bool sent = camera_set_ros_params_locked(ros_ip, ros_port, ros_id);
    unlock_vision();
    return sent;
}

int robot_hardware_read_lidar(uint8_t *data, size_t capacity)
{
    if (data == nullptr || capacity == 0 || !g_lidar_uart_installed) {
        return 0;
    }
    // Match the ROS bridge payload cap so serialization stays below the transport MTU.
    // 与 ROS 桥接负载上限一致，确保序列化后不超过传输 MTU。
    const size_t bounded_capacity = std::min(capacity, static_cast<size_t>(256));
    return uart_read_bytes(LIDAR_UART, data, bounded_capacity, 0);
}
