/**
 * @file main.cc
 * @brief Start configurable transports and expose real robot hardware through micro-ROS.
 *
 * 启动可配置传输，并通过 micro-ROS 提供真实机器人硬件接口。
 */
#include <stdint.h>
#include <stdio.h>
#include <string>
#include <unistd.h>
#include <string.h>
#include <strings.h>
#include <stdlib.h>
#include <stdarg.h>
#include <atomic>

#include <driver/uart.h>
#include <driver/gpio.h>
#include <esp_err.h>
#include <esp_event.h>
#include <esp_system.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_netif.h>
#include <esp_timer.h>
#include <cJSON.h>
#include <nvs.h>
#include <nvs_flash.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "rcl/error_handling.h"
#include "rcl/init_options.h"
#include "rcl/rcl.h"
#include "rclc/executor.h"
#include "rclc/rclc.h"
#include "rmw_microros/rmw_microros.h"

#include "ssid_manager.h"
#include "wifi_configuration_ap.h"
#include "wifi_station.h"
#include "micro_ros_transport.h"
#include "robot_hardware.h"
#include "robot_ros_bridge.h"
#include "status_led.h"

static const char *TAG = "micro_ros_basic";

static constexpr uart_port_t CONTROL_UART = UART_NUM_0;
static constexpr gpio_num_t CONTROL_UART_TX = GPIO_NUM_43;
static constexpr gpio_num_t CONTROL_UART_RX = GPIO_NUM_44;
static std::atomic<MicroRosTransportMode> requested_transport{MicroRosTransportMode::WIFI};
static std::atomic<bool> wifi_initialized{false};
static std::atomic<bool> wifi_ap_active{false};
static std::atomic<bool> uart_log_enabled{false};
static std::atomic<bool> micro_ros_ready{false};
static std::atomic<bool> system_shutdown_requested{false};
// Baud rate currently applied to UART0; updated at boot and by the hot-reload poller.
// 当前 UART0 生效的波特率，仅由启动流程和轮询热重载更新。
static uint32_t current_uart_baud = 0;
static vprintf_like_t default_log_writer = nullptr;
static constexpr const char *FIRMWARE_VERSION = "V1.0.0";
// Agent address used while the board runs its own hotspot, until one is configured.
// 板子自建热点时使用的 Agent 地址，未配置时用该值。
static constexpr const char *AP_MODE_DEFAULT_AGENT_IP = "192.168.149.2";

// Agent liveness probing: a single missed reply must not tear down the context.
// Agent 存活探测：单次应答丢失不应拆掉整个上下文。
static constexpr int64_t AGENT_PING_INTERVAL_US = 1000000;
static constexpr int64_t AGENT_PING_RETRY_US = 500000;
// Keep one missed probe from blocking the lidar polling loop beyond its UART headroom.
// 限制单次探测阻塞时间，避免耗尽雷达轮询的 UART 缓冲余量。
static constexpr int AGENT_PING_TIMEOUT_MS = 100;
static constexpr int AGENT_PING_ATTEMPTS = 1;
static constexpr int AGENT_PING_FAILURE_LIMIT = 5;
// After a bus fault the actuators must be released again without a session rebuild.
// 总线故障恢复后应自动重新放行执行器，无需重建会话。
static constexpr int64_t ACTUATOR_REENABLE_INTERVAL_US = 1000000;
// Keep a consistent micro-ROS cadence across all transports.
// 所有传输模式均使用一致的 micro-ROS 循环节拍。
static constexpr int MICRO_ROS_LOOP_INTERVAL_MS = 10;

// Onboard mode-indicator LED and BOOT button wiring.
// 板载模式指示灯与 BOOT 按键的接线与节奏。
static constexpr uint8_t MODE_LED_BRIGHTNESS = 24;
static constexpr int MODE_LED_REFRESH_MS = 500;
static constexpr gpio_num_t BOOT_BUTTON_GPIO = GPIO_NUM_0;
static constexpr int BOOT_LONG_PRESS_MS = 3000;
static constexpr int BOOT_POLL_INTERVAL_MS = 20;
// Audible acknowledgement of a registered mode switch.
// 已识别的模式切换提示音参数。
static constexpr uint16_t MODE_SWITCH_BEEP_HZ = 2000;
static constexpr uint8_t MODE_SWITCH_BEEP_DUTY = 50;
static constexpr int MODE_SWITCH_BEEP_MS = 200;
// Upper bound for waiting on the non-blocking press tone to be silenced before a
// restart, and the polling period of that wait.
// 重启前等待非阻塞按键提示音完成静音的时间上限，以及该等待的轮询周期。
static constexpr int MODE_SWITCH_BEEP_WAIT_MS = 400;
static constexpr int MODE_SWITCH_BEEP_POLL_MS = 10;
// Effective mode bits kept in NVS, so a switch that reboots the board is still
// acknowledged exactly once even when no poll observes it before the restart.
// 保存在 NVS 的生效模式位，使伴随重启的切换即使没有轮询观察到也只提示一次。
static constexpr uint8_t MODE_FLAG_AP = 0x01;
static constexpr uint8_t MODE_FLAG_USB_CDC = 0x02;
static constexpr uint8_t MODE_FLAGS_UNKNOWN = 0xFF;

// Handle of the mode-indicator task, so a mode switch can repaint the colour
// without waiting for the next periodic tick.
// 模式指示灯任务句柄，使模式切换可立即重绘颜色而不必等待下一次周期节拍。
static TaskHandle_t status_led_task_handle = nullptr;

static int32_t load_ros_domain_id();
static uint32_t load_uart_baud_rate();
static std::string load_agent_ip();
static std::string load_ap_agent_ip();
static bool is_valid_ipv4(const char *text);
static uint16_t load_agent_port();
static bool is_ap_mode();
static bool acknowledge_mode_switch();
static void remember_mode_switch();
static void refresh_mode_led();
static std::string load_ap_password();
static std::string load_ap_ip_address();
static std::string load_ap_ssid();
static std::string load_sta_hostname();
static void mark_vision_forward_pending();
static bool consume_vision_forward_pending();
static void signal_startup_ready();
static void apply_sta_hostname();
static void forward_network_to_vision(const std::string &ssid, const std::string &password,
                                      const std::string &agent_ip);

static int silent_log_writer(const char *, va_list)
{
    return 0;
}

static void set_uart_log_enabled(bool enabled)
{
    uart_log_enabled.store(enabled);
    esp_log_set_vprintf(enabled ? default_log_writer : silent_log_writer);
}

// The log switch is persisted in NVS; the web page and the set_log command share it.
// 日志开关持久化在 NVS，网页高级选项和 set_log 指令都写这一项。
static bool load_uart_log_enabled()
{
    uint8_t value = 0;
    nvs_handle_t handle;
    if (nvs_open("wifi", NVS_READONLY, &handle) == ESP_OK) {
        nvs_get_u8(handle, "uart_log", &value);
        nvs_close(handle);
    }
    return value != 0;
}

static void save_uart_log_enabled(bool enabled)
{
    nvs_handle_t handle;
    if (nvs_open("wifi", NVS_READWRITE, &handle) != ESP_OK) {
        return;
    }
    nvs_set_u8(handle, "uart_log", enabled ? 1 : 0);
    nvs_commit(handle);
    nvs_close(handle);
}

// Honour the persisted setting once the network and protocol are up.
// 网络与协议就绪后按持久化设置决定是否输出日志。
static void apply_uart_log_policy()
{
    set_uart_log_enabled(load_uart_log_enabled());
}

// The web page may change it at any time; poll it from uart_control_task.
// 网页端随时可能改动该项，由 uart_control_task 轮询同步。
static void sync_uart_log_from_nvs()
{
    const bool desired = load_uart_log_enabled();
    if (desired != uart_log_enabled.load()) {
        set_uart_log_enabled(desired);
    }
}

// Hot-reload the baud rate and report changes so the caller can drop stale bytes.
// 热重载波特率，并在发生切换时通知调用方丢弃旧波特率残留字节。
static bool sync_uart_baud_from_nvs()
{
    const uint32_t desired = load_uart_baud_rate();
    if (desired == 0 || desired == current_uart_baud) {
        return false;
    }
    if (uart_set_baudrate(CONTROL_UART, desired) != ESP_OK) {
        ESP_LOGW(TAG, "Failed to switch UART0 baud rate to %u", (unsigned)desired);
        return false;
    }
    current_uart_baud = desired;
    ESP_LOGI(TAG, "UART0 baud rate hot-switched to %u", (unsigned)desired);
    return true;
}

static MicroRosTransportMode load_transport_mode()
{
    uint8_t value = 0;
    nvs_handle_t handle;
    if (nvs_open("wifi", NVS_READONLY, &handle) == ESP_OK) {
        nvs_get_u8(handle, "ros_transport", &value);
        nvs_close(handle);
    }
    return value == static_cast<uint8_t>(MicroRosTransportMode::USB_CDC)
               ? MicroRosTransportMode::USB_CDC
               : MicroRosTransportMode::WIFI;
}

static void save_transport_mode(MicroRosTransportMode mode)
{
    nvs_handle_t handle;
    if (nvs_open("wifi", NVS_READWRITE, &handle) != ESP_OK) {
        ESP_LOGE(TAG, "Cannot open NVS to save transport mode");
        return;
    }
    nvs_set_u8(handle, "ros_transport", static_cast<uint8_t>(mode));
    nvs_commit(handle);
    nvs_close(handle);
}

static void uart_send_json(cJSON *response)
{
    char *text = cJSON_PrintUnformatted(response);
    if (text != nullptr) {
        uart_write_bytes(CONTROL_UART, text, strlen(text));
        uart_write_bytes(CONTROL_UART, "\n", 1);
        free(text);
    }
    cJSON_Delete(response);
}

static cJSON *protocol_response(int code, const char *message)
{
    cJSON *response = cJSON_CreateObject();
    cJSON_AddNumberToObject(response, "code", code);
    cJSON_AddStringToObject(response, "msg", message);
    return response;
}

/**
 * Lock command callbacks and confirm zero latched outputs before an ESP32 restart.
 *
 * 在 ESP32 重启前锁定指令回调，并确认锁存输出已经归零。
 *
 * @return true only after AT32 motor and buzzer shutdown is confirmed
 *         (仅在确认 AT32 电机和蜂鸣器已关闭后返回 true)
 */
static bool request_safe_shutdown(bool require_confirmation = true)
{
    system_shutdown_requested.store(true);
    micro_ros_ready.store(false);
    robot_hardware_latch_shutdown();
    if (robot_hardware_wait_safe(1000)) {
        return true;
    }
    if (require_confirmation) {
        ESP_LOGE(TAG, "Restart blocked because AT32 zero outputs were not confirmed");
        return false;
    }
    // 按键切换不能因为 AT32 这一路异常就彻底失效，否则只能靠断电恢复。
    // / A key-driven mode switch must not become impossible just because the AT32 path is
    // unhappy, otherwise only a power cycle can recover the board. Boot-time initialisation
    // re-asserts the zero motor targets, so the restart stays safe without this.
    ESP_LOGW(TAG, "AT32 zero outputs were not confirmed; restarting anyway");
    return true;
}

/**
 * Apply one plain-text mode command and confirm the switch with a tone.
 *
 * 执行一条纯文本模式指令，并用提示音确认切换。
 *
 * @param command Command word received on the control UART (控制串口收到的指令字)
 */
static void handle_legacy_uart_command(const char *command)
{
    if (strcasecmp(command, "WIFI") == 0 || strcasecmp(command, "MODE WIFI") == 0) {
        requested_transport.store(MicroRosTransportMode::WIFI);
        save_transport_mode(MicroRosTransportMode::WIFI);
        // A command that keeps the running mode is not a switch and stays silent.
        // 未改变运行模式的指令不算切换，保持静音。
        acknowledge_mode_switch();
    } else if (strcasecmp(command, "CDC") == 0 || strcasecmp(command, "USB") == 0 ||
               strcasecmp(command, "MODE CDC") == 0 || strcasecmp(command, "MODE USB") == 0) {
        requested_transport.store(MicroRosTransportMode::USB_CDC);
        save_transport_mode(MicroRosTransportMode::USB_CDC);
        acknowledge_mode_switch();
    } else if (strcasecmp(command, "STATUS") == 0) {
        cJSON *response = protocol_response(0, "ok");
        cJSON *data = cJSON_CreateObject();
        cJSON_AddStringToObject(data, "mode", requested_transport.load() == MicroRosTransportMode::USB_CDC ? "UART" : "WIFI");
        cJSON_AddBoolToObject(data, "log_enabled", uart_log_enabled.load());
        cJSON_AddItemToObject(response, "data", data);
        uart_send_json(response);
    }
}

/**
 * Execute one JSON protocol request and answer it on the control UART.
 *
 * 执行一条 JSON 协议请求，并通过控制串口应答。
 *
 * @param text Complete request line (完整的请求行)
 */
static void handle_protocol_request(const char *text)
{
    cJSON *request = cJSON_Parse(text);
    if (request == nullptr) {
        cJSON *response = protocol_response(400, "invalid_params");
        uart_send_json(response);
        return;
    }
    cJSON *command_item = cJSON_GetObjectItemCaseSensitive(request, "command");
    if (!cJSON_IsString(command_item) || command_item->valuestring == nullptr) {
        cJSON_Delete(request);
        uart_send_json(protocol_response(400, "invalid_params"));
        return;
    }
    const char *command = command_item->valuestring;
    cJSON *params = cJSON_GetObjectItemCaseSensitive(request, "params");
    cJSON *response = protocol_response(0, "ok");
    cJSON *data = cJSON_CreateObject();

    if (strcmp(command, "set_log") == 0) {
        cJSON *enable = params ? cJSON_GetObjectItemCaseSensitive(params, "enable") : nullptr;
        if (!cJSON_IsBool(enable)) {
            cJSON_Delete(response); cJSON_Delete(data); cJSON_Delete(request);
            uart_send_json(protocol_response(400, "invalid_params"));
            return;
        }
        const bool enabled = cJSON_IsTrue(enable);
        save_uart_log_enabled(enabled);
        set_uart_log_enabled(enabled);
        cJSON_AddBoolToObject(data, "log_enabled", enabled);
    } else if (strcmp(command, "get_status") == 0) {
        cJSON_AddStringToObject(data, "mode", requested_transport.load() == MicroRosTransportMode::USB_CDC ? "UART" : (is_ap_mode() ? "AP" : "STA"));
        cJSON_AddBoolToObject(data, "wifi_connected", requested_transport.load() == MicroRosTransportMode::USB_CDC ? false : wifi_initialized.load());
        cJSON_AddBoolToObject(data, "agent_connected", micro_ros_ready.load());
        const std::string status_ip = requested_transport.load() == MicroRosTransportMode::USB_CDC ? "0.0.0.0" : (is_ap_mode() ? load_ap_ip_address() : WifiStation::GetInstance().GetIpAddress());
        cJSON_AddStringToObject(data, "ip_address", status_ip.c_str());
        // Report the address actually in use, which differs between hotspot and LAN.
        // 上报当前真正生效的地址：热点模式与局域网模式不同。
        const std::string status_agent_ip = is_ap_mode() ? load_ap_agent_ip() : load_agent_ip();
        cJSON_AddStringToObject(data, "agent_ip", status_agent_ip.c_str());
        cJSON_AddNumberToObject(data, "agent_port", load_agent_port());
        cJSON_AddNumberToObject(data, "ros_domain_id", load_ros_domain_id());
        cJSON_AddNumberToObject(data, "rssi", requested_transport.load() == MicroRosTransportMode::USB_CDC ? 0 : WifiStation::GetInstance().GetRssi());
        cJSON_AddNumberToObject(data, "free_heap", esp_get_free_heap_size());
        cJSON_AddBoolToObject(data, "log_enabled", uart_log_enabled.load());
        cJSON_AddStringToObject(data, "firmware_version", FIRMWARE_VERSION);
    } else if (strcmp(command, "set_config") == 0) {
        cJSON *mode = params ? cJSON_GetObjectItemCaseSensitive(params, "mode") : nullptr;
        if (!cJSON_IsString(mode) || mode->valuestring == nullptr) {
            cJSON_Delete(response); cJSON_Delete(data); cJSON_Delete(request);
            uart_send_json(protocol_response(400, "invalid_params"));
            return;
        }
        // 三种模式分别对应 USB-CDC 传输、局域网与热点直连；CDC 与 WIFI 为兼容写法。
        // / The three modes select USB-CDC transport, LAN and hotspot direct; CDC and WIFI are compatibility spellings.
        const bool uart_mode = strcasecmp(mode->valuestring, "UART") == 0 ||
                               strcasecmp(mode->valuestring, "CDC") == 0;
        const bool sta_mode = strcasecmp(mode->valuestring, "STA") == 0;
        const bool ap_mode = strcasecmp(mode->valuestring, "AP") == 0;
        const bool wifi_alias = strcasecmp(mode->valuestring, "WIFI") == 0;
        if (!uart_mode && !sta_mode && !ap_mode && !wifi_alias) {
            cJSON_Delete(response); cJSON_Delete(data); cJSON_Delete(request);
            uart_send_json(protocol_response(400, "invalid_params"));
            return;
        }

        const auto fail = [&](int code, const char *message) {
            cJSON_Delete(response); cJSON_Delete(data); cJSON_Delete(request);
            uart_send_json(protocol_response(code, message));
        };

        cJSON *domain = params ? cJSON_GetObjectItemCaseSensitive(params, "ros_domain_id") : nullptr;
        cJSON *agent_ip = params ? cJSON_GetObjectItemCaseSensitive(params, "agent_ip") : nullptr;
        cJSON *ap_agent_ip = params ? cJSON_GetObjectItemCaseSensitive(params, "ap_agent_ip") : nullptr;
        cJSON *agent_port = params ? cJSON_GetObjectItemCaseSensitive(params, "agent_port") : nullptr;
        cJSON *port_alias = params ? cJSON_GetObjectItemCaseSensitive(params, "port") : nullptr;
        cJSON *baudrate = params ? cJSON_GetObjectItemCaseSensitive(params, "baudrate") : nullptr;
        cJSON *ssid = params ? cJSON_GetObjectItemCaseSensitive(params, "ssid") : nullptr;
        cJSON *password = params ? cJSON_GetObjectItemCaseSensitive(params, "password") : nullptr;
        cJSON *ip_address = params ? cJSON_GetObjectItemCaseSensitive(params, "ip_address") : nullptr;
        cJSON *hostname = params ? cJSON_GetObjectItemCaseSensitive(params, "hostname") : nullptr;
        // port 是 agent_port 的等价别名。 / port is an alias of agent_port.
        cJSON *agent_port_item = agent_port ? agent_port : port_alias;

        if (domain && (!cJSON_IsNumber(domain) || domain->valueint < 0 || domain->valueint > 232) ) {
            fail(403, "invalid_domain_id");
            return;
        }
        if (agent_ip && (!cJSON_IsString(agent_ip) || !is_valid_ipv4(agent_ip->valuestring))) {
            fail(402, "invalid_agent_ip");
            return;
        }
        if (ap_agent_ip && (!cJSON_IsString(ap_agent_ip) || !is_valid_ipv4(ap_agent_ip->valuestring))) {
            fail(402, "invalid_agent_ip");
            return;
        }
        if (ip_address && (!cJSON_IsString(ip_address) || !is_valid_ipv4(ip_address->valuestring))) {
            fail(400, "invalid_params");
            return;
        }
        if (agent_port_item != nullptr &&
            (!cJSON_IsNumber(agent_port_item) || agent_port_item->valueint < 1 ||
             agent_port_item->valueint > 65535)) {
            fail(405, "invalid_port");
            return;
        }
        // 串口模式下波特率必填，其余模式可省略。 / The UART mode requires a baud rate; other modes may omit it.
        if (uart_mode && !cJSON_IsNumber(baudrate)) {
            fail(404, "invalid_baudrate");
            return;
        }
        if (baudrate && (!cJSON_IsNumber(baudrate) || baudrate->valueint <= 0)) {
            fail(404, "invalid_baudrate");
            return;
        }
        // DHCP 主机名上限 32 字符，留空视为未配置。 / The DHCP hostname is limited to 32 characters; an empty value means "unset".
        if (hostname && (!cJSON_IsString(hostname) || hostname->valuestring[0] == '\0' ||
                         strlen(hostname->valuestring) > 32)) {
            fail(400, "invalid_params");
            return;
        }
        if (ap_mode) {
            // 热点名 1~31 字符；密码 8~63 字符，留空表示开放热点。
            // / The hotspot name is 1-31 characters; the password is 8-63 characters, and an empty one opens the hotspot.
            if (ssid != nullptr &&
                (!cJSON_IsString(ssid) || ssid->valuestring[0] == '\0' ||
                 strlen(ssid->valuestring) > 31)) {
                fail(400, "invalid_params");
                return;
            }
            if (password != nullptr && !cJSON_IsString(password)) {
                fail(400, "invalid_params");
                return;
            }
            if (cJSON_IsString(password) && password->valuestring[0] != '\0' &&
                (strlen(password->valuestring) < 8 || strlen(password->valuestring) > 63)) {
                fail(400, "invalid_params");
                return;
            }
        }
        if (sta_mode) {
            // 局域网模式必须给出 SSID、密码与 Agent 地址。 / LAN mode requires the SSID, the password and the Agent address.
            if (!cJSON_IsString(ssid) || ssid->valuestring[0] == '\0' ||
                strlen(ssid->valuestring) > 32) {
                fail(400, "invalid_params");
                return;
            }
            if (!cJSON_IsString(password) || strlen(password->valuestring) > 64) {
                fail(400, "invalid_params");
                return;
            }
            if (!cJSON_IsString(agent_ip)) {
                fail(400, "invalid_params");
                return;
            }
        }

        // 局域网模式先真实关联一次，凭据被接受后才落盘；配网热点未运行时无线协议栈不可用，改为直接保存。
        // / LAN mode associates once for real and persists only after the credentials are accepted; when the
        // provisioning hotspot is not running the radio stack is unavailable, so the settings are saved directly.
        if (sta_mode && wifi_ap_active.load() &&
            !WifiConfigurationAp::GetInstance().ConnectToWifi(ssid->valuestring, password->valuestring)) {
            ESP_LOGW(TAG, "Serial Wi-Fi validation failed for %s", ssid->valuestring);
            fail(501, "wifi_connect_failed");
            return;
        }

        nvs_handle_t config_nvs;
        if (nvs_open("wifi", NVS_READWRITE, &config_nvs) != ESP_OK) {
            fail(500, "internal_error");
            return;
        }
        if (domain) nvs_set_i32(config_nvs, "ros_domain_id", domain->valueint);
        if (agent_ip) nvs_set_str(config_nvs, "agent_ip", agent_ip->valuestring);
        if (ap_agent_ip) nvs_set_str(config_nvs, "ap_agent_ip", ap_agent_ip->valuestring);
        if (agent_port_item) nvs_set_u16(config_nvs, "agent_port", (uint16_t)agent_port_item->valueint);
        if (ip_address) nvs_set_str(config_nvs, "ap_ip", ip_address->valuestring);
        if (hostname) nvs_set_str(config_nvs, "hostname", hostname->valuestring);
        if (baudrate) {
            const uint32_t new_baud = static_cast<uint32_t>(baudrate->valueint);
            nvs_set_u32(config_nvs, "uart_baud", new_baud);
            if (uart_set_baudrate(CONTROL_UART, new_baud) == ESP_OK) {
                // Record the applied value so the poller does not switch again.
                // 记录已生效的值，避免轮询再次切换。
                current_uart_baud = new_baud;
            }
        }
        if (ap_mode) {
            nvs_set_str(config_nvs, "wifi_mode", "ap");
            if (ssid) nvs_set_str(config_nvs, "ap_ssid", ssid->valuestring);
            if (password) nvs_set_str(config_nvs, "ap_password", password->valuestring);
        } else if (sta_mode) {
            nvs_set_str(config_nvs, "wifi_mode", "sta");
        }
        const esp_err_t commit_err = nvs_commit(config_nvs);
        nvs_close(config_nvs);
        if (commit_err != ESP_OK) {
            fail(500, "internal_error");
            return;
        }
        if (sta_mode) {
            WifiConfigurationAp::GetInstance().Save(ssid->valuestring, password->valuestring);
        }
        // A successful serial configuration forwards the network once; the normal boot
        // path stays silent so a board without a vision module pays nothing.
        // 串口配置成功后只转发一次；正常开机保持静默，未接视觉模块的机器不会付出代价。
        if (ap_mode) {
            // The module can only join a hotspot that is already up, so the forward is left
            // owed whenever this command changes the hotspot itself or the hotspot is not
            // running yet; both cases are paid once the hotspot comes up.
            // 模块只能加入已在运行的热点，因此只要该指令改动了热点本身、或热点尚未运行，
            // 就把这次转发记为待发，等热点启动后再补发。
            if (ssid != nullptr || password != nullptr || !wifi_ap_active.load()) {
                mark_vision_forward_pending();
            } else {
                forward_network_to_vision(
                    load_ap_ssid(), load_ap_password(),
                    ap_agent_ip != nullptr ? std::string(ap_agent_ip->valuestring)
                                            : load_ap_agent_ip());
            }
        } else if (sta_mode) {
            forward_network_to_vision(std::string(ssid->valuestring),
                                      std::string(password->valuestring),
                                      std::string(agent_ip->valuestring));
        }

        if (uart_mode) {
            requested_transport.store(MicroRosTransportMode::USB_CDC);
            save_transport_mode(MicroRosTransportMode::USB_CDC);
        } else {
            requested_transport.store(MicroRosTransportMode::WIFI);
            save_transport_mode(MicroRosTransportMode::WIFI);
        }
        // Covers both settings written above: the Wi-Fi mode and the channel.
        // 覆盖上面写入的两项设置：Wi-Fi 模式与传输通道。
        acknowledge_mode_switch();

        cJSON_Delete(response);
        cJSON_Delete(data);
        cJSON_Delete(request);
        // 局域网模式已完成一次真实关联，凭据有效；按文档以 connecting 应答。
        // / LAN mode has completed a real association and the credentials are valid, so answer with connecting.
        uart_send_json(protocol_response(0, sta_mode ? "connecting" : "ok"));
    } else if (strcmp(command, "get_camera") == 0) {
        // One query returns every value the camera can report.
        // 一次查询返回摄像头能回报的全部信息。
        RobotCameraInfo camera = {};
        if (!robot_hardware_camera_query(&camera)) {
            cJSON_Delete(response);
            cJSON_Delete(data);
            cJSON_Delete(request);
            uart_send_json(protocol_response(500, "camera_unavailable"));
            return;
        }
        cJSON_AddNumberToObject(data, "state", camera.state);
        cJSON_AddStringToObject(data, "sta_ssid", camera.sta_ssid);
        cJSON_AddStringToObject(data, "current_ip", camera.current_ip);
        cJSON_AddStringToObject(data, "version", camera.version);
        cJSON_AddStringToObject(data, "ros_ip", camera.ros_ip);
        cJSON_AddNumberToObject(data, "ros_id", camera.ros_id);
        cJSON_AddNumberToObject(data, "ros_port", camera.ros_port);
        cJSON_AddNumberToObject(data, "ros_connect", camera.ros_connect);
        cJSON_AddNumberToObject(data, "cam_quality", camera.cam_quality);
    } else if (strcmp(command, "scan_wifi") == 0) {
        cJSON *aps = cJSON_AddArrayToObject(data, "aps");
        for (const auto &ap : WifiConfigurationAp::GetInstance().GetAccessPoints()) {
            cJSON *item = cJSON_CreateObject();
            cJSON_AddStringToObject(item, "ssid", reinterpret_cast<const char *>(ap.ssid));
            cJSON_AddNumberToObject(item, "rssi", ap.rssi);
            cJSON_AddNumberToObject(item, "authmode", ap.authmode);
            cJSON_AddItemToArray(aps, item);
        }
    } else if (strcmp(command, "get_config") == 0) {
        // 按当前模式返回对应的配置明细。 / Report the settings that belong to the active mode.
        if (requested_transport.load() == MicroRosTransportMode::USB_CDC) {
            cJSON_AddStringToObject(data, "mode", "UART");
            cJSON_AddNumberToObject(data, "baudrate", load_uart_baud_rate());
            cJSON_AddNumberToObject(data, "ros_domain_id", load_ros_domain_id());
        } else if (is_ap_mode()) {
            cJSON_AddStringToObject(data, "mode", "AP");
            cJSON_AddStringToObject(data, "ssid", WifiConfigurationAp::GetInstance().GetSsid().c_str());
            cJSON_AddStringToObject(data, "password", load_ap_password().c_str());
            cJSON_AddNumberToObject(data, "port", load_agent_port());
            cJSON_AddNumberToObject(data, "ros_domain_id", load_ros_domain_id());
            cJSON_AddStringToObject(data, "ip_address", load_ap_ip_address().c_str());
            cJSON_AddStringToObject(data, "ap_agent_ip", load_ap_agent_ip().c_str());
        } else {
            // 保存的凭据按顺序排列，首项即为默认网络。 / Saved credentials are ordered, and the first entry is the default network.
            const auto &saved_networks = SsidManager::GetInstance().GetSsidList();
            cJSON_AddStringToObject(data, "mode", "STA");
            cJSON_AddStringToObject(data, "ssid",
                                    saved_networks.empty() ? "" : saved_networks.front().ssid.c_str());
            cJSON_AddStringToObject(data, "password",
                                    saved_networks.empty() ? "" : saved_networks.front().password.c_str());
            cJSON_AddStringToObject(data, "agent_ip", load_agent_ip().c_str());
            cJSON_AddNumberToObject(data, "agent_port", load_agent_port());
            cJSON_AddNumberToObject(data, "ros_domain_id", load_ros_domain_id());
            cJSON_AddStringToObject(data, "ip_address", WifiStation::GetInstance().GetIpAddress().c_str());
            cJSON_AddStringToObject(data, "hostname", load_sta_hostname().c_str());
        }
    } else if (strcmp(command, "reboot") == 0) {
        if (!request_safe_shutdown()) {
            cJSON_Delete(response); cJSON_Delete(data); cJSON_Delete(request);
            uart_send_json(protocol_response(500, "hardware_stop_failed"));
            return;
        }
        cJSON_ReplaceItemInObject(response, "msg", cJSON_CreateString("rebooting"));
        uart_send_json(response); cJSON_Delete(data); cJSON_Delete(request);
        vTaskDelay(pdMS_TO_TICKS(200));
        esp_restart();
        return;
    } else if (strcmp(command, "factory_reset") == 0) {
        if (!request_safe_shutdown()) {
            cJSON_Delete(response); cJSON_Delete(data); cJSON_Delete(request);
            uart_send_json(protocol_response(500, "hardware_stop_failed"));
            return;
        }
        nvs_flash_erase();
        cJSON_ReplaceItemInObject(response, "msg", cJSON_CreateString("reset_success"));
        uart_send_json(response); cJSON_Delete(data); cJSON_Delete(request);
        vTaskDelay(pdMS_TO_TICKS(200));
        esp_restart();
        return;
    } else {
        cJSON_Delete(response); cJSON_Delete(data); cJSON_Delete(request);
        uart_send_json(protocol_response(401, "invalid_command"));
        return;
    }
    cJSON_AddItemToObject(response, "data", data);
    uart_send_json(response);
    cJSON_Delete(request);
}

static void uart_control_task(void *)
{
    uint8_t byte = 0;
    char command[1024] = {0};
    size_t length = 0;
    int poll_ticks = 0;
    while (true) {
        int count = uart_read_bytes(CONTROL_UART, &byte, 1, pdMS_TO_TICKS(100));
        // Wake every 100 ms and sync web-managed UART settings about once a second.
        // 本任务每 100 ms 唤醒，并约每秒同步一次网页管理的 UART 设置。
        if (++poll_ticks >= 10) {
            poll_ticks = 0;
            sync_uart_log_from_nvs();
            // The web page switches the mode by writing NVS only, without sending a
            // UART command, so the switch is acknowledged from this poll.
            // 网页只写 NVS 切换模式、不发 UART 指令，因此在这里确认该切换。
            acknowledge_mode_switch();
            if (sync_uart_baud_from_nvs()) {
                // Drop bytes buffered at the old baud rate together with the partial frame.
                // 丢弃旧波特率下缓存的字节及未完成帧。
                uart_flush_input(CONTROL_UART);
                length = 0;
            }
        }
        if (count <= 0) continue;
        if (byte == '\r' || byte == '\n' || byte == '\0') {
            if (length == 0) continue;
            command[length] = '\0';
            if (command[0] == '{') handle_protocol_request(command);
            else handle_legacy_uart_command(command);
            length = 0;
        } else if (length + 1 < sizeof(command) && byte >= 0x20) {
            command[length++] = static_cast<char>(byte);
        } else if (length + 1 >= sizeof(command)) {
            length = 0;
        }
    }
}

static uint32_t load_uart_baud_rate()
{
    nvs_handle_t handle;
    uint32_t baud_rate = 115200;
    if (nvs_open("wifi", NVS_READONLY, &handle) == ESP_OK) {
        uint32_t saved_baud = 0;
        if (nvs_get_u32(handle, "uart_baud", &saved_baud) == ESP_OK && saved_baud > 0) {
            baud_rate = saved_baud;
        }
        nvs_close(handle);
    }
    return baud_rate;
}

static void init_control_uart()
{
    const uint32_t baud_rate = load_uart_baud_rate();
    uart_config_t config = {};
    config.baud_rate = static_cast<int>(baud_rate);
    config.data_bits = UART_DATA_8_BITS;
    config.parity = UART_PARITY_DISABLE;
    config.stop_bits = UART_STOP_BITS_1;
    config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    config.source_clk = UART_SCLK_DEFAULT;
    esp_err_t install_result = uart_driver_install(CONTROL_UART, 2048, 0, 0, nullptr, 0);
    if (install_result != ESP_OK && install_result != ESP_ERR_INVALID_STATE) {
        ESP_ERROR_CHECK(install_result);
    }
    ESP_ERROR_CHECK(uart_param_config(CONTROL_UART, &config));
    ESP_ERROR_CHECK(uart_set_pin(CONTROL_UART, CONTROL_UART_TX, CONTROL_UART_RX,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    current_uart_baud = baud_rate;
    ESP_LOGI(TAG, "UART0 control ready: TX=GPIO43 RX=GPIO44 %u 8N1", (unsigned)baud_rate);
}


static void log_rcl_cleanup_error(const char *operation, rcl_ret_t result)
{
    if (result != RCL_RET_OK) {
        ESP_LOGW(TAG, "%s failed during micro-ROS cleanup: %d",
                 operation, static_cast<int>(result));
    }
}

static int32_t load_ros_domain_id()
{
    nvs_handle_t handle;
    int32_t domain_id = 0;
    if (nvs_open("wifi", NVS_READONLY, &handle) == ESP_OK) {
        nvs_get_i32(handle, "ros_domain_id", &domain_id);
        nvs_close(handle);
    }
    if (domain_id < 0 || domain_id > 232) {
        domain_id = 0;
    }
    return domain_id;
}

static std::string load_agent_ip()
{
    nvs_handle_t handle;
    char ip_buf[64] = {0};
    size_t ip_len = sizeof(ip_buf);
    if (nvs_open("wifi", NVS_READONLY, &handle) == ESP_OK) {
        if (nvs_get_str(handle, "agent_ip", ip_buf, &ip_len) == ESP_OK && strlen(ip_buf) > 0) {
            nvs_close(handle);
            return std::string(ip_buf);
        }
        nvs_close(handle);
    }
    return std::string(CONFIG_MICRO_ROS_AGENT_IP);
}

/** Check a dotted-quad IPv4 literal (校验点分十进制 IPv4 字面量). */
static bool is_valid_ipv4(const char *text)
{
    if (text == nullptr) {
        return false;
    }
    const char *cursor = text;
    int octets = 0;
    while (*cursor != '\0' && octets < 4) {
        int value = 0;
        int digits = 0;
        while (*cursor >= '0' && *cursor <= '9' && digits < 3) {
            value = value * 10 + (*cursor - '0');
            ++cursor;
            ++digits;
        }
        if (digits == 0 || value > 255) {
            return false;
        }
        ++octets;
        if (*cursor == '.') {
            ++cursor;
            continue;
        }
        break;
    }
    return octets == 4 && *cursor == '\0';
}

static std::string load_ap_agent_ip()
{
    nvs_handle_t handle;
    char ip_buf[64] = {0};
    size_t ip_len = sizeof(ip_buf);
    if (nvs_open("wifi", NVS_READONLY, &handle) == ESP_OK) {
        const bool stored = nvs_get_str(handle, "ap_agent_ip", ip_buf, &ip_len) == ESP_OK;
        nvs_close(handle);
        // Fall back to the hotspot default when nothing valid is stored.
        // 没有存有效值时回退到热点默认地址。
        if (stored && is_valid_ipv4(ip_buf)) {
            return std::string(ip_buf);
        }
    }
    return std::string(AP_MODE_DEFAULT_AGENT_IP);
}

/** Read the configured hotspot password, defaulting to hiwonder when unset (读取配置的热点密码，未配置时为 hiwonder). */
static std::string load_ap_password()
{
    nvs_handle_t handle;
    char password[64] = {0};
    size_t password_len = sizeof(password);
    if (nvs_open("wifi", NVS_READONLY, &handle) == ESP_OK) {
        const bool stored = nvs_get_str(handle, "ap_password", password, &password_len) == ESP_OK;
        nvs_close(handle);
        if (stored) {
            return std::string(password);
        }
    }
    return std::string("hiwonder");
}

/** Read the configured hotspot gateway address, defaulting to 192.168.149.1 (读取配置的热点网关地址，未配置时为 192.168.149.1). */
static std::string load_ap_ip_address()
{
    nvs_handle_t handle;
    char ip_buf[64] = {0};
    size_t ip_len = sizeof(ip_buf);
    if (nvs_open("wifi", NVS_READONLY, &handle) == ESP_OK) {
        const bool stored = nvs_get_str(handle, "ap_ip", ip_buf, &ip_len) == ESP_OK;
        nvs_close(handle);
        if (stored && is_valid_ipv4(ip_buf)) {
            return std::string(ip_buf);
        }
    }
    return std::string("192.168.149.1");
}

/**
 * Read the hotspot name this device uses, whether or not the portal is running.
 *
 * 读取本机使用的热点名，无论配网页面是否已运行。
 *
 * @return Stored hotspot name, or the MAC-derived name the portal uses
 *         (已保存的热点名，或配网页面使用的按 MAC 推导的名称)
 */
static std::string load_ap_ssid()
{
    nvs_handle_t handle;
    char ssid[64] = {0};
    size_t ssid_len = sizeof(ssid);
    if (nvs_open("wifi", NVS_READONLY, &handle) == ESP_OK) {
        const bool stored = nvs_get_str(handle, "ap_ssid", ssid, &ssid_len) == ESP_OK;
        nvs_close(handle);
        if (stored && ssid[0] != '\0') {
            return std::string(ssid);
        }
    }
    // No custom name is stored, so the access point names itself after the MAC address.
    // 未保存自定义名称，热点按 MAC 地址自行命名。
    return WifiConfigurationAp::GetInstance().GetSsid();
}

/** Read the configured DHCP hostname for the station interface (读取配置的 STA DHCP 主机名). */
static std::string load_sta_hostname()
{
    nvs_handle_t handle;
    char hostname[64] = {0};
    size_t hostname_len = sizeof(hostname);
    if (nvs_open("wifi", NVS_READONLY, &handle) == ESP_OK) {
        const bool stored = nvs_get_str(handle, "hostname", hostname, &hostname_len) == ESP_OK;
        nvs_close(handle);
        if (stored) {
            return std::string(hostname);
        }
    }
    return std::string();
}

// Apply the DHCP hostname before the station asks for an address.
// 在 STA 请求地址前应用 DHCP 主机名。
static void apply_sta_hostname()
{
    const std::string hostname = load_sta_hostname();
    if (hostname.empty()) {
        return;
    }
    esp_netif_t *sta_netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (sta_netif == nullptr) {
        ESP_LOGW(TAG, "Station interface unavailable; hostname %s was not applied", hostname.c_str());
        return;
    }
    if (esp_netif_set_hostname(sta_netif, hostname.c_str()) != ESP_OK) {
        ESP_LOGW(TAG, "Failed to apply DHCP hostname %s", hostname.c_str());
    }
}

static uint16_t load_agent_port()
{
    uint16_t port = static_cast<uint16_t>(strtoul(CONFIG_MICRO_ROS_AGENT_PORT, nullptr, 10));
    if (port == 0) {
        port = 8888;
    }
    nvs_handle_t handle;
    if (nvs_open("wifi", NVS_READONLY, &handle) == ESP_OK) {
        uint16_t saved_port = 0;
        if (nvs_get_u16(handle, "agent_port", &saved_port) == ESP_OK && saved_port > 0) {
            port = saved_port;
        }
        nvs_close(handle);
    }
    return port;
}

static bool is_ap_mode()
{
    char mode_buf[8] = "ap";
    size_t mode_len = sizeof(mode_buf);
    nvs_handle_t handle;
    if (nvs_open("wifi", NVS_READONLY, &handle) == ESP_OK) {
        if (nvs_get_str(handle, "wifi_mode", mode_buf, &mode_len) != ESP_OK) {
            strcpy(mode_buf, "ap");
        }
        nvs_close(handle);
    }
    return strcmp(mode_buf, "ap") == 0;
}

/**
 * Forward one applied network to the vision module.
 *
 * 把一份刚生效的网络信息转发给视觉模块。
 *
 * Only a configuration action reaches this function, so no snapshot comparison remains:
 * every call writes the credentials and the ROS agent parameters again.
 * 只有配置动作会走到这里，因此不再比较快照：每次调用都重新写入凭据与 ROS agent 参数。
 *
 * @param ssid SSID the module must join, empty to leave the module credentials untouched
 *             (模块需要加入的 SSID，为空时不动模块的凭据)
 * @param password Password of that network (该网络的密码)
 * @param agent_ip Agent address the module must reach, empty to skip the agent parameters
 *                 (模块需要连上的 agent 地址，为空时跳过 agent 参数)
 */
static void forward_network_to_vision(const std::string &ssid, const std::string &password,
                                      const std::string &agent_ip)
{
    // Every parameter is written first and the module is told to associate only after all
    // of them are in place, so it never starts connecting with a half-written set.
    // 先写完全部参数，全部到位后才让模块开始联网，避免它带着不完整的参数去连接。
    // Failures are logged by the hardware layer, which knows whether the module answered.
    // 失败由硬件层记录，只有它知道模块是否有应答。
    if (!agent_ip.empty()) {
        (void)robot_hardware_camera_set_ros_params(agent_ip.c_str(), load_agent_port(),
                                                   load_ros_domain_id());
    }
    if (ssid.empty()) {
        return;
    }
    if (!robot_hardware_vision_send_credentials(ssid.c_str(), password.c_str())) {
        return;
    }
    (void)robot_hardware_vision_connect();
}

/**
 * Resolve the agent address of an applied network and forward it to the vision module.
 *
 * 补全刚生效网络的 Agent 地址并转发给视觉模块。
 *
 * A configuration action reports only what it saved, and an empty agent address means
 * "unchanged", so the address effective for the stored mode is filled in here.
 * 配网动作只上报它自己保存了什么，Agent 地址为空表示未改动，此处补上存储模式下真正生效
 * 的地址。
 *
 * @param ssid SSID that is now stored (已保存的 SSID)
 * @param password Password of that network (该网络的密码)
 * @param agent_ip Agent address reported by the caller, empty when unchanged
 *                 (调用方上报的 Agent 地址，未改动时为空)
 */
static void forward_applied_network(const std::string &ssid, const std::string &password,
                                    const std::string &agent_ip)
{
    if (ssid.empty()) {
        return;
    }
    const std::string effective_agent_ip =
        !agent_ip.empty() ? agent_ip : (is_ap_mode() ? load_ap_agent_ip() : load_agent_ip());
    forward_network_to_vision(ssid, password, effective_agent_ip);
}

static bool connect_to_saved_wifi()
{
    if (wifi_initialized.load()) {
        return WifiStation::GetInstance().WaitForConnected(1000);
    }
    if (SsidManager::GetInstance().GetSsidList().empty()) {
        return false;
    }

    auto &station = WifiStation::GetInstance();
    station.Start();
    apply_sta_hostname();
    if (station.WaitForConnected(60000)) {
        ESP_LOGI(TAG, "Wi-Fi connected: %s (%s)", station.GetSsid().c_str(),
                 station.GetIpAddress().c_str());
        wifi_initialized.store(true);
        wifi_ap_active.store(false);
        // The discovery service must answer in STA mode too, so the app can find the robot
        // on the local network; the running flag keeps it from starting twice.
        // 发现服务在 STA 模式下同样必须应答，App 才能在局域网里找到机器人；运行标志保证
        // 不会重复启动。
        WifiConfigurationAp::GetInstance().StartDiscoveryServer();
        // 9090 回显服务在 STA 模式下同样需要存在，运行标志保证不会重复启动。
        // / The port-9090 echo service must exist in STA mode too; the running flag keeps
        // it from starting twice.
        WifiConfigurationAp::GetInstance().StartEchoServer();
        return true;
    }

    ESP_LOGW(TAG, "Saved Wi-Fi did not connect within 60 seconds; entering configuration AP");
    station.Stop();
    return false;
}

static void start_configuration_ap()
{
    auto &ap = WifiConfigurationAp::GetInstance();
    ap.SetSsidPrefix(std::string("HW"));
    ap.SetLanguage(std::string("zh-CN"));
    ap.Start();
    wifi_ap_active.store(true);
    apply_sta_hostname();
    ESP_LOGI(TAG, "Wi-Fi configuration AP: %s, %s",
             ap.GetSsid().c_str(), ap.GetWebServerUrl().c_str());
    // A hotspot change recorded by an earlier configuration action is paid here, because
    // this is the first moment the new credentials are actually in effect.
    // 之前配置动作记下的热点改动在此补发，因为此刻新凭据才真正生效。
    if (consume_vision_forward_pending()) {
        forward_network_to_vision(ap.GetSsid(), load_ap_password(), load_ap_agent_ip());
    }
}

/**
 * Persist the hotspot mode so the next boot serves the configuration AP.
 *
 * 持久化热点模式，使下次启动直接运行配网热点。
 *
 * @return true when the setting reached flash (设置写入 flash 成功时返回 true)
 */
static bool save_ap_mode_setting()
{
    nvs_handle_t handle;
    if (nvs_open("wifi", NVS_READWRITE, &handle) != ESP_OK) {
        ESP_LOGE(TAG, "Cannot open NVS to save AP mode");
        return false;
    }
    const esp_err_t set_result = nvs_set_str(handle, "wifi_mode", "ap");
    const esp_err_t commit_result = set_result == ESP_OK ? nvs_commit(handle) : set_result;
    nvs_close(handle);
    if (commit_result != ESP_OK) {
        ESP_LOGE(TAG, "Cannot persist AP mode: %s", esp_err_to_name(commit_result));
        return false;
    }
    return true;
}

// NVS key marking one hotspot-credential forward that is still owed to the vision module.
// 标记还有一次热点凭据转发未送达视觉模块的 NVS 键。
static constexpr const char *VISION_FORWARD_PENDING_KEY = "vision_pending";

/**
 * Record that the next start owes the vision module one credential forward.
 *
 * 记录下次启动仍需向视觉模块转发一次凭据。
 *
 * A hotspot change only takes effect after a restart, so the forward is deferred instead of
 * sending credentials for a hotspot that is not running yet.
 * 热点改动重启后才生效，因此推迟转发，避免下发一个尚未运行的热点凭据。
 */
static void mark_vision_forward_pending()
{
    nvs_handle_t handle;
    if (nvs_open("wifi", NVS_READWRITE, &handle) != ESP_OK) {
        ESP_LOGE(TAG, "Cannot record the pending vision forward");
        return;
    }
    nvs_set_u8(handle, VISION_FORWARD_PENDING_KEY, 1);
    const esp_err_t commit_result = nvs_commit(handle);
    nvs_close(handle);
    if (commit_result != ESP_OK) {
        ESP_LOGE(TAG, "Cannot persist the pending vision forward: %s",
                 esp_err_to_name(commit_result));
    }
}

/**
 * Take the pending forward flag, clearing it in the same call so it fires only once.
 *
 * 取出待发标志并在同一次调用中清除，使其只触发一次。
 *
 * @return true when one forward is owed (尚欠一次转发时返回 true)
 */
static bool consume_vision_forward_pending()
{
    nvs_handle_t handle;
    if (nvs_open("wifi", NVS_READWRITE, &handle) != ESP_OK) {
        return false;
    }
    uint8_t pending = 0;
    const bool recorded = nvs_get_u8(handle, VISION_FORWARD_PENDING_KEY, &pending) == ESP_OK &&
                          pending != 0;
    if (recorded) {
        nvs_set_u8(handle, VISION_FORWARD_PENDING_KEY, 0);
        nvs_commit(handle);
    }
    nvs_close(handle);
    return recorded;
}

/**
 * Sound one short AT32 buzzer tone as press feedback.
 *
 * 用一声短促的 AT32 蜂鸣作为按键反馈。
 *
 * The tone is only started here: the AT32 safety task writes the silence once
 * MODE_SWITCH_BEEP_MS has elapsed, so no calling task is blocked by the tone.
 * 此处仅启动音调；MODE_SWITCH_BEEP_MS 到期后由 AT32 安全任务写入静音，
 * 因此不会有调用任务被提示音阻塞。
 */
static void beep_once()
{
    // Press feedback must not depend on the micro-ROS session or the actuator
    // enable gate, otherwise the acknowledgement is silently skipped.
    // 按键反馈不应依赖 micro-ROS 会话或执行器使能状态，否则确认音会被静默跳过。
    if (!robot_hardware_beep_acknowledge(MODE_SWITCH_BEEP_HZ, MODE_SWITCH_BEEP_DUTY,
                                         MODE_SWITCH_BEEP_MS)) {
        ESP_LOGW(TAG, "Buzzer acknowledgement unavailable: AT32 buzzer did not respond");
    }
}

/**
 * Wait for the press tone to be silenced, with an upper bound.
 *
 * 有界等待按键提示音完成静音。
 *
 * @param timeout_ms Maximum wait in milliseconds (最长等待时间，单位毫秒)
 * @return true when no tone is waiting for its silence (提示音已静音时返回 true)
 */
static bool wait_for_beep_silence(int timeout_ms)
{
    const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);
    while (robot_hardware_beep_pending()) {
        if (static_cast<int32_t>(xTaskGetTickCount() - deadline) >= 0) {
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(MODE_SWITCH_BEEP_POLL_MS));
    }
    return true;
}

/**
 * Sound one tone and force every motor target to zero once start-up finished.
 *
 * 启动完成时鸣响一声，并把四路电机目标全部写成零。
 *
 * This runs after the boot instead of before a restart, so a failed AT32 exchange can
 * no longer block the mode switch. Both steps are best effort: a missing AT32 only
 * produces a warning.
 * 该动作放在启动之后而不是重启之前，因此 AT32 交互失败不会再挡住模式切换。两步都是
 * 尽力而为：AT32 没有应答时只产生一条告警。
 */
static void signal_startup_ready()
{
    // 先写零速，让电机在任何提示音之前就处于停止状态。
    // / Write the zero targets first, so the motors are stopped before the tone.
    const int16_t zero_rpm_x10[4] = {0, 0, 0, 0};
    if (!robot_hardware_write_motor_targets(zero_rpm_x10)) {
        ESP_LOGW(TAG, "Start-up could not write zero motor targets");
    }
    if (!robot_hardware_beep_acknowledge(MODE_SWITCH_BEEP_HZ, MODE_SWITCH_BEEP_DUTY,
                                         MODE_SWITCH_BEEP_MS)) {
        ESP_LOGW(TAG, "Start-up tone unavailable: AT32 buzzer did not respond");
    } else {
        ESP_LOGI(TAG, "Start-up ready: motors set to zero and ready tone played");
    }
}

/**
 * Read the effective run mode as packed bits.
 *
 * 以标志位形式读取当前生效的运行模式。
 *
 * @return MODE_FLAG_* bits of the persisted transport and Wi-Fi mode
 *         (持久化传输通道与 Wi-Fi 模式对应的 MODE_FLAG_* 位)
 */
static uint8_t load_mode_flags()
{
    uint8_t flags = 0;
    if (is_ap_mode()) {
        flags |= MODE_FLAG_AP;
    }
    if (load_transport_mode() == MicroRosTransportMode::USB_CDC) {
        flags |= MODE_FLAG_USB_CDC;
    }
    return flags;
}

// Flags of the mode already acknowledged during this run; they keep an unwritable
// NVS record from repeating the tone on every poll.
// 本次运行中已确认的模式标志位，避免 NVS 记录写不进去时每次轮询都重复提示。
static uint8_t session_acknowledged_flags = MODE_FLAGS_UNKNOWN;

/**
 * Read the bits of the mode already acknowledged with a tone.
 *
 * 读取已用提示音确认过的模式标志位。
 *
 * @return stored bits, or MODE_FLAGS_UNKNOWN while no mode was acknowledged yet
 *         (已保存的标志位；还没有确认过任何模式时返回 MODE_FLAGS_UNKNOWN)
 */
static uint8_t load_acknowledged_mode_flags()
{
    uint8_t value = MODE_FLAGS_UNKNOWN;
    nvs_handle_t handle;
    if (nvs_open("wifi", NVS_READONLY, &handle) == ESP_OK) {
        nvs_get_u8(handle, "mode_ack", &value);
        nvs_close(handle);
    }
    return value;
}

/**
 * Record the bits of the mode treated as acknowledged.
 *
 * 记录被视作已确认的模式标志位。
 *
 * @param flags Packed mode bits to record (要记录的模式标志位)
 */
static void save_acknowledged_mode_flags(uint8_t flags)
{
    session_acknowledged_flags = flags;
    nvs_handle_t handle;
    if (nvs_open("wifi", NVS_READWRITE, &handle) != ESP_OK) {
        ESP_LOGE(TAG, "Cannot open NVS to record the acknowledged mode");
        return;
    }
    nvs_set_u8(handle, "mode_ack", flags);
    nvs_commit(handle);
    nvs_close(handle);
}

/**
 * Sound one short tone when the effective mode changed since the last acknowledgement.
 *
 * 生效模式与上次确认的模式不同时蜂鸣一声。
 *
 * @return true when the tone was played (实际发声时返回 true)
 */
static bool acknowledge_mode_switch()
{
    const uint8_t flags = load_mode_flags();
    const uint8_t acknowledged = load_acknowledged_mode_flags();
    // Nothing is acknowledged yet on the first start after a flash, so the current
    // mode only becomes the new baseline.
    // 刷机后的首次启动尚未确认过任何模式，当前模式仅作为新的基准记录。
    const bool first_acknowledgement =
        acknowledged == MODE_FLAGS_UNKNOWN && session_acknowledged_flags == MODE_FLAGS_UNKNOWN;
    if (!first_acknowledgement &&
        (flags == session_acknowledged_flags || flags == acknowledged)) {
        return false;
    }
    // Record before sounding: a restart right after the tone must not repeat it
    // at the next boot.
    // 先记录再发声：紧接着触发的重启不会在下次启动时重复提示。
    save_acknowledged_mode_flags(flags);
    if (first_acknowledgement) {
        return false;
    }
    // Repaint the indicator in the same instant as the tone, so the new colour and
    // the acknowledgement cannot drift apart by a whole refresh period.
    // 让指示灯与提示音在同一时刻重绘，避免新颜色与确认音相差整个刷新周期。
    refresh_mode_led();
    beep_once();
    return true;
}

/**
 * Mark the current mode as acknowledged without any tone.
 *
 * 静默把当前模式标记为已确认。
 */
static void remember_mode_switch()
{
    save_acknowledged_mode_flags(load_mode_flags());
}

/**
 * Switch to the hotspot mode and restart into it after the long press.
 *
 * 长按后切换到热点模式，并在确认安全后重启进入该模式。
 */
static void handle_boot_long_press()
{
    ESP_LOGI(TAG, "BOOT long press detected; switching to AP mode");
    // The saved mode also applies when the restart below is cancelled.
    // 即使下面的重启被取消，已保存的模式也会在下次启动生效。
    const bool saved = save_ap_mode_setting();
    beep_once();
    if (!saved) {
        return;
    }
    // A USB CDC boot skips the whole Wi-Fi start-up path, so persisting only the
    // AP mode would restart straight back into CDC: no hotspot and a stuck blue LED.
    // 只写热点模式是不够的：CDC 启动会整段跳过 Wi-Fi 初始化，重启后会回到 CDC，
    // 结果既没有热点，指示灯也一直停在蓝色。
    save_transport_mode(MicroRosTransportMode::WIFI);
    requested_transport.store(MicroRosTransportMode::WIFI);
    // The new colour has to appear while the press tone is still sounding, so it is
    // repainted here rather than after the reboot.
    // 新颜色必须在该提示音仍在响时出现，因此在此重绘而不是等到重启之后。
    refresh_mode_led();
    // The press already sounded its own tone, so only the new mode is recorded
    // here to keep the poller from repeating it.
    // 本次长按已经发声，这里只记录新模式，避免轮询重复提示。
    remember_mode_switch();
    // The shutdown below writes the buzzer silence itself, so the tone has to end
    // first; otherwise the press feedback would be cut short.
    // 下面的安全停机会自行写入蜂鸣器静音，因此提示音必须先播完，
    // 否则按键反馈音会被提前打断。
    if (!wait_for_beep_silence(MODE_SWITCH_BEEP_WAIT_MS)) {
        ESP_LOGW(TAG, "Buzzer acknowledgement is still active; restarting anyway");
    }
    // 长按切模式必须始终能重启：AT32 零输出确认失败时只告警，不取消重启。
    // / The long press must always reach the restart: a failed AT32 zero-output
    // confirmation only warns here instead of cancelling the switch.
    (void)request_safe_shutdown(false);
    esp_restart();
}

/**
 * Poll the BOOT button and act once for every long press.
 *
 * 轮询 BOOT 按键，每次长按只处理一次。
 *
 * @param argument Unused FreeRTOS task argument (未使用的 FreeRTOS 任务参数)
 */
static void boot_button_task(void *argument)
{
    (void)argument;
    gpio_config_t button_config = {};
    button_config.pin_bit_mask = 1ULL << BOOT_BUTTON_GPIO;
    button_config.mode = GPIO_MODE_INPUT;
    button_config.pull_up_en = GPIO_PULLUP_ENABLE;
    button_config.pull_down_en = GPIO_PULLDOWN_DISABLE;
    button_config.intr_type = GPIO_INTR_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&button_config));

    TickType_t pressed_since = 0;
    bool handled = false;
    while (true) {
        if (gpio_get_level(BOOT_BUTTON_GPIO) == 0) {
            const TickType_t now = xTaskGetTickCount();
            if (pressed_since == 0) {
                pressed_since = now;
            } else if (!handled &&
                       (now - pressed_since) >= pdMS_TO_TICKS(BOOT_LONG_PRESS_MS)) {
                // Fire once per press so holding the button cannot restart repeatedly.
                // 每次按住只触发一次，避免持续长按反复重启。
                handled = true;
                handle_boot_long_press();
            }
        } else {
            pressed_since = 0;
            handled = false;
        }
        vTaskDelay(pdMS_TO_TICKS(BOOT_POLL_INTERVAL_MS));
    }
}

/**
 * Repaint the mode indicator without waiting for the next periodic tick.
 *
 * 无需等待下一次周期节拍即可重绘模式指示灯。
 *
 * A mode switch wakes the indicator task so the new colour appears together with
 * the acknowledgement tone.
 * 模式切换会唤醒指示灯任务，使新颜色与确认提示音同时出现。
 */
static void refresh_mode_led()
{
    if (status_led_task_handle != nullptr) {
        xTaskNotifyGive(status_led_task_handle);
    }
}

/**
 * Show the running mode on the onboard LED: hotspot red, LAN green, CDC blue.
 *
 * 用板载指示灯显示运行模式：热点红、局域网绿、CDC 蓝。
 *
 * @param argument Unused FreeRTOS task argument (未使用的 FreeRTOS 任务参数)
 */
static void status_led_task(void *argument)
{
    (void)argument;
    uint8_t shown_red = 0;
    uint8_t shown_green = 0;
    uint8_t shown_blue = 0;
    bool shown_valid = false;
    while (true) {
        uint8_t red = 0;
        uint8_t green = 0;
        uint8_t blue = 0;
        // The persisted mode fixes the colour of the first frame and also covers a
        // hotspot that has not reported itself up yet.
        // 持久化模式决定首帧颜色，也覆盖热点尚未报告就绪的阶段。
        if (requested_transport.load() == MicroRosTransportMode::USB_CDC) {
            blue = MODE_LED_BRIGHTNESS;
        } else if (wifi_ap_active.load() || is_ap_mode()) {
            red = MODE_LED_BRIGHTNESS;
        } else {
            green = MODE_LED_BRIGHTNESS;
        }
        if (!shown_valid || red != shown_red || green != shown_green || blue != shown_blue) {
            status_led_set_rgb(red, green, blue);
            shown_red = red;
            shown_green = green;
            shown_blue = blue;
            shown_valid = true;
        }
        // Sleep until the next validation tick or until a mode switch wakes this task.
        // 睡眠到下一次校验节拍，或被模式切换唤醒。
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(MODE_LED_REFRESH_MS));
    }
}

/**
 * Keep the robot node connected while allowing transport settings to change at runtime.
 *
 * 保持机器人节点连接，并允许传输配置在运行时切换。
 *
 * @param argument Unused FreeRTOS task argument (未使用的 FreeRTOS 任务参数)
 */
static void micro_ros_task(void *argument)
{
    (void)argument;
    rcl_allocator_t allocator = rcl_get_default_allocator();

    while (!system_shutdown_requested.load()) {
        // Re-read the persisted transport on every pass: the web page switches it
        // without a UART command, and a session that never comes up must still
        // adopt the new mode instead of waiting for the next boot.
        // 每轮重新读取持久化传输模式：网页切换不会发串口指令，尚未建立会话时也必须生效。
        requested_transport.store(load_transport_mode());
        const size_t domain_id = static_cast<size_t>(load_ros_domain_id());
        const std::string loaded_agent_ip = load_agent_ip();
        const std::string loaded_ap_agent_ip = load_ap_agent_ip();
        const uint16_t loaded_agent_port = load_agent_port();
        const MicroRosTransportMode active_transport = requested_transport.load();
        const bool configured_ap_mode = is_ap_mode();

        if (active_transport == MicroRosTransportMode::WIFI && !wifi_initialized.load()) {
            if (configured_ap_mode) {
                start_configuration_ap();
                wifi_initialized.store(true);
            } else if (!connect_to_saved_wifi()) {
                start_configuration_ap();
                wifi_initialized.store(true);
            }
        }
        const bool active_ap_mode =
            active_transport == MicroRosTransportMode::WIFI && wifi_ap_active.load();
        const char *agent_ip =
            active_ap_mode ? loaded_ap_agent_ip.c_str() : loaded_agent_ip.c_str();

        // The sensor I2C bus uses dedicated pins, so it runs in every transport mode.
        // 传感器 I2C 总线使用独立引脚，因此在所有传输模式下都启用。
        if (!robot_hardware_prepare()) {
            ESP_LOGW(TAG, "AT32 outputs remain locked while the safety task retries shutdown");
        }

        // Register the custom transport before init options snapshot its callbacks.
        // 在 init options 获取回调快照前注册自定义传输。
        if (!configure_micro_ros_transport(active_transport, agent_ip, loaded_agent_port)) {
            ESP_LOGE(TAG, "Cannot configure micro-ROS transport: %s",
                     micro_ros_transport_mode_name(active_transport));
            robot_hardware_make_safe();
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
        rcl_ret_t rc = rcl_init_options_init(&init_options, allocator);
        if (rc != RCL_RET_OK) {
            ESP_LOGE(TAG, "Cannot initialize micro-ROS options: %d", static_cast<int>(rc));
            robot_hardware_make_safe();
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        rc = rcl_init_options_set_domain_id(&init_options, domain_id);
        if (rc != RCL_RET_OK) {
            ESP_LOGE(TAG, "Cannot set ROS domain ID: %d", static_cast<int>(rc));
            log_rcl_cleanup_error("rcl_init_options_fini", rcl_init_options_fini(&init_options));
            robot_hardware_make_safe();
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        rclc_support_t support = {};
        rc = rclc_support_init_with_options(
            &support, 0, nullptr, &init_options, &allocator);
        if (rc != RCL_RET_OK) {
            ESP_LOGW(TAG, "micro-ROS session not established (%d); retrying in 1s",
                     static_cast<int>(rc));
            log_rcl_cleanup_error("rcl_init_options_fini", rcl_init_options_fini(&init_options));
            robot_hardware_make_safe();
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        rcl_node_t node = rcl_get_zero_initialized_node();
        rc = rclc_node_init_default(&node, "esp32_robot_controller", "", &support);
        if (rc != RCL_RET_OK || !robot_ros_bridge_init(&node, &support, &allocator)) {
            ESP_LOGE(TAG, "Cannot initialize robot micro-ROS entities: %d", static_cast<int>(rc));
            robot_ros_bridge_make_safe();
            if (rc == RCL_RET_OK) {
                robot_ros_bridge_fini(&node);
                log_rcl_cleanup_error("rcl_node_fini", rcl_node_fini(&node));
            }
            log_rcl_cleanup_error("rclc_support_fini", rclc_support_fini(&support));
            log_rcl_cleanup_error("rcl_init_options_fini", rcl_init_options_fini(&init_options));
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        if (system_shutdown_requested.load()) {
            robot_ros_bridge_fini(&node);
            log_rcl_cleanup_error("rcl_node_fini", rcl_node_fini(&node));
            log_rcl_cleanup_error("rclc_support_fini", rclc_support_fini(&support));
            log_rcl_cleanup_error("rcl_init_options_fini", rcl_init_options_fini(&init_options));
            break;
        }

        robot_hardware_enable_outputs();
        if (system_shutdown_requested.load()) {
            robot_hardware_disable_outputs();
            robot_ros_bridge_fini(&node);
            log_rcl_cleanup_error("rcl_node_fini", rcl_node_fini(&node));
            log_rcl_cleanup_error("rclc_support_fini", rclc_support_fini(&support));
            log_rcl_cleanup_error("rcl_init_options_fini", rcl_init_options_fini(&init_options));
            break;
        }
        if (!robot_hardware_is_ready()) {
            ESP_LOGW(TAG, "ROS is connected, but actuator commands remain safety-locked");
        }

        char agent_port[6];
        snprintf(agent_port, sizeof(agent_port), "%u", static_cast<unsigned>(loaded_agent_port));
        micro_ros_ready.store(true);
        ESP_LOGI(TAG,
                 "Robot micro-ROS node ready: domain=%u transport=%s agent=%s:%s",
                 static_cast<unsigned>(domain_id),
                 micro_ros_transport_mode_name(active_transport), agent_ip, agent_port);

        bool agent_connected = true;
        int64_t last_configuration_check_us = esp_timer_get_time();
        int64_t last_agent_ping_us = last_configuration_check_us;
        int64_t last_actuator_reenable_us = last_configuration_check_us;
        int agent_ping_failures = 0;
        while (!system_shutdown_requested.load() &&
               requested_transport.load() == active_transport) {
            // Poll without blocking: the loop cadence below owns the pacing, so the
            // executor timeout must not add its own (tick-rounded) wait.
            // 非阻塞轮询：节奏由下面的固定周期控制，避免执行器超时再叠加一次等待。
            const rcl_ret_t spin_rc = robot_ros_bridge_spin_some(0);
            if (spin_rc != RCL_RET_OK && spin_rc != RCL_RET_TIMEOUT) {
                ESP_LOGW(TAG, "micro-ROS executor returned %d", static_cast<int>(spin_rc));
            }
            robot_hardware_poll_sensors();
            robot_ros_bridge_poll();

            const int64_t now_us = esp_timer_get_time();
            // Probe faster right after a miss so a short glitch is recovered quickly.
            // 丢包后加快探测节奏，使短暂抖动能被迅速恢复。
            const int64_t ping_interval_us =
                agent_ping_failures == 0 ? AGENT_PING_INTERVAL_US : AGENT_PING_RETRY_US;
            if (now_us - last_agent_ping_us >= ping_interval_us) {
                last_agent_ping_us = now_us;
                if (rmw_uros_ping_agent(AGENT_PING_TIMEOUT_MS, AGENT_PING_ATTEMPTS) == RMW_RET_OK) {
                    agent_ping_failures = 0;
                } else if (++agent_ping_failures >= AGENT_PING_FAILURE_LIMIT) {
                    ESP_LOGW(TAG,
                             "micro-ROS Agent unreachable after %d consecutive probes; rebuilding context",
                             agent_ping_failures);
                    agent_connected = false;
                    break;
                } else {
                    ESP_LOGW(TAG, "micro-ROS Agent probe failed (%d/%d)",
                             agent_ping_failures, AGENT_PING_FAILURE_LIMIT);
                }
            }
            if (now_us - last_actuator_reenable_us >= ACTUATOR_REENABLE_INTERVAL_US) {
                last_actuator_reenable_us = now_us;
                // Release the actuators again once the AT32 bus has recovered.
                // AT32 总线恢复后自动重新放行执行器。
                if (!robot_hardware_is_ready()) {
                    robot_hardware_enable_outputs();
                }
            }
            if (now_us - last_configuration_check_us >= 1000000) {
                last_configuration_check_us = now_us;
                const bool configuration_unchanged =
                    load_transport_mode() == active_transport &&
                    static_cast<size_t>(load_ros_domain_id()) == domain_id &&
                    load_agent_port() == loaded_agent_port &&
                    is_ap_mode() == configured_ap_mode &&
                    (active_ap_mode ? load_ap_agent_ip() == loaded_ap_agent_ip
                                    : load_agent_ip() == loaded_agent_ip);
                if (!configuration_unchanged) {
                    break;
                }
            }
            // Relative delay keeps a stable minimum cadence; vTaskDelayUntil
            // free-runs once an iteration overruns its period.
            // 用相对延时保证稳定的最小周期；vTaskDelayUntil 一旦超时会变成自由运行。
            vTaskDelay(pdMS_TO_TICKS(MICRO_ROS_LOOP_INTERVAL_MS));
        }

        micro_ros_ready.store(false);
        robot_ros_bridge_make_safe();
        if (!agent_connected) {
            // Do not wait for deletion acknowledgements from a disconnected Agent.
            // Agent 已断线，清理时不再等待其删除确认。
            rmw_uros_set_context_entity_destroy_session_timeout(
                rcl_context_get_rmw_context(&support.context), 0);
        }
        ESP_LOGI(TAG, "%s",
                 agent_connected
                     ? "micro-ROS configuration changed; rebuilding context"
                     : "micro-ROS Agent disconnected; rebuilding context");
        robot_ros_bridge_fini(&node);
        log_rcl_cleanup_error("rcl_node_fini", rcl_node_fini(&node));
        log_rcl_cleanup_error("rclc_support_fini", rclc_support_fini(&support));
        log_rcl_cleanup_error("rcl_init_options_fini", rcl_init_options_fini(&init_options));

        // The web page may change the persisted mode without sending a UART command.
        // 网页可能在不发送 UART 指令的情况下修改持久化传输模式。
        requested_transport.store(load_transport_mode());
        if (requested_transport.load() == MicroRosTransportMode::WIFI && !wifi_initialized.load()) {
            if (!connect_to_saved_wifi()) {
                start_configuration_ap();
                wifi_initialized.store(true);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(250));
    }

    robot_hardware_disable_outputs();
    vTaskDelete(nullptr);
}

extern "C" void app_main(void)
{
    default_log_writer = esp_log_set_vprintf(vprintf);
    if (default_log_writer == nullptr) {
        default_log_writer = vprintf;
    }
    // Keep logs visible during startup; apply the persisted policy after protocol setup.
    // 启动阶段保持日志可见，协议启动后再应用持久化日志策略。
    ESP_LOGI(TAG, "Boot: logs stay enabled until Wi-Fi/protocol startup completes");
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // Establish the AT32 fail-safe before Wi-Fi startup or slow sensor calibration.
    // 在 Wi-Fi 启动或耗时传感器校准前建立 AT32 故障保护。
    if (!robot_hardware_prepare() && !robot_hardware_wait_safe(500)) {
        ESP_LOGE(TAG, "AT32 outputs are not yet confirmed safe; commands stay locked");
    }
    // 初始化完成后给出可感知的就绪信号，同时把电机目标归零。
    // / Announce readiness once initialisation finished, and clear the motor targets.
    signal_startup_ready();

    // The provisioning portal, the port-9026 service and the serial command all report an
    // applied network through this sink, so it is installed before any of them can run.
    // 配网页面、9026 端口服务与串口指令都通过该出口上报刚生效的网络，因此在它们可能运行
    // 之前先安装。
    WifiConfigurationAp::GetInstance().SetNetworkForwardCallback(forward_applied_network);

    requested_transport.store(load_transport_mode());
    init_control_uart();
    // Commands can reach 1024 bytes and parsing also uses cJSON and std::string.
    // 指令最长 1024 字节，解析链路还会使用 cJSON 与 std::string。
    xTaskCreate(uart_control_task, "uart0_control", 8192, nullptr, 6, nullptr);
    // The mode indicator and the BOOT long-press handler run in every transport mode.
    // 模式指示灯与 BOOT 长按处理在所有传输模式下都会运行。
    if (status_led_init()) {
        xTaskCreate(status_led_task, "status_led", 2048, nullptr, 3, &status_led_task_handle);
    } else {
        ESP_LOGW(TAG, "Onboard RGB mode indicator is unavailable");
    }
    xTaskCreate(boot_button_task, "boot_button", 3072, nullptr, 4, nullptr);
    ESP_LOGI(TAG, "Startup transport: %s",
             micro_ros_transport_mode_name(requested_transport.load()));

    if (requested_transport.load() == MicroRosTransportMode::USB_CDC) {
        // Native USB uses GPIO19/GPIO20 while UART0 remains the command channel.
        // 原生 USB 使用 GPIO19/GPIO20，UART0 继续作为独立指令通道。
        ESP_LOGI(TAG, "Starting in USB CDC mode; Wi-Fi startup is skipped");
        xTaskCreate(micro_ros_task, "micro_ros_task", CONFIG_MICRO_ROS_APP_STACK,
                    nullptr, CONFIG_MICRO_ROS_APP_TASK_PRIO, nullptr);
        // Honour the persisted log policy after the protocol channel is ready.
        // 协议通道就绪后按持久化策略决定日志输出。
        apply_uart_log_policy();
        return;
    }

    if (is_ap_mode()) {
        ESP_LOGI(TAG, "Starting in AP (Direct) Wi-Fi mode...");
        start_configuration_ap();
        wifi_initialized.store(true);
        xTaskCreate(micro_ros_task, "micro_ros_task", CONFIG_MICRO_ROS_APP_STACK,
                    nullptr, CONFIG_MICRO_ROS_APP_TASK_PRIO, nullptr);
        apply_uart_log_policy();
        while (1) {
            vTaskDelay(pdMS_TO_TICKS(10000));
        }
    }

    ESP_LOGI(TAG, "Starting in STA (LAN) Wi-Fi mode...");
    if (!connect_to_saved_wifi()) {
        start_configuration_ap();
        wifi_initialized.store(true);
        // Keep ROS available while the configuration AP is serving the web page.
        // 配置 AP 提供网页时仍启动 ROS，保持机器人接口可用。
        xTaskCreate(micro_ros_task, "micro_ros_task", CONFIG_MICRO_ROS_APP_STACK,
                    nullptr, CONFIG_MICRO_ROS_APP_TASK_PRIO, nullptr);
        apply_uart_log_policy();
        return;
    }

    xTaskCreate(micro_ros_task, "micro_ros_task", CONFIG_MICRO_ROS_APP_STACK,
                nullptr, CONFIG_MICRO_ROS_APP_TASK_PRIO, nullptr);
    apply_uart_log_policy();
}
