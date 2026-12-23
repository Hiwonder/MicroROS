/**
 * @file wifi_configuration_ap.cc
 * @brief Serve the provisioning UI, validate Wi-Fi credentials, and apply saved settings.
 *
 * 提供配网页面、验证 Wi-Fi 凭据并应用已保存设置。
 */

#include "wifi_configuration_ap.h"
#include <cstdio>
#include <cstring>
#include <string>
#include <new>
#include <sys/socket.h>
#include <sys/select.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <errno.h>
#include "sdkconfig.h"
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <freertos/task.h>
#include <esp_err.h>
#include <esp_event.h>
#include <esp_wifi.h>
#include <esp_log.h>
#include <esp_mac.h>
#include <esp_netif.h>
#include <lwip/ip_addr.h>
#include <nvs.h>
#include <nvs_flash.h>
#include <cJSON.h>
#include <strings.h>
#include "ssid_manager.h"

#define TAG "WifiConfigurationAp"

// 9026 端口明文配置服务。 / Plaintext configuration service on port 9026.
static constexpr unsigned kConfigServerPort = 9026;
static constexpr int kConfigServerBacklog = 2;
static constexpr int kConfigServerReadTimeoutMs = 5000;
static constexpr size_t kConfigServerReadLimit = 512;

// 9090：手机连板子，板子再原样转到电脑 rosbridge:9090（不解析 WebSocket）。
// / Port 9090: phone connects here; this board forwards bytes to PC rosbridge:9090 (no WS parse).
static constexpr unsigned kEchoServerPort = 9090;
static constexpr unsigned kRosbridgeUpstreamPort = 9090;
static constexpr int kEchoServerBacklog = 2;
static constexpr int kUpstreamConnectTimeoutMs = 3000;
static constexpr size_t kEchoBufferSize = 1460;
static constexpr const char *kApModeDefaultAgentIp = "192.168.149.2";

// 发现服务的端口、报文与机器人身份。
// / Discovery service port, request token and robot identity.
static constexpr unsigned kDiscoveryPort = 9027;
static constexpr const char *kDiscoveryRequest = "LOBOT_NET_DISCOVER";
static constexpr const char *kDiscoveryRobotType = "MicroROS_Differential_ROS2_1.0_320_240";

/**
 * Read one optional integer field that clients may send as a JSON string or number.
 *
 * 读取一个可选整数字段；客户端可能发字符串或数字，两种都接受。
 *
 * @param object Parent JSON object (父对象)
 * @param name Case-sensitive field name (区分大小写的字段名)
 * @param minimum Smallest accepted value (允许的最小值)
 * @param maximum Largest accepted value (允许的最大值)
 * @param[out] value Parsed value, untouched when the field is absent
 *                   (解析结果；字段不存在时不改动)
 * @return false only when the field is present but malformed or out of range
 *         (仅当字段存在但格式或范围非法时返回 false)
 */
static bool ParseOptionalIntegerField(const cJSON *object, const char *name, int32_t minimum,
                                      int32_t maximum, int32_t &value)
{
    if (object == nullptr) {
        return true;
    }
    const cJSON *item = cJSON_GetObjectItemCaseSensitive(object, name);
    if (item == nullptr) {
        return true;
    }
    if (cJSON_IsNumber(item)) {
        const double raw = item->valuedouble;
        if (raw < (double)minimum || raw > (double)maximum ||
            raw != (double)item->valueint) {
            return false;
        }
        value = item->valueint;
        return true;
    }
    if (!cJSON_IsString(item) || item->valuestring == nullptr ||
        item->valuestring[0] == '\0') {
        return false;
    }
    // 逐字符校验为十进制，避免 atoi 静默接受 "8888abc" 之类的输入。
    // / Validate as plain decimal digits; strtol would silently accept "8888abc".
    const char *text = item->valuestring;
    long parsed = 0;
    for (const char *cursor = text; *cursor != '\0'; ++cursor) {
        if (*cursor < '0' || *cursor > '9') {
            return false;
        }
        parsed = parsed * 10 + (*cursor - '0');
        if (parsed > maximum) {
            return false;
        }
    }
    if (parsed < minimum) {
        return false;
    }
    value = (int32_t)parsed;
    return true;
}

/**
 * Send one JSON reply, ignoring the result because the peer may already be gone.
 *
 * 发送一条 JSON 应答；对端可能已经离开，因此忽略结果。
 *
 * @param client_fd Connected client socket (已连接客户端套接字)
 * @param payload NUL-terminated JSON text (以 NUL 结尾的 JSON 文本)
 */
static void SendConfigReply(int client_fd, const char *payload)
{
    if (client_fd < 0 || payload == nullptr) {
        return;
    }
    send(client_fd, payload, strlen(payload), 0);
}

#define WIFI_CONNECTED_BIT    BIT0
#define WIFI_FAIL_BIT         BIT1
#define WIFI_DISCONNECTED_BIT BIT2

extern const char index_html_start[] asm("_binary_wifi_configuration_html_start");
extern const char done_html_start[] asm("_binary_wifi_configuration_done_html_start");

// 将字符串按 JSON 规范转义追加到 out，并将非法 UTF-8 字节替换为 U+FFFD。
// 避免扫描结果中的未转义引号/反斜杠或非法编码破坏整段 JSON，导致前端 json() 解析失败。
// Escape a string for JSON output and replace invalid UTF-8 bytes with U+FFFD,
// so unescaped quotes/backslashes or bad encoding cannot break the whole JSON.
static void JsonEscapeAppend(const char *in, std::string &out)
{
    const unsigned char *p = reinterpret_cast<const unsigned char *>(in);
    const size_t total = strlen(in);
    out.push_back('"');
    for (size_t i = 0; i < total; ) {
        unsigned char c = p[i];
        // 单字节转义。 / Single-byte escapes.
        switch (c) {
        case '"':  out += "\\\""; i++; continue;
        case '\\': out += "\\\\"; i++; continue;
        case '\b': out += "\\b";  i++; continue;
        case '\f': out += "\\f";  i++; continue;
        case '\n': out += "\\n";  i++; continue;
        case '\r': out += "\\r";  i++; continue;
        case '\t': out += "\\t";  i++; continue;
        default: break;
        }
        if (c < 0x20) {
            // 其他控制字符用 \u00XX 表示。 / Other control chars use \u00XX.
            char esc[8];
            snprintf(esc, sizeof(esc), "\\u%04x", c);
            out += esc;
            i++;
            continue;
        }
        if (c < 0x80) {
            out.push_back((char)c);
            i++;
            continue;
        }

        // 校验多字节 UTF-8 序列（索引受限，绝不越界读取）。 / Validate UTF-8, index-bounded.
        int len = 0;
        if ((c & 0xE0) == 0xC0)      len = 2;
        else if ((c & 0xF0) == 0xE0) len = 3;
        else if ((c & 0xF8) == 0xF0) len = 4;

        bool valid = (len > 0 && i + (size_t)len <= total);
        for (int k = 1; valid && k < len; k++) {
            if ((p[i + k] & 0xC0) != 0x80) {
                valid = false;
            }
        }
        if (valid) {
            // 排除过长编码与 UTF-16 代理区。 / Reject overlong encodings and surrogates.
            if (len == 2 && c < 0xC2) valid = false;
            if (len == 3 && c == 0xE0 && (p[i + 1] & 0xE0) == 0x80) valid = false;
            if (len == 3 && c == 0xED && (p[i + 1] & 0xE0) == 0xA0) valid = false;
            if (len == 4 && c == 0xF0 && (p[i + 1] & 0xF0) == 0x80) valid = false;
            if (len == 4 && (c > 0xF4 || (c == 0xF4 && p[i + 1] >= 0x90))) valid = false;
        }
        if (valid) {
            out.append(reinterpret_cast<const char *>(p + i), len);
            i += len;
        } else {
            // 非法字节替换为 U+FFFD。 / Replace the invalid byte with U+FFFD.
            out += "\xEF\xBF\xBD";
            i++;
        }
    }
    out.push_back('"');
}

WifiConfigurationAp& WifiConfigurationAp::GetInstance() {
    static WifiConfigurationAp instance;
    return instance;
}

WifiConfigurationAp::WifiConfigurationAp()
{
    event_group_ = xEventGroupCreate();
    language_ = "zh-CN";
}

std::vector<wifi_ap_record_t> WifiConfigurationAp::GetAccessPoints()
{
    std::lock_guard<std::mutex> lock(mutex_);
    return ap_records_;
}   

WifiConfigurationAp::~WifiConfigurationAp()
{
    if (event_group_) {
        vEventGroupDelete(event_group_);
    }
    // 如果事件处理器已注册，则将其注销。 / Unregister event handlers if they were registered.
    if (instance_any_id_) {
        esp_event_handler_instance_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID, instance_any_id_);
    }
    if (instance_got_ip_) {
        esp_event_handler_instance_unregister(IP_EVENT, IP_EVENT_STA_GOT_IP, instance_got_ip_);
    }
}

void WifiConfigurationAp::SetLanguage(const std::string &&language)
{
    language_ = language;
}

void WifiConfigurationAp::SetSsidPrefix(const std::string &&ssid_prefix)
{
    ssid_prefix_ = ssid_prefix;
}

void WifiConfigurationAp::SetNetworkForwardCallback(NetworkForwardCallback callback)
{
    network_forward_callback_ = callback;
}

void WifiConfigurationAp::NotifyNetworkForward(const std::string &ssid,
                                               const std::string &password,
                                               const std::string &agent_ip)
{
    // The sink is installed once at start-up and never replaced afterwards, so the local
    // copy is enough here and no lock is needed.
    // 出口只在启动时安装、之后不会替换，因此此处取本地拷贝即可，无需加锁。
    NetworkForwardCallback callback = network_forward_callback_;
    if (callback == nullptr || ssid.empty()) {
        return;
    }
    callback(ssid, password, agent_ip);
}

void WifiConfigurationAp::Start()
{
    // Read NVS once during boot. HTTP handlers only expose this cached state.
    LoadSettings();

    // 注册事件处理器。 / Register the event handlers.
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT,
                                                        ESP_EVENT_ANY_ID,
                                                        &WifiConfigurationAp::WifiEventHandler,
                                                        this,
                                                        &instance_any_id_));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT,
                                                        IP_EVENT_STA_GOT_IP,
                                                        &WifiConfigurationAp::IpEventHandler,
                                                        this,
                                                        &instance_got_ip_));

    StartAccessPoint();

    // Radio scans are initiated only by the STA view or its refresh button.
    // 射频扫描仅由 STA 页面首次进入或刷新按钮触发。
    StartWebServer();
    StartConfigServer();
    StartDiscoveryServer();
    StartEchoServer();
}

std::string WifiConfigurationAp::GetSsid()
{
    // 配置了自定义热点名时直接使用。 / A configured hotspot name is used as-is.
    if (!ap_ssid_.empty()) {
        return ap_ssid_;
    }
    // 读取 MAC 地址并生成唯一 SSID。 / Read the MAC address and generate a unique SSID.
    uint8_t mac[6];
#if CONFIG_IDF_TARGET_ESP32P4
    esp_wifi_get_mac(WIFI_IF_AP, mac);
#else
    ESP_ERROR_CHECK(esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP));
#endif
    char ssid[32];
    // 热点名 = 前缀 + 四字节 MAC 的八位十六进制，例如 HW-1A2B3C4D。
    // / The hotspot name is the prefix plus eight hex digits taken from four MAC bytes,
    // e.g. HW-1A2B3C4D.
    snprintf(ssid, sizeof(ssid), "%s-%02X%02X%02X%02X", ssid_prefix_.c_str(),
             mac[2], mac[3], mac[4], mac[5]);
    return std::string(ssid);
}

std::string WifiConfigurationAp::GetWebServerUrl()
{
    // 配网页面地址随热点网关地址变化。 / The provisioning page URL follows the hotspot gateway address.
    return "http://" + ap_ip_;
}

void WifiConfigurationAp::LoadSettings()
{
    ota_url_.clear();
    max_tx_power_set_ = false;
    ros_domain_id_ = 0;
    ros_domain_id_set_ = false;
    agent_ip_.clear();
    ap_agent_ip_.clear();
    agent_port_ = 8888;
    wifi_mode_ = "ap";

    nvs_handle_t nvs;
    esp_err_t err = nvs_open("wifi", NVS_READONLY, &nvs);
    if (err != ESP_OK) {
        ESP_LOGI(TAG, "No saved provisioning settings; ROS_DOMAIN_ID is unset");
        return;
    }

    char ota_url[256] = {0};
    size_t ota_url_size = sizeof(ota_url);
    if (nvs_get_str(nvs, "ota_url", ota_url, &ota_url_size) == ESP_OK) {
        ota_url_ = ota_url;
    }

    if (nvs_get_i8(nvs, "max_tx_power", &max_tx_power_) == ESP_OK) {
        max_tx_power_set_ = true;
    }

    if (nvs_get_i32(nvs, "ros_domain_id", &ros_domain_id_) == ESP_OK &&
        ros_domain_id_ >= 0 && ros_domain_id_ <= 232) {
        ros_domain_id_set_ = true;
    } else {
        ros_domain_id_ = 0;
    }

    char agent_ip[64] = {0};
    size_t agent_ip_size = sizeof(agent_ip);
    if (nvs_get_str(nvs, "agent_ip", agent_ip, &agent_ip_size) == ESP_OK) {
        agent_ip_ = agent_ip;
    }
    // 热点模式使用独立的 Agent 地址，与局域网模式互不覆盖。
    // / Hotspot mode keeps its own Agent address so the two modes never overwrite each other.
    char ap_agent_ip[64] = {0};
    size_t ap_agent_ip_size = sizeof(ap_agent_ip);
    if (nvs_get_str(nvs, "ap_agent_ip", ap_agent_ip, &ap_agent_ip_size) == ESP_OK) {
        ap_agent_ip_ = ap_agent_ip;
    }
    uint16_t saved_agent_port = 0;
    if (nvs_get_u16(nvs, "agent_port", &saved_agent_port) == ESP_OK &&
        saved_agent_port > 0) {
        agent_port_ = saved_agent_port;
    }
    // 读回配网模式，否则重启后页面永远显示 "ap"，与设备实际模式不符。
    // / Read the provisioning mode back, otherwise the page always reports "ap" after a reboot.
    char wifi_mode[8] = {0};
    size_t wifi_mode_size = sizeof(wifi_mode);
    if (nvs_get_str(nvs, "wifi_mode", wifi_mode, &wifi_mode_size) == ESP_OK && wifi_mode[0] != 0) {
        wifi_mode_ = wifi_mode;
    }

    // 配网热点的名称、密码与网关地址。 / Hotspot name, password and gateway address.
    char ap_text[64] = {0};
    size_t ap_text_size = sizeof(ap_text);
    if (nvs_get_str(nvs, "ap_ssid", ap_text, &ap_text_size) == ESP_OK) {
        ap_ssid_ = ap_text;
    }
    ap_text_size = sizeof(ap_text);
    if (nvs_get_str(nvs, "ap_password", ap_text, &ap_text_size) == ESP_OK) {
        ap_password_ = ap_text;
    }
    ap_text_size = sizeof(ap_text);
    if (nvs_get_str(nvs, "ap_ip", ap_text, &ap_text_size) == ESP_OK) {
        esp_ip4_addr_t parsed = {};
        if (esp_netif_str_to_ip4(ap_text, &parsed) == ESP_OK) {
            ap_ip_ = ap_text;
        } else {
            ESP_LOGW(TAG, "Ignoring invalid hotspot address %s", ap_text);
        }
    }
    nvs_close(nvs);

    ESP_LOGI(TAG, "Boot settings loaded: ROS_DOMAIN_ID=%s%ld, agent=%s:%u",
             ros_domain_id_set_ ? "" : "unset/", (long)ros_domain_id_,
             agent_ip_.empty() ? "default" : agent_ip_.c_str(),
             (unsigned)agent_port_);
}

void WifiConfigurationAp::StartAccessPoint()
{
    // 初始化 TCP/IP 协议栈。 / Initialize the TCP/IP stack.
    esp_err_t netif_ret = esp_netif_init();
    if (netif_ret != ESP_OK && netif_ret != ESP_ERR_INVALID_STATE) {
        ESP_ERROR_CHECK(netif_ret);
    }

    // 创建默认 AP 与 STA 网络接口。 / Create default AP and STA network interfaces.
    ap_netif_ = esp_netif_create_default_wifi_ap();
    sta_netif_ = esp_netif_create_default_wifi_sta();

    // 使用配置的热点网关地址，未配置时回退到 192.168.149.1。
    // / Use the configured hotspot gateway address, falling back to 192.168.149.1.
    esp_netif_ip_info_t ip_info = {};
    if (esp_netif_str_to_ip4(ap_ip_.c_str(), &ip_info.ip) != ESP_OK ||
        esp_netif_str_to_ip4(ap_ip_.c_str(), &ip_info.gw) != ESP_OK) {
        ESP_LOGW(TAG, "Invalid hotspot address %s, falling back to 192.168.149.1", ap_ip_.c_str());
        IP4_ADDR(&ip_info.ip, 192, 168, 149, 1);
        IP4_ADDR(&ip_info.gw, 192, 168, 149, 1);
    }
    IP4_ADDR(&ip_info.netmask, 255, 255, 255, 0);
    esp_netif_dhcps_stop(ap_netif_);
    esp_netif_set_ip_info(ap_netif_, &ip_info);
    esp_netif_dhcps_start(ap_netif_);
    // No DNS server is started: clients resolve nothing automatically, so joining the
    // hotspot never opens a page on its own and the portal stays manual.
    // 不启动 DNS 服务器：客户端不会自动解析出任何地址，因此接入热点后不会自行弹出页面，
    // 配网页面只能手动打开。

    // 以 AP 模式初始化 Wi-Fi 协议栈。 / Initialize the Wi-Fi stack in Access Point mode.
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    // Keep temporary STA validation credentials out of the Wi-Fi driver's NVS.
    // 临时 STA 验证凭据不得写入 Wi-Fi 驱动的 NVS。
    cfg.nvs_enable = false;
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    // 获取 AP 的 SSID。 / Get the AP SSID.
    std::string ssid = GetSsid();

    // 设置 Wi-Fi 配置。 / Set the Wi-Fi configuration.
    wifi_config_t wifi_config = {};
    // 受限拷贝：热点名与密码缓冲区为固定长度，超长会越界。
    // / Bounded copies: the hotspot name and password buffers are fixed-size, so over-long values would overflow them.
    strncpy((char *)wifi_config.ap.ssid, ssid.c_str(), sizeof(wifi_config.ap.ssid) - 1);
    wifi_config.ap.ssid_len = ssid.length();
    strncpy((char *)wifi_config.ap.password, ap_password_.c_str(), sizeof(wifi_config.ap.password) - 1);
    // 密码为空表示开放热点，否则使用 WPA2-PSK。 / An empty password opens the hotspot; otherwise use WPA2-PSK.
    wifi_config.ap.authmode = ap_password_.empty() ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA_WPA2_PSK;
    wifi_config.ap.max_connection = 4;
    // Leave channel coordination to the Wi-Fi driver when the STA joins a target router.
    // STA 连接目标路由器时，由 Wi-Fi 驱动协调 AP 与 STA 的工作信道。

    // 启动 Wi-Fi AP。 / Start the Wi-Fi Access Point.
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_start());

    // 不限制频段：热点名下的 Wi-Fi 由板载 C5 经 ESP-Hosted 提供，双频能力由它决定。
    // 强制 2.4G 会让配网页面永远扫不到 5G 网络，因此这里不做任何频段固定。
    // / Do not pin a band: the radio is the on-board C5 behind ESP-Hosted, which owns the
    // dual-band capability. Forcing 2.4 GHz is what kept 5 GHz networks out of the
    // provisioning page, so no band is fixed here.

    ESP_LOGI(TAG, "Access Point started with SSID %s", ssid.c_str());
    if (max_tx_power_set_) {
        ESP_LOGI(TAG, "WiFi max tx power from NVS: %d", max_tx_power_);
        ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(max_tx_power_));
    } else {
        ESP_ERROR_CHECK(esp_wifi_get_max_tx_power(&max_tx_power_));
    }
}

bool WifiConfigurationAp::PersistSettings(const std::string& mode, int32_t ros_domain_id,
                                          bool ros_domain_id_set, const std::string& agent_ip,
                                          bool agent_ip_set, const std::string& ap_agent_ip,
                                          bool ap_agent_ip_set, uint16_t agent_port,
                                          bool agent_port_set)
{
    nvs_handle_t nvs;
    esp_err_t err = nvs_open("wifi", NVS_READWRITE, &nvs);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to open NVS for provisioning: %s", esp_err_to_name(err));
        return false;
    }

    err = nvs_set_str(nvs, "wifi_mode", mode.c_str());
    if (err == ESP_OK && ros_domain_id_set) {
        err = nvs_set_i32(nvs, "ros_domain_id", ros_domain_id);
    }
    if (err == ESP_OK && agent_ip_set) {
        err = nvs_set_str(nvs, "agent_ip", agent_ip.c_str());
    }
    if (err == ESP_OK && ap_agent_ip_set) {
        err = nvs_set_str(nvs, "ap_agent_ip", ap_agent_ip.c_str());
    }
    // Agent 端口与域号来自网页高级项或 9026 报文，缺省时保持原值。
    // / The agent port and domain come from the advanced page or the 9026 payload;
    // an absent value leaves the stored one untouched.
    if (err == ESP_OK && agent_port_set) {
        err = nvs_set_u16(nvs, "agent_port", agent_port);
    }
    if (err == ESP_OK) {
        err = nvs_commit(nvs);
    }
    nvs_close(nvs);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to persist provisioning settings: %s", esp_err_to_name(err));
        return false;
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        wifi_mode_ = mode;
        if (ros_domain_id_set) {
            ros_domain_id_ = ros_domain_id;
            ros_domain_id_set_ = true;
        }
        if (agent_ip_set) {
            agent_ip_ = agent_ip;
        }
        if (ap_agent_ip_set) {
            ap_agent_ip_ = ap_agent_ip;
        }
        if (agent_port_set) {
            agent_port_ = agent_port;
        }
    }
    ESP_LOGI(TAG, "Saved settings: wifi_mode=%s, ros_domain_id=%ld, agent_ip=%s, ap_agent_ip=%s",
             mode.c_str(), (long)ros_domain_id, agent_ip.c_str(),
             ap_agent_ip.empty() ? "default" : ap_agent_ip.c_str());
    return true;
}

void WifiConfigurationAp::StartWebServer()
{
    // 启动 Web 服务器。 / Start the web server.
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.max_uri_handlers = 32;
    // httpd 任务在栈上处理 cJSON 与 flash 相关调用，默认 4096 字节偏紧。
    // / The httpd task handles cJSON and flash-backed lookups; the 4096-byte default is too tight.
    config.stack_size = 8192;
    config.uri_match_fn = httpd_uri_match_wildcard;
    ESP_ERROR_CHECK(httpd_start(&server_, &config));

    // 注册 index.html 页面。 / Register the index.html page.
    httpd_uri_t index_html = {
        .uri = "/",
        .method = HTTP_GET,
        .handler = [](httpd_req_t *req) -> esp_err_t {
            auto* this_ = static_cast<WifiConfigurationAp*>(req->user_ctx);
            static constexpr char kConfigMarker[] = "null/*__DEVICE_CONFIG__*/";
            const char* marker = strstr(index_html_start, kConfigMarker);

            httpd_resp_set_hdr(req, "Connection", "close");
            httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate");
            httpd_resp_set_type(req, "text/html; charset=utf-8");
            if (marker == nullptr) {
                return httpd_resp_send(req, index_html_start, strlen(index_html_start));
            }

            cJSON* json = cJSON_CreateObject();
            if (json == nullptr) {
                return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                                           "Failed to create initial configuration");
            }
            // NVS 必须在锁外读取：持有 mutex_ 时访问 flash 会阻塞 httpd 任务，
            // 而 httpd 只有一条任务，所有后续请求都会被一起拖死。
            // / Read NVS outside the lock: a flash access while holding mutex_ stalls the single
            // httpd task and blocks every later request with it.
            const char *transport_mode = "WIFI";
            uint32_t uart_baud = 115200;
            bool log_enabled = false;
            nvs_handle_t mode_nvs;
            if (nvs_open("wifi", NVS_READONLY, &mode_nvs) == ESP_OK) {
                uint8_t mode_value = 0;
                if (nvs_get_u8(mode_nvs, "ros_transport", &mode_value) == ESP_OK && mode_value == 1) {
                    transport_mode = "UART";
                }
                nvs_get_u32(mode_nvs, "uart_baud", &uart_baud);
                uint8_t log_value = 0;
                if (nvs_get_u8(mode_nvs, "uart_log", &log_value) == ESP_OK) {
                    log_enabled = log_value != 0;
                }
                nvs_close(mode_nvs);
            }
            {
                std::lock_guard<std::mutex> lock(this_->mutex_);
                cJSON_AddNumberToObject(json, "max_tx_power", this_->max_tx_power_);
                cJSON_AddStringToObject(json, "wifi_mode", this_->wifi_mode_.c_str());
                cJSON_AddBoolToObject(json, "ros_domain_id_set", this_->ros_domain_id_set_);
                cJSON_AddNumberToObject(json, "ros_domain_id", this_->ros_domain_id_);
                cJSON_AddStringToObject(json, "agent_ip", this_->agent_ip_.c_str());
                cJSON_AddStringToObject(json, "ap_agent_ip", this_->ap_agent_ip_.c_str());
                cJSON_AddNumberToObject(json, "agent_port", this_->agent_port_);
                cJSON_AddStringToObject(json, "transport_mode", transport_mode);
                cJSON_AddNumberToObject(json, "uart_baud", uart_baud > 0 ? uart_baud : 115200);
                cJSON_AddBoolToObject(json, "log_enabled", log_enabled);
            }
            char* config_json = cJSON_PrintUnformatted(json);
            cJSON_Delete(json);
            if (config_json == nullptr) {
                return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                                           "Failed to encode initial configuration");
            }

            esp_err_t result = httpd_resp_send_chunk(req, index_html_start,
                                                     marker - index_html_start);
            if (result == ESP_OK) {
                result = httpd_resp_send_chunk(req, config_json, strlen(config_json));
            }
            if (result == ESP_OK) {
                const char* suffix = marker + strlen(kConfigMarker);
                result = httpd_resp_send_chunk(req, suffix, strlen(suffix));
            }
            free(config_json);
            if (result == ESP_OK) {
                result = httpd_resp_send_chunk(req, nullptr, 0);
            }
            return result;
        },
        .user_ctx = this
    };
    ESP_ERROR_CHECK(httpd_register_uri_handler(server_, &index_html));

    // 注册 /saved/list 接口。 / Register the /saved/list endpoint.
    httpd_uri_t saved_list = {
        .uri = "/saved/list",
        .method = HTTP_GET,
        .handler = [](httpd_req_t *req) -> esp_err_t {
            auto ssid_list = SsidManager::GetInstance().GetSsidList();
            std::string json_str = "[";
            for (const auto& ssid : ssid_list) {
                json_str += "\"" + ssid.ssid + "\",";
            }
            if (json_str.length() > 1) {
                json_str.pop_back(); // 删除末尾逗号。 / Remove the trailing comma.
            }
            json_str += "]";
            httpd_resp_set_type(req, "application/json");
            httpd_resp_set_hdr(req, "Connection", "close");
            httpd_resp_send(req, json_str.c_str(), HTTPD_RESP_USE_STRLEN);
            return ESP_OK;
        },
        .user_ctx = NULL
    };
    ESP_ERROR_CHECK(httpd_register_uri_handler(server_, &saved_list));

    // 注册 /saved/set_default 接口。 / Register the /saved/set_default endpoint.
    httpd_uri_t saved_set_default = {
        .uri = "/saved/set_default",
        .method = HTTP_GET,
        .handler = [](httpd_req_t *req) -> esp_err_t {
            std::string uri = req->uri;
            auto pos = uri.find("?index=");
            if (pos != std::string::npos) {
                int index = -1;
                sscanf(&req->uri[pos+7], "%d", &index);
                ESP_LOGI(TAG, "Set default item %d", index);
                SsidManager::GetInstance().SetDefaultSsid(index);
            }
            // 返回空 JSON 对象。 / Send an empty JSON object.
            httpd_resp_set_type(req, "application/json");
            httpd_resp_set_hdr(req, "Connection", "close");
            httpd_resp_send(req, "{}", HTTPD_RESP_USE_STRLEN);
            return ESP_OK;
        },
        .user_ctx = NULL
    };
    ESP_ERROR_CHECK(httpd_register_uri_handler(server_, &saved_set_default));

    // 注册 /saved/delete 接口。 / Register the /saved/delete endpoint.
    httpd_uri_t saved_delete = {
        .uri = "/saved/delete",
        .method = HTTP_GET,
        .handler = [](httpd_req_t *req) -> esp_err_t {
            std::string uri = req->uri;
            auto pos = uri.find("?index=");
            if (pos != std::string::npos) {
                int index = -1;
                sscanf(&req->uri[pos+7], "%d", &index);
                ESP_LOGI(TAG, "Delete saved list item %d", index);
                SsidManager::GetInstance().RemoveSsid(index);
            }
            // 返回空 JSON 对象。 / Send an empty JSON object.
            httpd_resp_set_type(req, "application/json");
            httpd_resp_set_hdr(req, "Connection", "close");
            httpd_resp_send(req, "{}", HTTPD_RESP_USE_STRLEN);
            return ESP_OK;
        },
        .user_ctx = NULL
    };
    ESP_ERROR_CHECK(httpd_register_uri_handler(server_, &saved_delete));

    // Start a scan only for the first STA entry or an explicit refresh action.
    // 仅在首次进入 STA 或用户明确点击刷新时启动扫描。
    httpd_uri_t scan_start = {
        .uri = "/scan/start",
        .method = HTTP_POST,
        .handler = [](httpd_req_t *req) -> esp_err_t {
            auto *this_ = static_cast<WifiConfigurationAp *>(req->user_ctx);
            httpd_resp_set_type(req, "application/json");
            httpd_resp_set_hdr(req, "Cache-Control", "no-store");
            httpd_resp_set_hdr(req, "Connection", "close");

            if (this_->is_connecting_.load()) {
                httpd_resp_send(req,
                    "{\"success\":false,\"error\":\"Wi-Fi validation is in progress\"}",
                    HTTPD_RESP_USE_STRLEN);
                return ESP_OK;
            }

            bool expected = false;
            if (!this_->scan_in_progress_.compare_exchange_strong(expected, true)) {
                httpd_resp_send(req, "{\"success\":true,\"state\":\"scanning\"}",
                                HTTPD_RESP_USE_STRLEN);
                return ESP_OK;
            }

            {
                std::lock_guard<std::mutex> lock(this_->mutex_);
                this_->ap_records_.clear();
            }
            esp_err_t err = esp_wifi_scan_start(nullptr, false);
            if (err != ESP_OK) {
                this_->scan_in_progress_ = false;
                ESP_LOGW(TAG, "Failed to start requested Wi-Fi scan: %s",
                         esp_err_to_name(err));
                httpd_resp_send(req,
                    "{\"success\":false,\"error\":\"Failed to start Wi-Fi scan\"}",
                    HTTPD_RESP_USE_STRLEN);
                return ESP_OK;
            }

            httpd_resp_send(req, "{\"success\":true,\"state\":\"scanning\"}",
                            HTTPD_RESP_USE_STRLEN);
            return ESP_OK;
        },
        .user_ctx = this
    };
    ESP_ERROR_CHECK(httpd_register_uri_handler(server_, &scan_start));

    // Return cached results; reading this endpoint never starts another radio scan.
    // 返回缓存结果；读取此接口绝不会再次启动射频扫描。
    httpd_uri_t scan = {
        .uri = "/scan",
        .method = HTTP_GET,
        .handler = [](httpd_req_t *req) -> esp_err_t {
            auto *this_ = static_cast<WifiConfigurationAp *>(req->user_ctx);
            std::lock_guard<std::mutex> lock(this_->mutex_);

            httpd_resp_set_type(req, "application/json");
            httpd_resp_set_hdr(req, "Cache-Control", "no-store");
            httpd_resp_set_hdr(req, "Connection", "close");

            // Escape SSIDs and expose scan state so polling reads only cached data.
            // 转义 SSID 并返回扫描状态，使轮询过程只读取缓存数据。
            std::string body = "{\"scanning\":";
            body += this_->scan_in_progress_.load() ? "true" : "false";
            body += ",\"generation\":" +
                    std::to_string(this_->scan_generation_.load()) + ",\"aps\":[";
            for (size_t i = 0; i < this_->ap_records_.size(); i++) {
                ESP_LOGI(TAG, "SSID: %s, RSSI: %d, Authmode: %d, Channel: %u",
                    (char *)this_->ap_records_[i].ssid, this_->ap_records_[i].rssi,
                    this_->ap_records_[i].authmode, this_->ap_records_[i].primary);
                if (i > 0) {
                    body += ",";
                }
                body += "{\"ssid\":";
                JsonEscapeAppend((const char *)this_->ap_records_[i].ssid, body);
                char buf[96];
                snprintf(buf, sizeof(buf),
                    ",\"rssi\":%d,\"authmode\":%d,\"channel\":%u}",
                    this_->ap_records_[i].rssi, this_->ap_records_[i].authmode,
                    this_->ap_records_[i].primary);
                body += buf;
            }
            body += "]}";

            httpd_resp_send(req, body.c_str(), body.size());
            return ESP_OK;
        },
        .user_ctx = this
    };
    ESP_ERROR_CHECK(httpd_register_uri_handler(server_, &scan));

    // 注册配网表单提交接口。 / Register the provisioning form submission endpoint.
    httpd_uri_t form_submit = {
        .uri = "/submit",
        .method = HTTP_POST,
        .handler = [](httpd_req_t *req) -> esp_err_t {
            char *buf;
            size_t buf_len = req->content_len;
            if (buf_len > 1024) { // 限制最大请求体大小。 / Limit the maximum request-body size.
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Payload too large");
                return ESP_FAIL;
            }

            buf = (char *)malloc(buf_len + 1);
            if (!buf) {
                httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to allocate memory");
                return ESP_FAIL;
            }

            int ret = httpd_req_recv(req, buf, buf_len);
            if (ret <= 0) {
                free(buf);
                if (ret == HTTPD_SOCK_ERR_TIMEOUT) {
                    httpd_resp_send_408(req);
                } else {
                    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Failed to receive request");
                }
                return ESP_FAIL;
            }
            buf[ret] = '\0';

            // 解析 JSON 数据。 / Parse the JSON payload.
            cJSON *json = cJSON_Parse(buf);
            free(buf);
            if (!json) {
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
                return ESP_FAIL;
            }

            // 获取当前对象。 / Get the current object.
            auto *this_ = static_cast<WifiConfigurationAp *>(req->user_ctx);

            cJSON *mode_item = cJSON_GetObjectItemCaseSensitive(json, "mode");
            std::string mode_str = "ap";
            if (cJSON_IsString(mode_item) && (mode_item->valuestring != NULL)) {
                mode_str = mode_item->valuestring;
            }
            bool ap_mode = (mode_str == "ap");

            if (this_->sta_connection_state_.load() == StaConnectionState::Connecting) {
                cJSON_Delete(json);
                httpd_resp_set_type(req, "application/json");
                httpd_resp_send(req, "{\"success\":false,\"error\":\"Wi-Fi validation already in progress\"}", HTTPD_RESP_USE_STRLEN);
                return ESP_OK;
            }

            // 解析 ROS_DOMAIN_ID：此处只记录，成功后再落盘。 / Parse ROS_DOMAIN_ID: only record it here, persist it after success.
            cJSON *ros_domain_id_item = cJSON_GetObjectItemCaseSensitive(json, "ros_domain_id");
            int ros_domain_id_val = this_->ros_domain_id_;
            bool ros_domain_id_set = this_->ros_domain_id_set_;
            if (cJSON_IsNumber(ros_domain_id_item) &&
                ros_domain_id_item->valueint >= 0 && ros_domain_id_item->valueint <= 232) {
                ros_domain_id_val = ros_domain_id_item->valueint;
                ros_domain_id_set = true;
            }

            cJSON *agent_ip_item = cJSON_GetObjectItemCaseSensitive(json, "agent_ip");
            std::string agent_ip_val = this_->agent_ip_;
            bool agent_ip_set = false;
            if (cJSON_IsString(agent_ip_item) && (agent_ip_item->valuestring != NULL)) {
                agent_ip_val = agent_ip_item->valuestring;
                agent_ip_set = true;
            }

            // 热点模式的 Agent 地址与局域网模式分开保存。
            // / The hotspot Agent address is stored separately from the LAN one.
            cJSON *ap_agent_ip_item = cJSON_GetObjectItemCaseSensitive(json, "ap_agent_ip");
            std::string ap_agent_ip_val = this_->ap_agent_ip_;
            bool ap_agent_ip_set = false;
            if (cJSON_IsString(ap_agent_ip_item) && (ap_agent_ip_item->valuestring != NULL)) {
                ap_agent_ip_val = ap_agent_ip_item->valuestring;
                ap_agent_ip_set = true;
            }

            // AP 直连模式无需连接外部路由器，保存后直接返回成功。 / AP direct mode does not require an external router; return success after saving.
            if (ap_mode) {
                bool saved = this_->PersistSettings(mode_str, ros_domain_id_val, ros_domain_id_set,
                                                    agent_ip_val, agent_ip_set,
                                                    ap_agent_ip_val, ap_agent_ip_set);
                cJSON_Delete(json);
                httpd_resp_set_type(req, "application/json");
                httpd_resp_set_hdr(req, "Connection", "close");
                if (!saved) {
                    httpd_resp_send(req, "{\"success\":false,\"error\":\"Failed to save settings\"}", HTTPD_RESP_USE_STRLEN);
                    return ESP_OK;
                }
                // The module joins the hotspot this device is running, so the live name
                // and password go out together with the address that was just saved.
                // 模块要加入的是本机正在运行的热点，因此转发当前生效的名称与密码，并配上
                // 刚保存的 Agent 地址。
                this_->NotifyNetworkForward(this_->GetSsid(), this_->ap_password_,
                                            this_->ap_agent_ip_);
                httpd_resp_send(req, "{\"success\":true,\"mode\":\"ap\"}", HTTPD_RESP_USE_STRLEN);
                return ESP_OK;
            }

            // STA 局域网模式需要验证 SSID 并连接网络。 / STA LAN mode validates the SSID and connects to the network.
            // 点击“已保存的 Wi-Fi”时页面只上报下标：SSID 与密码由设备从 NVS 取回，
            // 用户不需要再次输入已经保存过的密码。
            // / Clicking a saved network reports only its index: the SSID and password
            // are read back from NVS, so a stored password never has to be retyped.
            cJSON *saved_index_item = cJSON_GetObjectItemCaseSensitive(json, "saved_index");
            std::string ssid_str;
            std::string password_str;

            if (cJSON_IsNumber(saved_index_item) && saved_index_item->valueint >= 0) {
                const auto& saved_list = SsidManager::GetInstance().GetSsidList();
                const int saved_index = saved_index_item->valueint;
                if (static_cast<size_t>(saved_index) >= saved_list.size()) {
                    cJSON_Delete(json);
                    httpd_resp_set_type(req, "application/json");
                    httpd_resp_send(req, "{\"success\":false,\"error\":\"Unknown saved Wi-Fi index\"}", HTTPD_RESP_USE_STRLEN);
                    return ESP_OK;
                }
                ssid_str = saved_list[saved_index].ssid;
                password_str = saved_list[saved_index].password;
                ESP_LOGI(TAG, "Connecting to saved Wi-Fi %s (index %d)",
                         ssid_str.c_str(), saved_index);
            } else {
                cJSON *ssid_item = cJSON_GetObjectItemCaseSensitive(json, "ssid");
                cJSON *password_item = cJSON_GetObjectItemCaseSensitive(json, "password");

                if (!cJSON_IsString(ssid_item) || (ssid_item->valuestring == NULL) || (strlen(ssid_item->valuestring) >= 33)) {
                    // 校验失败：不写入 NVS，保持设备停留在配网模式。 / Validation failed: do not touch NVS so the device stays in provisioning mode.
                    cJSON_Delete(json);
                    httpd_resp_set_type(req, "application/json");
                    httpd_resp_send(req, "{\"success\":false,\"error\":\"Invalid SSID\"}", HTTPD_RESP_USE_STRLEN);
                    return ESP_OK;
                }

                ssid_str = ssid_item->valuestring;
                if (cJSON_IsString(password_item) && password_item->valuestring != NULL) {
                    if (strlen(password_item->valuestring) > 64) {
                        cJSON_Delete(json);
                        httpd_resp_set_type(req, "application/json");
                        httpd_resp_send(req, "{\"success\":false,\"error\":\"Invalid Wi-Fi password\"}", HTTPD_RESP_USE_STRLEN);
                        return ESP_OK;
                    }
                    password_str = password_item->valuestring;
                }
            }

            StaConnectionState previous_state =
                this_->sta_connection_state_.exchange(StaConnectionState::Connecting);
            if (previous_state == StaConnectionState::Connecting) {
                cJSON_Delete(json);
                httpd_resp_set_type(req, "application/json");
                httpd_resp_send(req, "{\"success\":false,\"error\":\"Wi-Fi validation already in progress\"}", HTTPD_RESP_USE_STRLEN);
                return ESP_OK;
            }

            cJSON *attempt_item = cJSON_GetObjectItemCaseSensitive(json, "attempt_id");
            uint32_t attempt_id = 0;
            if (cJSON_IsNumber(attempt_item) && attempt_item->valuedouble >= 1 &&
                attempt_item->valuedouble <= 2147483647.0) {
                attempt_id = static_cast<uint32_t>(attempt_item->valuedouble);
            }
            this_->sta_attempt_id_ = attempt_id;
            this_->last_disconnect_reason_ = 0;

            // Keep the HTTP request open until validation finishes, then respond after releasing the temporary STA link.
            // 保持 HTTP 请求直到验证完成，并在释放临时 STA 链路后返回结果。
            if (!this_->ConnectToWifi(ssid_str, password_str)) {
                this_->sta_connection_state_ = StaConnectionState::Failed;
                ESP_LOGW(TAG, "Provisioning validation failed for %s, reason=%d",
                         ssid_str.c_str(), this_->last_disconnect_reason_.load());
                cJSON_Delete(json);
                httpd_resp_set_type(req, "application/json");
                httpd_resp_set_hdr(req, "Connection", "close");
                httpd_resp_send(req, "{\"success\":false,\"error\":\"Failed to connect to the Access Point\"}", HTTPD_RESP_USE_STRLEN);
                return ESP_OK;
            }

            this_->Save(ssid_str, password_str);
            if (!this_->PersistSettings("sta", ros_domain_id_val, ros_domain_id_set,
                                        agent_ip_val, agent_ip_set, std::string(), false)) {
                this_->last_disconnect_reason_ = -1;
                this_->sta_connection_state_ = StaConnectionState::Failed;
                cJSON_Delete(json);
                httpd_resp_set_type(req, "application/json");
                httpd_resp_set_hdr(req, "Connection", "close");
                httpd_resp_send(req, "{\"success\":false,\"error\":\"Failed to save settings\"}", HTTPD_RESP_USE_STRLEN);
                return ESP_OK;
            }

            this_->last_disconnect_reason_ = 0;
            this_->sta_connection_state_ = StaConnectionState::Connected;
            ESP_LOGI(TAG, "Provisioning validation succeeded for %s", ssid_str.c_str());
            // The validated pair is exactly what the module has to use; an unchanged agent
            // address arrives as an empty string and is resolved by the sink.
            // 刚验证通过的凭据正是模块要用的那一组；Agent 地址未改动时上报空串，由出口补全。
            this_->NotifyNetworkForward(ssid_str, password_str, agent_ip_val);
            cJSON_Delete(json);
            httpd_resp_set_type(req, "application/json");
            httpd_resp_set_hdr(req, "Connection", "close");
            httpd_resp_send(req, "{\"success\":true,\"state\":\"connected\"}", HTTPD_RESP_USE_STRLEN);
            return ESP_OK;
        },
        .user_ctx = this
    };
    ESP_ERROR_CHECK(httpd_register_uri_handler(server_, &form_submit));

    // STA validation is reported by the submit response after the temporary link is released.
    // 临时 STA 链路释放后，通过提交响应返回验证结果。
    httpd_uri_t connection_status = {
        .uri = "/connect/status",
        .method = HTTP_GET,
        .handler = [](httpd_req_t *req) -> esp_err_t {
            auto* this_ = static_cast<WifiConfigurationAp*>(req->user_ctx);
            const char* state = "idle";
            switch (this_->sta_connection_state_.load()) {
            case StaConnectionState::Connecting: state = "connecting"; break;
            case StaConnectionState::Connected:  state = "connected"; break;
            case StaConnectionState::Failed:     state = "failed"; break;
            case StaConnectionState::Idle:       break;
            }

            char response[128];
            snprintf(response, sizeof(response),
                     "{\"state\":\"%s\",\"reason\":%d,\"attempt_id\":%u}",
                     state, this_->last_disconnect_reason_.load(),
                     (unsigned)this_->sta_attempt_id_.load());
            httpd_resp_set_type(req, "application/json");
            httpd_resp_set_hdr(req, "Cache-Control", "no-store");
            httpd_resp_set_hdr(req, "Connection", "close");
            httpd_resp_send(req, response, HTTPD_RESP_USE_STRLEN);
            return ESP_OK;
        },
        .user_ctx = this
    };
    ESP_ERROR_CHECK(httpd_register_uri_handler(server_, &connection_status));

    // 注册 done.html 页面。 / Register the done.html page.
    httpd_uri_t done_html = {
        .uri = "/done.html",
        .method = HTTP_GET,
        .handler = [](httpd_req_t *req) -> esp_err_t {
            httpd_resp_set_hdr(req, "Connection", "close");
            httpd_resp_send(req, done_html_start, strlen(done_html_start));
            return ESP_OK;
        },
        .user_ctx = NULL
    };
    ESP_ERROR_CHECK(httpd_register_uri_handler(server_, &done_html));

    // 注册重启接口。 / Register the reboot endpoint.
    httpd_uri_t reboot = {
        .uri = "/reboot",
        .method = HTTP_POST,
        .handler = [](httpd_req_t *req) -> esp_err_t {
            auto* this_ = static_cast<WifiConfigurationAp*>(req->user_ctx);
            
            // 设置响应头以禁止浏览器缓存。 / Set response headers to prevent browser caching.
            httpd_resp_set_type(req, "application/json");
            httpd_resp_set_hdr(req, "Cache-Control", "no-store");
            httpd_resp_set_hdr(req, "Connection", "close");
            // 发送响应。 / Send the response.
            httpd_resp_send(req, "{\"success\":true}", HTTPD_RESP_USE_STRLEN);
            
            // 创建延迟重启任务。 / Create a delayed reboot task.
            ESP_LOGI(TAG, "Rebooting...");
            xTaskCreate([](void *ctx) {
                // 等待 200 ms，确保 HTTP 响应发送完成。 / Wait 200 ms for the HTTP response to finish sending.
                vTaskDelay(pdMS_TO_TICKS(200));
                // 停止 Web 服务器。 / Stop the web server.
                auto* self = static_cast<WifiConfigurationAp*>(ctx);
                if (self->server_) {
                    httpd_stop(self->server_);
                }
                // 再等待 100 ms，确保所有连接均已关闭。 / Wait another 100 ms for all connections to close.
                vTaskDelay(pdMS_TO_TICKS(100));
                // 执行重启。 / Restart the device.
                esp_restart();
            }, "reboot_task", 4096, this_, 5, NULL);
            
            return ESP_OK;
        },
        .user_ctx = this
    };
    ESP_ERROR_CHECK(httpd_register_uri_handler(server_, &reboot));

    // The captive-portal probe paths are deliberately left unregistered: answering them
    // makes the client treat the hotspot as an unfinished login and open the portal.
    // 强制门户探测路径特意不注册：一旦应答这些请求，客户端就会把热点当作未完成登录的网络
    // 并自行打开配网页面。

    // 注册 /advanced/config 接口。 / Register the /advanced/config endpoint.
    httpd_uri_t advanced_config = {
        .uri = "/advanced/config",
        .method = HTTP_GET,
        .handler = [](httpd_req_t *req) -> esp_err_t {
            // 获取当前对象。 / Get the current object.
            auto *this_ = static_cast<WifiConfigurationAp *>(req->user_ctx);
            
            // 创建 JSON 对象。 / Create the JSON object.
            cJSON *json = cJSON_CreateObject();
            if (!json) {
                httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to create JSON");
                return ESP_FAIL;
            }

            // 将配置项添加到 JSON。 / Add configuration fields to the JSON object.
            // 与首页 handler 同理：NVS 读取放在锁外。 / Same as the index handler: keep NVS out of the lock.
            const char *transport_mode = "WIFI";
            uint32_t uart_baud = 115200;
            bool log_enabled = false;
            nvs_handle_t mode_nvs;
            if (nvs_open("wifi", NVS_READONLY, &mode_nvs) == ESP_OK) {
                uint8_t mode_value = 0;
                if (nvs_get_u8(mode_nvs, "ros_transport", &mode_value) == ESP_OK && mode_value == 1) {
                    transport_mode = "UART";
                }
                nvs_get_u32(mode_nvs, "uart_baud", &uart_baud);
                uint8_t log_value = 0;
                if (nvs_get_u8(mode_nvs, "uart_log", &log_value) == ESP_OK) {
                    log_enabled = log_value != 0;
                }
                nvs_close(mode_nvs);
            }
            {
                std::lock_guard<std::mutex> lock(this_->mutex_);
                if (!this_->ota_url_.empty()) {
                    cJSON_AddStringToObject(json, "ota_url", this_->ota_url_.c_str());
                }
                cJSON_AddNumberToObject(json, "max_tx_power", this_->max_tx_power_);
                cJSON_AddStringToObject(json, "wifi_mode", this_->wifi_mode_.c_str());
                cJSON_AddBoolToObject(json, "ros_domain_id_set", this_->ros_domain_id_set_);
                cJSON_AddNumberToObject(json, "ros_domain_id", this_->ros_domain_id_);
                cJSON_AddStringToObject(json, "agent_ip", this_->agent_ip_.c_str());
                cJSON_AddStringToObject(json, "ap_agent_ip", this_->ap_agent_ip_.c_str());
                cJSON_AddNumberToObject(json, "agent_port", this_->agent_port_);
                cJSON_AddStringToObject(json, "transport_mode", transport_mode);
                cJSON_AddNumberToObject(json, "uart_baud", uart_baud > 0 ? uart_baud : 115200);
                cJSON_AddBoolToObject(json, "log_enabled", log_enabled);
            }

            // 发送 JSON 响应。 / Send the JSON response.
            char *json_str = cJSON_PrintUnformatted(json);
            cJSON_Delete(json);
            if (!json_str) {
                httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to print JSON");
                return ESP_FAIL;
            }

            httpd_resp_set_type(req, "application/json");
            httpd_resp_set_hdr(req, "Connection", "close");
            httpd_resp_send(req, json_str, strlen(json_str));
            free(json_str);
            return ESP_OK;
        },
        .user_ctx = this
    };
    ESP_ERROR_CHECK(httpd_register_uri_handler(server_, &advanced_config));

    // 注册 /advanced/submit 接口。 / Register the /advanced/submit endpoint.
    httpd_uri_t advanced_submit = {
        .uri = "/advanced/submit",
        .method = HTTP_POST,
        .handler = [](httpd_req_t *req) -> esp_err_t {
            char *buf;
            size_t buf_len = req->content_len;
            if (buf_len > 1024) {
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Payload too large");
                return ESP_FAIL;
            }

            buf = (char *)malloc(buf_len + 1);
            if (!buf) {
                httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to allocate memory");
                return ESP_FAIL;
            }

            int ret = httpd_req_recv(req, buf, buf_len);
            if (ret <= 0) {
                free(buf);
                if (ret == HTTPD_SOCK_ERR_TIMEOUT) {
                    httpd_resp_send_408(req);
                } else {
                    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Failed to receive request");
                }
                return ESP_FAIL;
            }
            buf[ret] = '\0';

            // 解析 JSON 数据。 / Parse the JSON data.
            cJSON *json = cJSON_Parse(buf);
            free(buf);
            if (!json) {
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
                return ESP_FAIL;
            }

            // 获取当前对象。 / Get the current object.
            auto *this_ = static_cast<WifiConfigurationAp *>(req->user_ctx);

            // Validate the optional Agent UDP port and transport mode before changing state.
            cJSON *transport_mode = cJSON_GetObjectItemCaseSensitive(json, "transport_mode");
            if (transport_mode != nullptr && (!cJSON_IsString(transport_mode) ||
                (strcasecmp(transport_mode->valuestring, "WIFI") != 0 &&
                 strcasecmp(transport_mode->valuestring, "UART") != 0 &&
                 strcasecmp(transport_mode->valuestring, "CDC") != 0))) {
                cJSON_Delete(json);
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "transport_mode must be WIFI or UART");
                return ESP_FAIL;
            }
            cJSON *agent_port = cJSON_GetObjectItemCaseSensitive(json, "agent_port");
            if (agent_port != nullptr &&
                (!cJSON_IsNumber(agent_port) ||
                 agent_port->valuedouble != agent_port->valueint ||
                 agent_port->valueint < 1 || agent_port->valueint > 65535)) {
                cJSON_Delete(json);
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                                    "Agent port must be an integer from 1 to 65535");
                return ESP_FAIL;
            }
            const bool update_agent_port = cJSON_IsNumber(agent_port);
            const uint16_t requested_agent_port = update_agent_port
                ? (uint16_t)agent_port->valueint : this_->agent_port_;

            // 打开 NVS。 / Open NVS.
            nvs_handle_t nvs;
            esp_err_t err = nvs_open("wifi", NVS_READWRITE, &nvs);
            if (err != ESP_OK) {
                cJSON_Delete(json);
                httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to open NVS");
                return ESP_FAIL;
            }

            // 保存 OTA URL。 / Save the OTA URL.
            cJSON *ota_url = cJSON_GetObjectItem(json, "ota_url");
            if (cJSON_IsString(ota_url) && ota_url->valuestring) {
                this_->ota_url_ = ota_url->valuestring;
                err = nvs_set_str(nvs, "ota_url", this_->ota_url_.c_str());
                if (err != ESP_OK) {
                    ESP_LOGE(TAG, "Failed to save OTA URL: %d", err);
                }
            }

            // 保存 Wi-Fi 发射功率。 / Save the Wi-Fi transmit power.
            cJSON *max_tx_power = cJSON_GetObjectItem(json, "max_tx_power");
            if (cJSON_IsNumber(max_tx_power)) {
                this_->max_tx_power_ = max_tx_power->valueint;
                err = esp_wifi_set_max_tx_power(this_->max_tx_power_);
                if (err != ESP_OK) {
                    ESP_LOGE(TAG, "Failed to set WiFi power: %d", err);
                    // 提前返回前必须释放 JSON 与 NVS 句柄。 / Release the JSON tree and the NVS handle before returning early.
                    cJSON_Delete(json);
                    nvs_close(nvs);
                    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to set WiFi power");
                    return ESP_FAIL;
                }
                err = nvs_set_i8(nvs, "max_tx_power", this_->max_tx_power_);
                if (err != ESP_OK) {
                    ESP_LOGE(TAG, "Failed to save WiFi power: %d", err);
                }
            }

            cJSON *ros_domain_id = cJSON_GetObjectItem(json, "ros_domain_id");
            if (cJSON_IsNumber(ros_domain_id) &&
                ros_domain_id->valueint >= 0 && ros_domain_id->valueint <= 232) {
                this_->ros_domain_id_ = ros_domain_id->valueint;
                err = nvs_set_i32(nvs, "ros_domain_id", this_->ros_domain_id_);
                if (err != ESP_OK) {
                    ESP_LOGE(TAG, "Failed to save ROS_DOMAIN_ID: %d", err);
                }
            }

            cJSON *agent_ip = cJSON_GetObjectItem(json, "agent_ip");
            if (cJSON_IsString(agent_ip) && agent_ip->valuestring != NULL) {
                this_->agent_ip_ = agent_ip->valuestring;
                err = nvs_set_str(nvs, "agent_ip", this_->agent_ip_.c_str());
                if (err != ESP_OK) {
                    ESP_LOGE(TAG, "Failed to save agent_ip: %d", err);
                }
            }

            cJSON *log_enabled = cJSON_GetObjectItem(json, "log_enabled");
            if (cJSON_IsBool(log_enabled)) {
                err = nvs_set_u8(nvs, "uart_log", cJSON_IsTrue(log_enabled) ? 1 : 0);
                if (err != ESP_OK) {
                    ESP_LOGE(TAG, "Failed to save uart_log: %d", err);
                }
            }

            if (transport_mode != nullptr) {
                const bool uart_mode = strcasecmp(transport_mode->valuestring, "UART") == 0 ||
                                       strcasecmp(transport_mode->valuestring, "CDC") == 0;
                err = nvs_set_u8(nvs, "ros_transport", uart_mode ? 1 : 0);
                if (err != ESP_OK) {
                    ESP_LOGE(TAG, "Failed to save transport mode: %d", err);
                }
            }

            cJSON *uart_baud = cJSON_GetObjectItem(json, "uart_baud");
            if (cJSON_IsNumber(uart_baud) && uart_baud->valueint > 0) {
                err = nvs_set_u32(nvs, "uart_baud", static_cast<uint32_t>(uart_baud->valueint));
                if (err != ESP_OK) {
                    ESP_LOGE(TAG, "Failed to save uart_baud: %d", err);
                }
            }

            // 保存 micro-ROS Agent UDP 端口。 / Save the micro-ROS Agent UDP port.
            if (update_agent_port) {
                err = nvs_set_u16(nvs, "agent_port", requested_agent_port);
                if (err != ESP_OK) {
                    ESP_LOGE(TAG, "Failed to save agent_port: %d", err);
                    cJSON_Delete(json);
                    nvs_close(nvs);
                    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                                        "Failed to save Agent port");
                    return ESP_FAIL;
                }
            }

            // 提交更改。 / Commit the changes.
            err = nvs_commit(nvs);
            nvs_close(nvs);
            cJSON_Delete(json);

            if (err != ESP_OK) {
                httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to save configuration");
                return ESP_FAIL;
            }
            if (update_agent_port) {
                std::lock_guard<std::mutex> lock(this_->mutex_);
                this_->agent_port_ = requested_agent_port;
            }

            // 发送成功响应。 / Send the success response.
            httpd_resp_set_type(req, "application/json");
            httpd_resp_set_hdr(req, "Connection", "close");
            httpd_resp_send(req, "{\"success\":true}", HTTPD_RESP_USE_STRLEN);

            ESP_LOGI(TAG, "Saved settings: ota_url=%s, max_tx_power=%d, ROS_DOMAIN_ID=%ld, agent_port=%u",
                this_->ota_url_.c_str(), this_->max_tx_power_,
                (long)this_->ros_domain_id_, (unsigned)this_->agent_port_);
            return ESP_OK;
        },
        .user_ctx = this
    };
    ESP_ERROR_CHECK(httpd_register_uri_handler(server_, &advanced_submit));

    // 注册 /transport/submit 接口。 / Register the /transport/submit endpoint.
    httpd_uri_t transport_submit = {
        .uri = "/transport/submit",
        .method = HTTP_POST,
        .handler = [](httpd_req_t *req) -> esp_err_t {
            char *buf;
            size_t buf_len = req->content_len;
            if (buf_len > 1024) {
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Payload too large");
                return ESP_FAIL;
            }

            buf = (char *)malloc(buf_len + 1);
            if (!buf) {
                httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to allocate memory");
                return ESP_FAIL;
            }

            int ret = httpd_req_recv(req, buf, buf_len);
            if (ret <= 0) {
                free(buf);
                if (ret == HTTPD_SOCK_ERR_TIMEOUT) {
                    httpd_resp_send_408(req);
                } else {
                    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Failed to receive request");
                }
                return ESP_FAIL;
            }
            buf[ret] = '\0';

            cJSON *json = cJSON_Parse(buf);
            free(buf);
            if (!json) {
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
                return ESP_FAIL;
            }

            auto *this_ = static_cast<WifiConfigurationAp *>(req->user_ctx);

            cJSON *transport_mode = cJSON_GetObjectItemCaseSensitive(json, "transport_mode");
            if (transport_mode != nullptr && (!cJSON_IsString(transport_mode) ||
                (strcasecmp(transport_mode->valuestring, "WIFI") != 0 &&
                 strcasecmp(transport_mode->valuestring, "UART") != 0 &&
                 strcasecmp(transport_mode->valuestring, "CDC") != 0))) {
                cJSON_Delete(json);
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "transport_mode must be WIFI or UART");
                return ESP_FAIL;
            }

            cJSON *ros_domain_id = cJSON_GetObjectItemCaseSensitive(json, "ros_domain_id");
            if (ros_domain_id != nullptr && (!cJSON_IsNumber(ros_domain_id) ||
                ros_domain_id->valueint < 0 || ros_domain_id->valueint > 232)) {
                cJSON_Delete(json);
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid ros_domain_id (must be 0-232)");
                return ESP_FAIL;
            }

            nvs_handle_t nvs;
            esp_err_t err = nvs_open("wifi", NVS_READWRITE, &nvs);
            if (err != ESP_OK) {
                cJSON_Delete(json);
                httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to open NVS");
                return ESP_FAIL;
            }

            if (transport_mode != nullptr) {
                const bool uart_mode = strcasecmp(transport_mode->valuestring, "UART") == 0 ||
                                       strcasecmp(transport_mode->valuestring, "CDC") == 0;
                nvs_set_u8(nvs, "ros_transport", uart_mode ? 1 : 0);
            }

            if (ros_domain_id != nullptr) {
                this_->ros_domain_id_ = ros_domain_id->valueint;
                this_->ros_domain_id_set_ = true;
                nvs_set_i32(nvs, "ros_domain_id", this_->ros_domain_id_);
            }

            err = nvs_commit(nvs);
            nvs_close(nvs);
            cJSON_Delete(json);

            if (err != ESP_OK) {
                httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to commit NVS");
                return ESP_FAIL;
            }

            httpd_resp_set_type(req, "application/json");
            httpd_resp_set_hdr(req, "Connection", "close");
            httpd_resp_send(req, "{\"success\":true}", HTTPD_RESP_USE_STRLEN);
            ESP_LOGI(TAG, "Transport settings saved: ros_domain_id=%ld", (long)this_->ros_domain_id_);
            return ESP_OK;
        },
        .user_ctx = this
    };
    ESP_ERROR_CHECK(httpd_register_uri_handler(server_, &transport_submit));

    ESP_LOGI(TAG, "Web server started");
}

void WifiConfigurationAp::ReleaseTemporaryStaLink()
{
    // Release the validation link while leaving the AP on the channel selected by the Wi-Fi driver.
    // 释放验证用 STA 链路，同时保留 Wi-Fi 驱动选定的 AP 信道。
    xEventGroupClearBits(event_group_, WIFI_DISCONNECTED_BIT);
    esp_err_t disconnect_err = esp_wifi_disconnect();
    if (disconnect_err == ESP_OK) {
        EventBits_t bits = xEventGroupWaitBits(event_group_, WIFI_DISCONNECTED_BIT,
                                               pdTRUE, pdFALSE,
                                               pdMS_TO_TICKS(1500));
        if ((bits & WIFI_DISCONNECTED_BIT) == 0) {
            ESP_LOGW(TAG, "Timed out waiting for temporary STA disconnect");
        }
    } else {
        ESP_LOGI(TAG, "Temporary STA was already disconnected: %s",
                 esp_err_to_name(disconnect_err));
    }
}

bool WifiConfigurationAp::ConnectToWifi(const std::string &ssid,
                                        const std::string &password)
{
    if (ssid.empty()) {
        ESP_LOGE(TAG, "SSID cannot be empty");
        return false;
    }

    if (ssid.length() > 32) {  // Maximum Wi-Fi SSID length. / Wi-Fi SSID 最大长度。
        ESP_LOGE(TAG, "SSID too long");
        return false;
    }

    if (password.length() > 64) {
        ESP_LOGE(TAG, "Password too long");
        return false;
    }

    is_connecting_ = true;
    last_disconnect_reason_ = 0;
    esp_wifi_scan_stop();
    scan_in_progress_ = false;

    // 目标路由器常在信道切换后先回 "Refused Temporarily"（status 30）并给出
    // Comeback Time；驱动内部重试过于密集、不遵守该时间，因此首轮往往失败。
    // 失败后等 3 秒重试一次，让路由器状态先稳定下来。
    // / The target router often answers the first association with
    // "Refused Temporarily" (status 30) plus a Comeback Time right after the
    // channel switch. The driver retries far too quickly to honour it, so the
    // first attempt usually fails; waiting ~3 s and retrying once makes the
    // single user-visible attempt reliable.
    static constexpr int kMaxAttempts = 2;
    static constexpr int kRetryDelayMs = 3000;
    bool connected = false;

    for (int attempt = 1; attempt <= kMaxAttempts && !connected; ++attempt) {
        if (attempt > 1) {
            ESP_LOGI(TAG, "WiFi attempt %d/%d after %d ms settle delay",
                     attempt, kMaxAttempts, kRetryDelayMs);
            vTaskDelay(pdMS_TO_TICKS(kRetryDelayMs));
        }

        xEventGroupClearBits(event_group_,
                             WIFI_CONNECTED_BIT | WIFI_FAIL_BIT |
                             WIFI_DISCONNECTED_BIT);

        wifi_config_t wifi_config = {};
        // Lengths are already bounded, so copy exactly. strlcpy would truncate a
        // 32-character SSID and make that valid network impossible to join.
        // 长度已在上方限制，因此精确复制；strlcpy 会截断 32 字符 SSID，导致合法网络无法连接。
        memcpy(wifi_config.sta.ssid, ssid.c_str(), ssid.length());
        memcpy(wifi_config.sta.password, password.c_str(), password.length());
        // 不指定信道：让驱动自己扫描并处理 AP/STA 的信道协调。之前把扫描到的
        // 信道写进来，驱动会在配置阶段就把共用射频硬切过去，配网页因此掉线。
        // / Do not pin a channel: leave it to the driver, which scans and handles
        // the AP/STA channel coordination itself. Writing the scanned channel here
        // made the driver hop the shared radio during configuration, which is what
        // dropped the provisioning page.
        wifi_config.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
        // 驱动内部只重试一次，避免几毫秒内连续关联、每次撞上路由器的 Comeback Time。
        // / Keep the driver's own retries to one so it cannot hammer the router
        // within milliseconds and hit the same Comeback Time every time.
        wifi_config.sta.failure_retry_cnt = 1;
        // Wi-Fi 6 and WPA2/WPA3 transition routers may require PMF capability even
        // when PMF itself is optional.
        // Wi-Fi 6 与 WPA2/WPA3 过渡路由器可能要求 STA 声明支持 PMF，即使 PMF 并非强制。
        wifi_config.sta.threshold.authmode = password.empty() ? WIFI_AUTH_OPEN
                                                              : WIFI_AUTH_WPA2_PSK;
        wifi_config.sta.pmf_cfg.capable = true;
        wifi_config.sta.pmf_cfg.required = false;

        esp_err_t config_err = esp_wifi_set_config(WIFI_IF_STA, &wifi_config);
        if (config_err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to configure target Wi-Fi: %s",
                     esp_err_to_name(config_err));
            last_disconnect_reason_ = -(int)config_err;
            continue;
        }

        esp_err_t connect_err = esp_wifi_connect();
        if (connect_err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to connect to WiFi: %s",
                     esp_err_to_name(connect_err));
            last_disconnect_reason_ = -(int)connect_err;
            continue;
        }
        ESP_LOGI(TAG, "Connecting to WiFi %s (attempt %d/%d)",
                 ssid.c_str(), attempt, kMaxAttempts);

        // Association/authentication is enough to validate the credentials; DHCP
        // runs normally after reboot.
        // 关联与认证成功即可确认凭据有效；DHCP 在重启后按正常 STA 流程执行。
        EventBits_t bits = xEventGroupWaitBits(event_group_,
                                               WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
                                               pdTRUE, pdFALSE,
                                               pdMS_TO_TICKS(15000));
        if (bits & WIFI_CONNECTED_BIT) {
            connected = true;
            break;
        }

        if (bits == 0) {
            // 超时说明驱动可能仍在 connecting，先取消这次尝试，否则下一次
            // esp_wifi_connect() 会因 ESP_ERR_WIFI_STATE 变成空操作。
            // / Timed out, so the driver may still be connecting. Cancel the
            // in-flight attempt, otherwise the next esp_wifi_connect() returns
            // ESP_ERR_WIFI_STATE and the retry would be a no-op.
            esp_wifi_disconnect();
        }
        if (last_disconnect_reason_.load() == 0) {
            // Association did not complete before the validation deadline.
            // 关联未在验证期限内完成。
            last_disconnect_reason_ = -3;
        }
    }

    is_connecting_ = false;

    if (connected) {
        ESP_LOGI(TAG, "Wi-Fi credentials accepted by %s", ssid.c_str());
        ReleaseTemporaryStaLink();
        return true;
    }

    ESP_LOGE(TAG, "Failed to connect to WiFi %s after %d attempts",
             ssid.c_str(), kMaxAttempts);
    ReleaseTemporaryStaLink();
    return false;
}

void WifiConfigurationAp::Save(const std::string &ssid, const std::string &password)
{
    ESP_LOGI(TAG, "Save SSID %s %d", ssid.c_str(), ssid.length());
    SsidManager::GetInstance().AddSsid(ssid, password);
}

void WifiConfigurationAp::WifiEventHandler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data)
{
    WifiConfigurationAp* self = static_cast<WifiConfigurationAp*>(arg);
    if (event_id == WIFI_EVENT_AP_STACONNECTED) {
        wifi_event_ap_staconnected_t* event = (wifi_event_ap_staconnected_t*) event_data;
        ESP_LOGI(TAG, "Station " MACSTR " joined, AID=%d", MAC2STR(event->mac), event->aid);
    } else if (event_id == WIFI_EVENT_AP_STADISCONNECTED) {
        wifi_event_ap_stadisconnected_t* event = (wifi_event_ap_stadisconnected_t*) event_data;
        ESP_LOGI(TAG, "Station " MACSTR " left, AID=%d", MAC2STR(event->mac), event->aid);
    } else if (event_id == WIFI_EVENT_STA_CONNECTED) {
        ESP_LOGI(TAG, "STA connected to target AP");
        if (self->is_connecting_.load()) {
            xEventGroupSetBits(self->event_group_, WIFI_CONNECTED_BIT);
        }
    } else if (event_id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t* event = (wifi_event_sta_disconnected_t*) event_data;
        if (self->is_connecting_.load()) {
            self->last_disconnect_reason_ = event->reason;
            ESP_LOGW(TAG, "STA validation disconnected, reason: %d", event->reason);
            xEventGroupSetBits(self->event_group_, WIFI_FAIL_BIT);
        } else {
            ESP_LOGI(TAG, "STA validation connection closed, reason: %d", event->reason);
        }
        xEventGroupSetBits(self->event_group_, WIFI_DISCONNECTED_BIT);
    } else if (event_id == WIFI_EVENT_SCAN_DONE) {
        // Ignore driver-internal scans; only explicit UI scans own this cache.
        // 忽略驱动内部扫描；只有页面显式触发的扫描才更新此缓存。
        if (!self->scan_in_progress_.load()) {
            return;
        }
        {
            std::lock_guard<std::mutex> lock(self->mutex_);
            uint16_t ap_num = 0;
            esp_wifi_scan_get_ap_num(&ap_num);

            self->ap_records_.resize(ap_num);
            if (ap_num > 0) {
                esp_wifi_scan_get_ap_records(&ap_num, self->ap_records_.data());
            }
        }
        // Increment only after records are cached so clients can distinguish
        // a newly completed scan from an older snapshot.
        // 仅在结果写入缓存后递增代次，使客户端能区分新完成的扫描与旧快照。
        self->scan_generation_.fetch_add(1);
        self->scan_in_progress_ = false;
    }
}

void WifiConfigurationAp::IpEventHandler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data)
{
    (void)arg;
    (void)event_base;
    if (event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        ESP_LOGI(TAG, "Got IP:" IPSTR, IP2STR(&event->ip_info.ip));
    }
}

void WifiConfigurationAp::StartConfigServer()
{
    if (config_server_running_.exchange(true)) {
        return;
    }
    if (xTaskCreate(&WifiConfigurationAp::ConfigServerTaskEntry, "wifi_cfg_tcp", 6144, this, 5,
                    &config_server_task_) != pdPASS) {
        ESP_LOGE(TAG, "Cannot start the port-%u configuration service", kConfigServerPort);
        config_server_running_ = false;
        config_server_task_ = nullptr;
        return;
    }
    ESP_LOGI(TAG, "Configuration service listening on %s:%u", ap_ip_.c_str(), kConfigServerPort);
}

std::string WifiConfigurationAp::GetDiscoverySn()
{
    // 序列号与热点名使用同一段 MAC 字节（后四字节的八位十六进制），因此两种模式下一致，
    // 且 STA 模式没有热点名时同样可用。
    // / The serial number reuses the same MAC bytes as the hotspot name (eight hex digits
    // from the last four bytes), so it is identical in both modes and still available when
    // STA mode has no hotspot name.
    uint8_t mac[6];
#if CONFIG_IDF_TARGET_ESP32P4
    esp_wifi_get_mac(WIFI_IF_AP, mac);
#else
    ESP_ERROR_CHECK(esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP));
#endif
    char sn[9];
    snprintf(sn, sizeof(sn), "%02X%02X%02X%02X", mac[2], mac[3], mac[4], mac[5]);
    return std::string(sn);
}

void WifiConfigurationAp::StartDiscoveryServer()
{
    if (discovery_running_.exchange(true)) {
        return;
    }
    if (xTaskCreate(&WifiConfigurationAp::DiscoveryTaskEntry, "wifi_discovery", 4096, this, 5,
                    &discovery_task_) != pdPASS) {
        ESP_LOGE(TAG, "Cannot start the port-%u discovery service", kDiscoveryPort);
        discovery_running_ = false;
        discovery_task_ = nullptr;
        return;
    }
    ESP_LOGI(TAG, "Discovery service starting on %s:%u", ap_ip_.c_str(), kDiscoveryPort);
}

void WifiConfigurationAp::DiscoveryTaskEntry(void *argument)
{
    auto *self = static_cast<WifiConfigurationAp *>(argument);

    const int socket_fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (socket_fd < 0) {
        ESP_LOGE(TAG, "Port-%u discovery socket failed: errno=%d", kDiscoveryPort, errno);
        self->discovery_running_ = false;
        self->discovery_task_ = nullptr;
        vTaskDelete(nullptr);
        return;
    }
    self->discovery_socket_ = socket_fd;

    const int reuse_address = 1;
    setsockopt(socket_fd, SOL_SOCKET, SO_REUSEADDR, &reuse_address, sizeof(reuse_address));
    // 允许向广播地址发包，为将来主动广播预留；当前只回单播应答。
    // / Allow sending to a broadcast address for future use; replies are unicast today.
    const int broadcast_enabled = 1;
    setsockopt(socket_fd, SOL_SOCKET, SO_BROADCAST, &broadcast_enabled,
               sizeof(broadcast_enabled));

    sockaddr_in address = {};
    address.sin_family = AF_INET;
    address.sin_port = htons(static_cast<uint16_t>(kDiscoveryPort));
    // 绑定通配地址：AP、STA 与 AP+STA 下都随接口地址存在，热点地址在 STA 模式下并不存在。
    // / Bind the wildcard address so the socket follows whichever interface addresses
    // exist; the hotspot address does not exist in STA mode.
    address.sin_addr.s_addr = htonl(INADDR_ANY);

    if (bind(socket_fd, reinterpret_cast<const sockaddr *>(&address), sizeof(address)) != 0) {
        ESP_LOGE(TAG, "Port-%u discovery bind failed: errno=%d", kDiscoveryPort, errno);
        close(socket_fd);
        self->discovery_socket_ = -1;
        self->discovery_running_ = false;
        self->discovery_task_ = nullptr;
        vTaskDelete(nullptr);
        return;
    }

    // 序列号在任务里算一次：热点名在运行期不变。
    // / The serial number is resolved once: the hotspot name does not change at runtime.
    std::string reply = std::string(kDiscoveryRobotType) + ":" + self->GetDiscoverySn() + "\n";
    ESP_LOGI(TAG, "Port-%u discovery service ready, answering %s", kDiscoveryPort,
             reply.c_str());

    char request[64];
    while (self->discovery_running_.load()) {
        sockaddr_in peer = {};
        socklen_t peer_length = sizeof(peer);
        const int received = recvfrom(socket_fd, request, sizeof(request) - 1, 0,
                                      reinterpret_cast<sockaddr *>(&peer), &peer_length);
        if (received <= 0) {
            if (!self->discovery_running_.load()) {
                break;
            }
            // 读取失败不应让服务退出，稍后重试。
            // / A failed receive must not end the service; retry shortly.
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        request[received] = '\0';

        // 只应答约定令牌，其它报文一律忽略，避免被无关广播牵着走。
        // / Answer the agreed token only and ignore everything else, so stray broadcasts
        // cannot make the board reply.
        if (strncmp(request, kDiscoveryRequest, strlen(kDiscoveryRequest)) != 0) {
            ESP_LOGD(TAG, "Port-%u ignored a foreign datagram: %s", kDiscoveryPort, request);
            continue;
        }
        sendto(socket_fd, reply.c_str(), reply.size(), 0,
               reinterpret_cast<const sockaddr *>(&peer), peer_length);
        ESP_LOGI(TAG, "Port-%u discovery reply sent to %s", kDiscoveryPort,
                 inet_ntoa(peer.sin_addr));
    }

    if (self->discovery_socket_ == socket_fd) {
        self->discovery_socket_ = -1;
    }
    close(socket_fd);
    self->discovery_task_ = nullptr;
    ESP_LOGI(TAG, "Port-%u discovery service stopped", kDiscoveryPort);
    vTaskDelete(nullptr);
}

void WifiConfigurationAp::StartEchoServer()
{
    if (echo_server_running_.exchange(true)) {
        return;
    }
    if (xTaskCreate(&WifiConfigurationAp::EchoServerTaskEntry, "wifi_echo", 6144, this, 5,
                    &echo_server_task_) != pdPASS) {
        ESP_LOGE(TAG, "Cannot start the port-%u rosbridge forwarder", kEchoServerPort);
        echo_server_running_ = false;
        echo_server_task_ = nullptr;
        return;
    }
    ESP_LOGI(TAG, "Port-%u rosbridge forwarder starting", kEchoServerPort);
}

void WifiConfigurationAp::EchoServerTaskEntry(void *argument)
{
    auto *self = static_cast<WifiConfigurationAp *>(argument);

    const int listening_fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (listening_fd < 0) {
        ESP_LOGE(TAG, "Port-%u echo socket failed: errno=%d", kEchoServerPort, errno);
        self->echo_server_running_ = false;
        self->echo_server_task_ = nullptr;
        vTaskDelete(nullptr);
        return;
    }
    self->echo_server_socket_ = listening_fd;

    const int reuse_address = 1;
    setsockopt(listening_fd, SOL_SOCKET, SO_REUSEADDR, &reuse_address, sizeof(reuse_address));

    sockaddr_in address = {};
    address.sin_family = AF_INET;
    address.sin_port = htons(static_cast<uint16_t>(kEchoServerPort));
    // 与发现服务一致：绑定通配地址，AP 与 STA 模式下都能被访问。
    // / Same as the discovery service: bind the wildcard address so the port is reachable
    // in AP and STA mode alike.
    address.sin_addr.s_addr = htonl(INADDR_ANY);

    if (bind(listening_fd, reinterpret_cast<const sockaddr *>(&address), sizeof(address)) != 0 ||
        listen(listening_fd, kEchoServerBacklog) != 0) {
        ESP_LOGE(TAG, "Port-%u echo listen failed: errno=%d", kEchoServerPort, errno);
        close(listening_fd);
        self->echo_server_socket_ = -1;
        self->echo_server_running_ = false;
        self->echo_server_task_ = nullptr;
        vTaskDelete(nullptr);
        return;
    }

    ESP_LOGI(TAG, "Port-%u rosbridge forwarder ready", kEchoServerPort);

    while (self->echo_server_running_.load()) {
        sockaddr_in peer = {};
        socklen_t peer_length = sizeof(peer);
        const int client_fd =
            accept(listening_fd, reinterpret_cast<sockaddr *>(&peer), &peer_length);
        if (client_fd < 0) {
            if (!self->echo_server_running_.load()) {
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        self->HandleEchoClient(client_fd);
        close(client_fd);
    }

    if (self->echo_server_socket_ == listening_fd) {
        self->echo_server_socket_ = -1;
    }
    close(listening_fd);
    self->echo_server_task_ = nullptr;
    ESP_LOGI(TAG, "Port-%u rosbridge forwarder stopped", kEchoServerPort);
    vTaskDelete(nullptr);
}

void WifiConfigurationAp::HandleEchoClient(int client_fd)
{
    // STA → agent_ip_；AP → ap_agent_ip_。电脑 rosbridge 端口固定 9090，不用 agent_port_（8888）。
    // / STA uses agent_ip_; AP uses ap_agent_ip_. Upstream port is always 9090, never agent_port_.
    const bool ap_mode = (wifi_mode_ == "ap" || wifi_mode_ == "AP");
    std::string upstream_ip;
    if (ap_mode) {
        upstream_ip = ap_agent_ip_.empty() ? kApModeDefaultAgentIp : ap_agent_ip_;
    } else {
#ifdef CONFIG_MICRO_ROS_AGENT_IP
        upstream_ip = agent_ip_.empty() ? CONFIG_MICRO_ROS_AGENT_IP : agent_ip_;
#else
        upstream_ip = agent_ip_.empty() ? "192.168.1.100" : agent_ip_;
#endif
    }

    const int upstream_fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (upstream_fd < 0) {
        ESP_LOGE(TAG, "Port-%u upstream socket failed: errno=%d", kEchoServerPort, errno);
        return;
    }

    timeval connect_timeout = {};
    connect_timeout.tv_sec = kUpstreamConnectTimeoutMs / 1000;
    connect_timeout.tv_usec = (kUpstreamConnectTimeoutMs % 1000) * 1000;
    setsockopt(upstream_fd, SOL_SOCKET, SO_RCVTIMEO, &connect_timeout, sizeof(connect_timeout));
    setsockopt(upstream_fd, SOL_SOCKET, SO_SNDTIMEO, &connect_timeout, sizeof(connect_timeout));

    sockaddr_in upstream = {};
    upstream.sin_family = AF_INET;
    upstream.sin_port = htons(static_cast<uint16_t>(kRosbridgeUpstreamPort));
    if (inet_aton(upstream_ip.c_str(), &upstream.sin_addr) == 0) {
        ESP_LOGE(TAG, "Port-%u bad Agent IP '%s'", kEchoServerPort, upstream_ip.c_str());
        close(upstream_fd);
        return;
    }

    if (connect(upstream_fd, reinterpret_cast<const sockaddr *>(&upstream), sizeof(upstream)) != 0) {
        ESP_LOGE(TAG, "Port-%u cannot reach %s:%u errno=%d", kEchoServerPort, upstream_ip.c_str(),
                 kRosbridgeUpstreamPort, errno);
        close(upstream_fd);
        return;
    }
    ESP_LOGI(TAG, "Port-%u forwarding phone <-> %s:%u", kEchoServerPort, upstream_ip.c_str(),
             kRosbridgeUpstreamPort);

    // 长连接：去掉连接超时，双向 select 直到任一侧关闭。
    // / Long-lived pipe: clear connect timeouts and select until either side closes.
    timeval clear_timeout = {};
    setsockopt(client_fd, SOL_SOCKET, SO_RCVTIMEO, &clear_timeout, sizeof(clear_timeout));
    setsockopt(client_fd, SOL_SOCKET, SO_SNDTIMEO, &clear_timeout, sizeof(clear_timeout));
    setsockopt(upstream_fd, SOL_SOCKET, SO_RCVTIMEO, &clear_timeout, sizeof(clear_timeout));
    setsockopt(upstream_fd, SOL_SOCKET, SO_SNDTIMEO, &clear_timeout, sizeof(clear_timeout));

    auto send_all = [](int fd, const char *data, int length) -> bool {
        int sent_total = 0;
        while (sent_total < length) {
            const int sent = send(fd, data + sent_total, length - sent_total, 0);
            if (sent <= 0) {
                return false;
            }
            sent_total += sent;
        }
        return true;
    };

    char buffer[kEchoBufferSize];
    while (true) {
        fd_set read_set;
        FD_ZERO(&read_set);
        FD_SET(client_fd, &read_set);
        FD_SET(upstream_fd, &read_set);
        const int max_fd = (client_fd > upstream_fd ? client_fd : upstream_fd) + 1;
        const int ready = select(max_fd, &read_set, nullptr, nullptr, nullptr);
        if (ready < 0) {
            if (errno == EINTR) {
                continue;
            }
            break;
        }
        if (ready == 0) {
            continue;
        }

        if (FD_ISSET(client_fd, &read_set)) {
            const int received = recv(client_fd, buffer, sizeof(buffer), 0);
            if (received <= 0 || !send_all(upstream_fd, buffer, received)) {
                break;
            }
        }
        if (FD_ISSET(upstream_fd, &read_set)) {
            const int received = recv(upstream_fd, buffer, sizeof(buffer), 0);
            if (received <= 0 || !send_all(client_fd, buffer, received)) {
                break;
            }
        }
    }

    close(upstream_fd);
}

void WifiConfigurationAp::ConfigServerTaskEntry(void *argument)
{
    auto *self = static_cast<WifiConfigurationAp *>(argument);

    const int listening_fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (listening_fd < 0) {
        ESP_LOGE(TAG, "Port-%u listener socket failed: errno=%d", kConfigServerPort, errno);
        self->config_server_running_ = false;
        self->config_server_task_ = nullptr;
        vTaskDelete(nullptr);
        return;
    }
    self->config_server_socket_ = listening_fd;

    const int reuse_address = 1;
    setsockopt(listening_fd, SOL_SOCKET, SO_REUSEADDR, &reuse_address, sizeof(reuse_address));

    sockaddr_in address = {};
    address.sin_family = AF_INET;
    address.sin_port = htons(static_cast<uint16_t>(kConfigServerPort));
    // 只绑定热点地址，使该服务恰好与热点共存亡。
    // / Bind to the hotspot address only, so the service exists exactly while the hotspot does.
    if (inet_aton(self->ap_ip_.c_str(), &address.sin_addr) == 0) {
        address.sin_addr.s_addr = htonl(INADDR_ANY);
    }

    if (bind(listening_fd, reinterpret_cast<const sockaddr *>(&address), sizeof(address)) != 0 ||
        listen(listening_fd, kConfigServerBacklog) != 0) {
        ESP_LOGE(TAG, "Port-%u listen failed: errno=%d", kConfigServerPort, errno);
        close(listening_fd);
        self->config_server_socket_ = -1;
        self->config_server_running_ = false;
        self->config_server_task_ = nullptr;
        vTaskDelete(nullptr);
        return;
    }

    ESP_LOGI(TAG, "Port-%u configuration service ready", kConfigServerPort);

    while (self->config_server_running_.load()) {
        sockaddr_in peer = {};
        socklen_t peer_length = sizeof(peer);
        const int client_fd =
            accept(listening_fd, reinterpret_cast<sockaddr *>(&peer), &peer_length);
        if (client_fd < 0) {
            if (!self->config_server_running_.load()) {
                break;
            }
            // 单次 accept 失败不应让服务退出，稍后重试。
            // / A single failed accept must not end the service; retry shortly.
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        self->HandleConfigClient(client_fd);
        close(client_fd);
    }

    if (self->config_server_socket_ == listening_fd) {
        self->config_server_socket_ = -1;
    }
    close(listening_fd);
    self->config_server_task_ = nullptr;
    ESP_LOGI(TAG, "Port-%u configuration service stopped", kConfigServerPort);
    vTaskDelete(nullptr);
}

void WifiConfigurationAp::HandleConfigClient(int client_fd)
{
    timeval receive_timeout = {};
    receive_timeout.tv_sec = kConfigServerReadTimeoutMs / 1000;
    receive_timeout.tv_usec = (kConfigServerReadTimeoutMs % 1000) * 1000;
    setsockopt(client_fd, SOL_SOCKET, SO_RCVTIMEO, &receive_timeout, sizeof(receive_timeout));

    char request[kConfigServerReadLimit + 1] = {0};
    const int received = recv(client_fd, request, kConfigServerReadLimit, 0);
    if (received <= 0) {
        return;
    }
    request[received] = '\0';
    // Print the payload as received, so a request rejected by the checks below can be
    // compared against what the client meant to send.
    // 原样打印收到的报文，便于把被后续校验拒绝的请求与客户端本意对照。
    ESP_LOGI(TAG, "Port-%u received %d bytes: %s", kConfigServerPort, received, request);

    // 报文形如 {"setwifi": {"ssid": "WiFi 名称", "passwd": "WiFi 密码", "agent_ip": "电脑 IP"}}，
    // 三个字段都必需。
    // / The payload looks like {"setwifi": {"ssid": "name", "passwd": "secret", "agent_ip": "pc ip"}};
    // all three fields are required.
    cJSON *root = cJSON_Parse(request);
    if (root == nullptr) {
        SendConfigReply(client_fd, "{\"success\":false,\"error\":\"invalid_json\"}");
        return;
    }

    cJSON *setwifi = cJSON_GetObjectItemCaseSensitive(root, "setwifi");
    cJSON *ssid_item = setwifi ? cJSON_GetObjectItemCaseSensitive(setwifi, "ssid") : nullptr;
    cJSON *passwd_item = setwifi ? cJSON_GetObjectItemCaseSensitive(setwifi, "passwd") : nullptr;
    if (!cJSON_IsString(ssid_item) || ssid_item->valuestring[0] == '\0' ||
        !cJSON_IsString(passwd_item)) {
        cJSON_Delete(root);
        SendConfigReply(client_fd, "{\"success\":false,\"error\":\"invalid_params\"}");
        return;
    }

    const std::string ssid(ssid_item->valuestring);
    const std::string password(passwd_item->valuestring);

    // agent_ip 必需：按点分十进制校验后写入 NVS。
    // / agent_ip is mandatory: it is validated as a dotted-quad IPv4 literal and stored
    // in NVS.
    cJSON *agent_ip_item = cJSON_GetObjectItemCaseSensitive(setwifi, "agent_ip");
    if (!cJSON_IsString(agent_ip_item) || agent_ip_item->valuestring == nullptr ||
        agent_ip_item->valuestring[0] == '\0') {
        cJSON_Delete(root);
        ESP_LOGW(TAG, "Port-%u payload is missing agent_ip", kConfigServerPort);
        SendConfigReply(client_fd, "{\"success\":false,\"error\":\"invalid_params\"}");
        return;
    }
    esp_ip4_addr_t parsed_agent_ip = {};
    if (esp_netif_str_to_ip4(agent_ip_item->valuestring, &parsed_agent_ip) != ESP_OK) {
        cJSON_Delete(root);
        ESP_LOGW(TAG, "Port-%u payload has an invalid agent_ip: %s", kConfigServerPort,
                 agent_ip_item->valuestring);
        SendConfigReply(client_fd, "{\"success\":false,\"error\":\"invalid_agent_ip\"}");
        return;
    }
    const std::string agent_ip(agent_ip_item->valuestring);

    // ROS_DOMAIN_ID 与 PORT 可选：给了就校验并写入，未给则保留已存值。
    // / ROS_DOMAIN_ID and PORT are optional: when present they are validated and stored,
    // otherwise the stored values stay untouched.
    int32_t requested_domain_id = 0;
    bool update_domain_id = false;
    if (!ParseOptionalIntegerField(setwifi, "ROS_DOMAIN_ID", 0, 2147483647, requested_domain_id)) {
        cJSON_Delete(root);
        ESP_LOGW(TAG, "Port-%u payload has an invalid ROS_DOMAIN_ID", kConfigServerPort);
        SendConfigReply(client_fd, "{\"success\":false,\"error\":\"invalid_ros_domain_id\"}");
        return;
    }
    update_domain_id = cJSON_GetObjectItemCaseSensitive(setwifi, "ROS_DOMAIN_ID") != nullptr;

    int32_t requested_port = 0;
    if (!ParseOptionalIntegerField(setwifi, "PORT", 1, 65535, requested_port)) {
        cJSON_Delete(root);
        ESP_LOGW(TAG, "Port-%u payload has an invalid PORT", kConfigServerPort);
        SendConfigReply(client_fd, "{\"success\":false,\"error\":\"invalid_port\"}");
        return;
    }
    const bool update_port = cJSON_GetObjectItemCaseSensitive(setwifi, "PORT") != nullptr;

    cJSON_Delete(root);

    // 复用配网校验状态，避免网页提交与本端口同时占用同一射频。
    // / Share the provisioning state so an HTTP submit and this port cannot validate at once.
    StaConnectionState previous_state =
        sta_connection_state_.exchange(StaConnectionState::Connecting);
    if (previous_state == StaConnectionState::Connecting) {
        SendConfigReply(client_fd, "{\"success\":false,\"error\":\"validation_in_progress\"}");
        return;
    }

    last_disconnect_reason_ = 0;
    if (!ConnectToWifi(ssid, password)) {
        sta_connection_state_ = StaConnectionState::Failed;
        ESP_LOGW(TAG, "Port-%u credentials rejected for %s, reason=%d",
                 kConfigServerPort, ssid.c_str(), last_disconnect_reason_.load());
        SendConfigReply(client_fd, "{\"success\":false,\"error\":\"connect_failed\"}");
        return;
    }

    Save(ssid, password);
    if (!PersistSettings("sta", requested_domain_id, update_domain_id, agent_ip, true,
                         std::string(), false, static_cast<uint16_t>(requested_port),
                         update_port)) {
        sta_connection_state_ = StaConnectionState::Failed;
        ESP_LOGW(TAG, "Port-%u credentials could not be stored for %s",
                 kConfigServerPort, ssid.c_str());
        SendConfigReply(client_fd, "{\"success\":false,\"error\":\"save_failed\"}");
        return;
    }

    sta_connection_state_ = StaConnectionState::Connected;
    ESP_LOGI(TAG, "Port-%u credentials accepted for %s (agent=%s); restarting into STA mode",
             kConfigServerPort, ssid.c_str(), agent_ip.c_str());
    // These credentials just passed validation, so the module receives them before the
    // restart below reboots this board.
    // 这些凭据刚刚通过验证，因此在下面的重启之前先交给视觉模块。
    NotifyNetworkForward(ssid, password, agent_ip);
    char reply[160];
    snprintf(reply, sizeof(reply),
             "{\"success\":true,\"state\":\"connected\",\"agent_ip\":\"%s\","
             "\"agent_port\":%u,\"ros_domain_id\":%ld}",
             agent_ip.c_str(), (unsigned)agent_port_,
             (long)(ros_domain_id_set_ ? ros_domain_id_ : 0));
    SendConfigReply(client_fd, reply);

    // 重启后由正常启动流程读取已保存的 STA 凭据入网。
    // / The normal boot path applies the stored STA credentials after the restart.
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();
}
