/**
 * @file wifi_configuration_ap.cc
 * @brief Serve the provisioning UI, validate Wi-Fi credentials, and apply saved settings.
 *
 * 提供配网页面、验证 Wi-Fi 凭据并应用已保存设置。
 */

#include "wifi_configuration_ap.h"
#include <cstdio>
#include <new>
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
#include <esp_smartconfig.h>
#include "ssid_manager.h"

#define TAG "WifiConfigurationAp"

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
}

std::string WifiConfigurationAp::GetSsid()
{
    // 读取 MAC 地址并生成唯一 SSID。 / Read the MAC address and generate a unique SSID.
    uint8_t mac[6];
#if CONFIG_IDF_TARGET_ESP32P4
    esp_wifi_get_mac(WIFI_IF_AP, mac);
#else
    ESP_ERROR_CHECK(esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP));
#endif
    char ssid[32];
    snprintf(ssid, sizeof(ssid), "%s-%02X%02X", ssid_prefix_.c_str(), mac[4], mac[5]);
    return std::string(ssid);
}

std::string WifiConfigurationAp::GetWebServerUrl()
{
    // 配网页面地址。 / Provisioning page URL: http://192.168.4.1
    return "http://192.168.4.1";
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

    // 将路由器地址设置为 192.168.4.1。 / Set the router IP address to 192.168.4.1.
    esp_netif_ip_info_t ip_info;
    IP4_ADDR(&ip_info.ip, 192, 168, 4, 1);
    IP4_ADDR(&ip_info.gw, 192, 168, 4, 1);
    IP4_ADDR(&ip_info.netmask, 255, 255, 255, 0);
    esp_netif_dhcps_stop(ap_netif_);
    esp_netif_set_ip_info(ap_netif_, &ip_info);
    esp_netif_dhcps_start(ap_netif_);
    // 启动 DNS 服务器。 / Start the DNS server.
    dns_server_.Start(ip_info.gw);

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
    strcpy((char *)wifi_config.ap.ssid, ssid.c_str());
    wifi_config.ap.ssid_len = ssid.length();
    strcpy((char *)wifi_config.ap.password, "hiwonder");
    wifi_config.ap.authmode = WIFI_AUTH_WPA_WPA2_PSK;
    wifi_config.ap.max_connection = 4;
    // 不固定 AP 信道：STA 去连目标路由器时，驱动会把 AP 与 STA 一起通过
    // CSA（信道切换通告）迁到目标信道，浏览器跟着一起切，配网全程不断线。
    // / Do not pin the AP channel: when the STA joins the target router the driver
    // moves AP and STA together via a Channel Switch Announcement, so the browser
    // follows along and stays connected throughout provisioning.

    // 启动 Wi-Fi AP。 / Start the Wi-Fi Access Point.
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_start());

#ifdef CONFIG_SOC_WIFI_SUPPORT_5G
    // 暂时仅使用 2.4 GHz Wi-Fi。 / Temporarily use only 2.4 GHz Wi-Fi.
    ESP_ERROR_CHECK(esp_wifi_set_band_mode(WIFI_BAND_MODE_2G_ONLY));
#endif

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
                                          bool ap_agent_ip_set)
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
    }
    ESP_LOGI(TAG, "Saved settings: wifi_mode=%s, ros_domain_id=%ld, agent_ip=%s, ap_agent_ip=%s",
             mode.c_str(), (long)ros_domain_id, agent_ip.c_str(),
             ap_agent_ip.empty() ? "default" : ap_agent_ip.c_str());
    return true;
}

void WifiConfigurationAp::StaConnectionTask(void* context)
{
    auto* request = static_cast<StaConnectionRequest*>(context);
    WifiConfigurationAp* self = request->owner;

    // Let the POST response leave the SoftAP before STA changes the radio channel.
    // STA 切换射频信道前，先给 POST 响应留出发送时间。
    vTaskDelay(pdMS_TO_TICKS(300));

    if (!self->ConnectToWifi(request->ssid, request->password)) {
        self->sta_connection_state_ = StaConnectionState::Failed;
        ESP_LOGW(TAG, "Provisioning validation failed for %s, reason=%d",
                 request->ssid.c_str(), self->last_disconnect_reason_.load());
        delete request;
        vTaskDelete(nullptr);
        return;
    }

    // End the temporary STA association immediately after validation so the
    // credentials can be persisted without holding the link.
    // 验证成功后立即结束临时 STA 关联，避免持久化期间仍占用该链路。
    self->ReleaseTemporaryStaLink();

    // Persist credentials only after the target AP accepts them and the
    // provisioning channel is available to the browser again.
    // 仅在目标热点接受凭据且浏览器可重新访问配网信道后持久化保存。
    self->Save(request->ssid, request->password);
    if (!self->PersistSettings("sta", request->ros_domain_id,
                               request->ros_domain_id_set, request->agent_ip,
                               request->agent_ip_set, std::string(), false)) {
        self->last_disconnect_reason_ = -1;
        self->sta_connection_state_ = StaConnectionState::Failed;
        delete request;
        vTaskDelete(nullptr);
        return;
    }

    self->last_disconnect_reason_ = 0;
    self->sta_connection_state_ = StaConnectionState::Connected;
    ESP_LOGI(TAG, "Provisioning validation succeeded for %s", request->ssid.c_str());
    delete request;
    vTaskDelete(nullptr);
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
                httpd_resp_send(req, "{\"success\":true,\"mode\":\"ap\"}", HTTPD_RESP_USE_STRLEN);
                return ESP_OK;
            }

            // STA 局域网模式需要验证 SSID 并连接网络。 / STA LAN mode validates the SSID and connects to the network.
            cJSON *ssid_item = cJSON_GetObjectItemCaseSensitive(json, "ssid");
            cJSON *password_item = cJSON_GetObjectItemCaseSensitive(json, "password");

            if (!cJSON_IsString(ssid_item) || (ssid_item->valuestring == NULL) || (strlen(ssid_item->valuestring) >= 33)) {
                // 校验失败：不写入 NVS，保持设备停留在配网模式。 / Validation failed: do not touch NVS so the device stays in provisioning mode.
                cJSON_Delete(json);
                httpd_resp_set_type(req, "application/json");
                httpd_resp_send(req, "{\"success\":false,\"error\":\"Invalid SSID\"}", HTTPD_RESP_USE_STRLEN);
                return ESP_OK;
            }

            std::string ssid_str = ssid_item->valuestring;
            std::string password_str = "";
            if (cJSON_IsString(password_item) && password_item->valuestring != NULL) {
                if (strlen(password_item->valuestring) > 64) {
                    cJSON_Delete(json);
                    httpd_resp_set_type(req, "application/json");
                    httpd_resp_send(req, "{\"success\":false,\"error\":\"Invalid Wi-Fi password\"}", HTTPD_RESP_USE_STRLEN);
                    return ESP_OK;
                }
                password_str = password_item->valuestring;
            }

            uint32_t attempt_id = 0;
            cJSON *attempt_item = cJSON_GetObjectItemCaseSensitive(json, "attempt_id");
            if (cJSON_IsNumber(attempt_item) && attempt_item->valuedouble >= 1 &&
                attempt_item->valuedouble <= 2147483647.0) {
                attempt_id = static_cast<uint32_t>(attempt_item->valuedouble);
            }

            auto* connection_request = new (std::nothrow) StaConnectionRequest{
                this_, ssid_str, password_str, agent_ip_val, ros_domain_id_val,
                ros_domain_id_set, agent_ip_set
            };
            if (connection_request == nullptr) {
                cJSON_Delete(json);
                httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to allocate connection request");
                return ESP_FAIL;
            }

            StaConnectionState previous_state =
                this_->sta_connection_state_.exchange(StaConnectionState::Connecting);
            if (previous_state == StaConnectionState::Connecting) {
                delete connection_request;
                cJSON_Delete(json);
                httpd_resp_set_type(req, "application/json");
                httpd_resp_send(req, "{\"success\":false,\"error\":\"Wi-Fi validation already in progress\"}", HTTPD_RESP_USE_STRLEN);
                return ESP_OK;
            }

            // Publish the attempt identifier before the worker can update its state.
            // 工作者更新状态前先发布尝试编号，防止浏览器读到上一次结果。
            this_->sta_attempt_id_ = attempt_id;
            this_->last_disconnect_reason_ = 0;
            BaseType_t task_created = xTaskCreate(&WifiConfigurationAp::StaConnectionTask,
                                                   "wifi_validate", 6144,
                                                   connection_request, 5, nullptr);
            if (task_created != pdPASS) {
                delete connection_request;
                this_->last_disconnect_reason_ = -2;
                this_->sta_connection_state_ = StaConnectionState::Failed;
                cJSON_Delete(json);
                httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to start Wi-Fi validation");
                return ESP_FAIL;
            }

            cJSON_Delete(json);
            // Return before AP+STA changes channel; the browser polls the result.
            httpd_resp_set_type(req, "application/json");
            httpd_resp_set_hdr(req, "Connection", "close");
            httpd_resp_send(req, "{\"success\":true,\"state\":\"connecting\"}", HTTPD_RESP_USE_STRLEN);
            return ESP_OK;
        },
        .user_ctx = this
    };
    ESP_ERROR_CHECK(httpd_register_uri_handler(server_, &form_submit));

    // The browser may temporarily lose the SoftAP while STA changes channel.
    // Polling lets it recover and receive the real validation result.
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

    auto captive_portal_handler = [](httpd_req_t *req) -> esp_err_t {
        auto *this_ = static_cast<WifiConfigurationAp *>(req->user_ctx);
        std::string url = this_->GetWebServerUrl() + "/?lang=" + this_->language_;
        // 设置内容类型以避免浏览器警告。 / Set the content type to prevent browser warnings.
        httpd_resp_set_type(req, "text/html");
        httpd_resp_set_status(req, "302 Found");
        httpd_resp_set_hdr(req, "Location", url.c_str());
        httpd_resp_set_hdr(req, "Connection", "close");
        httpd_resp_send(req, NULL, 0);
        return ESP_OK;
    };

    // 注册常见的强制门户检测接口。 / Register common captive-portal detection endpoints.
    const char* captive_portal_urls[] = {
        "/hotspot-detect.html",    // 苹果设备。 / Apple devices.
        "/generate_204*",           // 安卓设备。 / Android devices.
        "/mobile/status.php",      // 安卓设备。 / Android devices.
        "/check_network_status.txt", // Windows 设备。 / Windows devices.
        "/ncsi.txt",              // Windows 设备。 / Windows devices.
        "/fwlink/",               // Microsoft 服务。 / Microsoft services.
        "/connectivity-check.html", // Firefox 浏览器。 / Firefox browser.
        "/success.txt",           // 多种客户端。 / Various clients.
        "/portal.html",           // 多种客户端。 / Various clients.
        "/library/test/success.html" // 苹果设备。 / Apple devices.
    };

    for (const auto& url : captive_portal_urls) {
        httpd_uri_t redirect_uri = {
            .uri = url,
            .method = HTTP_GET,
            .handler = captive_portal_handler,
            .user_ctx = this
        };
        ESP_ERROR_CHECK(httpd_register_uri_handler(server_, &redirect_uri));
    }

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
    // 只断开临时 STA：AP 保留驱动迁过去的信道，浏览器因此保持关联。
    // / Tear down only the temporary STA link; the AP keeps whatever channel the
    // driver moved it to, which is what keeps the browser associated.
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

void WifiConfigurationAp::StartSmartConfig()
{
    // 注册 SmartConfig 事件处理器。 / Register the SmartConfig event handler.
    ESP_ERROR_CHECK(esp_event_handler_instance_register(SC_EVENT, ESP_EVENT_ANY_ID,
                                                        &WifiConfigurationAp::SmartConfigEventHandler, this, &sc_event_instance_));

    // 初始化 SmartConfig 配置。 / Initialize the SmartConfig configuration.
    smartconfig_start_config_t cfg = SMARTCONFIG_START_CONFIG_DEFAULT();
    // cfg.esp_touch_v2_enable_crypt = true;  // 启用加密示例。 / Example enabling encryption.
    // cfg.esp_touch_v2_key = "1234567890123456"; // 设置 16 字节加密密钥。 / Set a 16-byte encryption key.

    // 启动 SmartConfig 服务。 / Start the SmartConfig service.
    ESP_ERROR_CHECK(esp_smartconfig_start(&cfg));
    ESP_LOGI(TAG, "SmartConfig started");
}

void WifiConfigurationAp::SmartConfigEventHandler(void *arg, esp_event_base_t event_base,
                                                  int32_t event_id, void *event_data)
{
    WifiConfigurationAp *self = static_cast<WifiConfigurationAp *>(arg);

    if (event_base == SC_EVENT){
        switch (event_id){
        case SC_EVENT_SCAN_DONE:
            ESP_LOGI(TAG, "SmartConfig scan done");
            break;
        case SC_EVENT_FOUND_CHANNEL:
            ESP_LOGI(TAG, "Found SmartConfig channel");
            break;
        case SC_EVENT_GOT_SSID_PSWD:{
            ESP_LOGI(TAG, "Got SmartConfig credentials");
            smartconfig_event_got_ssid_pswd_t *evt = (smartconfig_event_got_ssid_pswd_t *)event_data;

            // evt->ssid 为 33 字节、evt->password 为 65 字节（均含结尾符），缓冲区必须与之一致。 / evt->ssid is 33 bytes and evt->password is 65 bytes (both include the terminator), so the local buffers must match.
            char ssid[33], password[65];
            memcpy(ssid, evt->ssid, sizeof(ssid));
            memcpy(password, evt->password, sizeof(password));
            ssid[sizeof(ssid) - 1] = '\0';          // 强制以 '\0' 结尾，避免按 C 串读取越界字节。 / Force NUL termination so no out-of-bounds byte is read as a C string.
            password[sizeof(password) - 1] = '\0';
            ESP_LOGI(TAG, "SmartConfig SSID: %s, Password: %s", ssid, password);
            // 保存凭据但不尝试连接 Wi-Fi，因为连接会失败。 / Save the credentials without attempting Wi-Fi connection because it would fail.
            self->Save(ssid, password);
            xTaskCreate([](void *ctx){
                ESP_LOGI(TAG, "Restarting in 3 second");
                vTaskDelay(pdMS_TO_TICKS(3000));
                esp_restart();
            }, "restart_task", 4096, NULL, 5, NULL);
            break;
        }
        case SC_EVENT_SEND_ACK_DONE:
            ESP_LOGI(TAG, "SmartConfig ACK sent");
            esp_smartconfig_stop();
            break;
        }
    }
}

void WifiConfigurationAp::Stop() {
    // 停止 SmartConfig 服务。 / Stop the SmartConfig service.
    if (sc_event_instance_) {
        esp_event_handler_instance_unregister(SC_EVENT, ESP_EVENT_ANY_ID, sc_event_instance_);
        sc_event_instance_ = nullptr;
    }
    esp_smartconfig_stop();

    // 停止 Web 服务器。 / Stop the web server.
    if (server_) {
        httpd_stop(server_);
        server_ = nullptr;
    }

    // 停止 DNS 服务器。 / Stop the DNS server.
    dns_server_.Stop();

    // 注销事件处理器。 / Unregister the event handlers.
    if (instance_any_id_) {
        esp_event_handler_instance_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID, instance_any_id_);
        instance_any_id_ = nullptr;
    }
    if (instance_got_ip_) {
        esp_event_handler_instance_unregister(IP_EVENT, IP_EVENT_STA_GOT_IP, instance_got_ip_);
        instance_got_ip_ = nullptr;
    }

    // 停止 Wi-Fi 并重置模式。 / Stop Wi-Fi and reset the mode.
    esp_wifi_stop();
    esp_wifi_deinit();
    esp_wifi_set_mode(WIFI_MODE_NULL);

    // 释放网络接口资源。 / Release the network-interface resources.
    if (ap_netif_) {
        esp_netif_destroy(ap_netif_);
        ap_netif_ = nullptr;
    }

    ESP_LOGI(TAG, "Wifi configuration AP stopped");
}
