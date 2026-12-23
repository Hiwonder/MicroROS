#include "wifi_station.h"
#include <cstring>
#include <algorithm>

#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <esp_log.h>
#include <esp_wifi.h>
#include <esp_wifi_default.h>
#include <nvs.h>
#include "nvs_flash.h"
#include <esp_netif.h>
#include <esp_system.h>
#include "ssid_manager.h"

#define TAG "WifiStation"
#define WIFI_EVENT_CONNECTED BIT0
#define MAX_RECONNECT_COUNT 5

WifiStation& WifiStation::GetInstance() {
    static WifiStation instance;
    return instance;
}

WifiStation::WifiStation() {
    // 创建事件组。 / Create the event group.
    event_group_ = xEventGroupCreate();

    // 读取配置。 / Load the configuration.
    nvs_handle_t nvs;
    esp_err_t err = nvs_open("wifi", NVS_READONLY, &nvs);
    if (err != ESP_OK) {
        // NVS 打开失败时使用默认值并立即返回，避免对无效句柄调用 nvs_get_*。 / On failure use the defaults and return at once so nvs_get_* is never called on an invalid handle.
        ESP_LOGW(TAG, "Failed to open NVS: %d, using default settings", err);
        max_tx_power_ = 0;
        return;
    }
    err = nvs_get_i8(nvs, "max_tx_power", &max_tx_power_);
    if (err != ESP_OK) {
        max_tx_power_ = 0;
    }
    nvs_close(nvs);
}

WifiStation::~WifiStation() {
    vEventGroupDelete(event_group_);
}

void WifiStation::AddAuth(const std::string &&ssid, const std::string &&password) {
    auto& ssid_manager = SsidManager::GetInstance();
    ssid_manager.AddSsid(ssid, password);
}

void WifiStation::Stop() {
    if (timer_handle_ != nullptr) {
        esp_timer_stop(timer_handle_);
        esp_timer_delete(timer_handle_);
        timer_handle_ = nullptr;
    }

    esp_wifi_scan_stop();
    
    // 注销事件处理程序。 / Unregister the event handlers.
    if (instance_any_id_ != nullptr) {
        ESP_ERROR_CHECK(esp_event_handler_instance_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID, instance_any_id_));
        instance_any_id_ = nullptr;
    }
    if (instance_got_ip_ != nullptr) {
        ESP_ERROR_CHECK(esp_event_handler_instance_unregister(IP_EVENT, IP_EVENT_STA_GOT_IP, instance_got_ip_));
        instance_got_ip_ = nullptr;
    }

    // 重置 Wi-Fi 协议栈。 / Reset the Wi-Fi stack.
    ESP_ERROR_CHECK(esp_wifi_stop());
    if (station_netif_ != nullptr) {
        esp_netif_destroy_default_wifi(station_netif_);
        station_netif_ = nullptr;
    }
    ESP_ERROR_CHECK(esp_wifi_deinit());
}

void WifiStation::OnScanBegin(std::function<void()> on_scan_begin) {
    on_scan_begin_ = on_scan_begin;
}

void WifiStation::OnConnect(std::function<void(const std::string& ssid)> on_connect) {
    on_connect_ = on_connect;
}

void WifiStation::OnConnected(std::function<void(const std::string& ssid)> on_connected) {
    on_connected_ = on_connected;
}

void WifiStation::Start() {
    // 初始化 TCP/IP 协议栈。 / Initialize the TCP/IP stack.
    ESP_ERROR_CHECK(esp_netif_init());

    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT,
                                                        ESP_EVENT_ANY_ID,
                                                        &WifiStation::WifiEventHandler,
                                                        this,
                                                        &instance_any_id_));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT,
                                                        IP_EVENT_STA_GOT_IP,
                                                        &WifiStation::IpEventHandler,
                                                        this,
                                                        &instance_got_ip_));

    // 创建默认 STA 网络接口。 / Create the default STA network interface.
    station_netif_ = esp_netif_create_default_wifi_sta();

    // 以 Station 模式初始化 Wi-Fi 协议栈。 / Initialize the Wi-Fi stack in Station mode.
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    cfg.nvs_enable = false;
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());

    // 关闭 Wi-Fi Modem-Sleep。省电模式下 STA 只在 DTIM 时刻醒来，AP 会把下行帧
    // 缓存到那时才发，给 micro-ROS 带来最多一个 DTIM 周期（典型 100-300 ms）的延迟抖动；
    // 配网 AP 那条路径本来就已使用 WIFI_PS_NONE，这里让 STA 保持一致。
    // / Disable modem-sleep: in power-save mode the AP buffers downlink frames until the
    // next DTIM, adding up to one DTIM period (typically 100-300 ms) of latency jitter.
    // The provisioning AP path already uses WIFI_PS_NONE; keep STA consistent with it.
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    if (max_tx_power_ != 0) {
        ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(max_tx_power_));
    }

    // 配置 Wi-Fi 周期扫描定时器。 / Configure the periodic Wi-Fi scan timer.
    esp_timer_create_args_t timer_args = {
        .callback = [](void* arg) {
            esp_wifi_scan_start(nullptr, false);
        },
        .arg = this,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "WiFiScanTimer",
        .skip_unhandled_events = true
    };
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &timer_handle_));
}

bool WifiStation::WaitForConnected(int timeout_ms) {
    auto bits = xEventGroupWaitBits(event_group_, WIFI_EVENT_CONNECTED, pdFALSE, pdFALSE, timeout_ms / portTICK_PERIOD_MS);
    return (bits & WIFI_EVENT_CONNECTED) != 0;
}

void WifiStation::HandleScanResult() {
    uint16_t ap_num = 0;
    esp_wifi_scan_get_ap_num(&ap_num);
    wifi_ap_record_t *ap_records = (wifi_ap_record_t *)malloc(ap_num * sizeof(wifi_ap_record_t));
    if (ap_records == nullptr) {
        // 内存不足时放弃本次扫描结果，10 秒后重试，避免把空指针交给后续排序遍历。 / On allocation failure drop this scan result and retry in 10 seconds instead of handing a null pointer to the sort loop.
        ESP_LOGE(TAG, "Failed to allocate memory for %u AP records", ap_num);
        if (timer_handle_) {
            esp_timer_start_once(timer_handle_, 10 * 1000 * 1000);
        }
        return;
    }
    esp_wifi_scan_get_ap_records(&ap_num, ap_records);
    // 按 RSSI 从高到低排序。 / Sort by RSSI in descending order.
    std::sort(ap_records, ap_records + ap_num, [](const wifi_ap_record_t& a, const wifi_ap_record_t& b) {
        return a.rssi > b.rssi;
    });

    auto& ssid_manager = SsidManager::GetInstance();
    auto ssid_list = ssid_manager.GetSsidList();
    for (int i = 0; i < ap_num; i++) {
        auto ap_record = ap_records[i];
        auto it = std::find_if(ssid_list.begin(), ssid_list.end(), [ap_record](const SsidItem& item) {
            return strcmp((char *)ap_record.ssid, item.ssid.c_str()) == 0;
        });
        if (it != ssid_list.end()) {
            ESP_LOGI(TAG, "Found AP: %s, BSSID: %02x:%02x:%02x:%02x:%02x:%02x, RSSI: %d, Channel: %d, Authmode: %d",
                (char *)ap_record.ssid, 
                ap_record.bssid[0], ap_record.bssid[1], ap_record.bssid[2],
                ap_record.bssid[3], ap_record.bssid[4], ap_record.bssid[5],
                ap_record.rssi, ap_record.primary, ap_record.authmode);
            WifiApRecord record = {
                .ssid = it->ssid,
                .password = it->password,
                .channel = ap_record.primary,
                .authmode = ap_record.authmode
            };
            memcpy(record.bssid, ap_record.bssid, 6);
            connect_queue_.push_back(record);
        }
    }
    free(ap_records);

    if (connect_queue_.empty()) {
        // 扫描完成后等待 10 秒再扫描。 / After a scan completes, wait 10 seconds before scanning again.
        esp_timer_start_once(timer_handle_, 10 * 1000 * 1000);
        return;
    }

    StartConnect();
}

void WifiStation::StartConnect() {
    auto ap_record = connect_queue_.front();
    connect_queue_.erase(connect_queue_.begin());
    ssid_ = ap_record.ssid;
    password_ = ap_record.password;

    if (on_connect_) {
        on_connect_(ssid_);
    }

    wifi_config_t wifi_config;
    bzero(&wifi_config, sizeof(wifi_config));
    // 限长拷贝：NVS 中的 SSID/密码可能超长，strcpy 会越界写。 / Bounded copies: SSIDs and passwords read from NVS can be too long, and strcpy would write out of bounds.
    size_t ssid_len = std::min(ap_record.ssid.size(), sizeof(wifi_config.sta.ssid));
    size_t password_len = std::min(ap_record.password.size(), sizeof(wifi_config.sta.password));
    if (ssid_len < ap_record.ssid.size() || password_len < ap_record.password.size()) {
        ESP_LOGW(TAG, "Credentials too long, truncated to fit wifi_config_t");
    }
    memcpy(wifi_config.sta.ssid, ap_record.ssid.c_str(), ssid_len);
    memcpy(wifi_config.sta.password, ap_record.password.c_str(), password_len);
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));

    reconnect_count_ = 0;
    ESP_ERROR_CHECK(esp_wifi_connect());
}

int8_t WifiStation::GetRssi() {
    // 仅在 STA 已连接时读取。AP 直连模式下 STA 不会连接，直接调用会返回
    // ESP_ERR_WIFI_NOT_CONNECT，配合 ESP_ERROR_CHECK 会把整机 abort。
    // / Only read when the STA link is up: in AP-only mode this call fails and would abort the device.
    if (!IsConnected()) {
        return 0;
    }
    wifi_ap_record_t ap_info;
    if (esp_wifi_sta_get_ap_info(&ap_info) != ESP_OK) {
        return 0;
    }
    return ap_info.rssi;
}

uint8_t WifiStation::GetChannel() {
    // 与 GetRssi 同理：STA 未连接时必须返回默认值而不是 abort。
    // / Same as GetRssi: return a default instead of aborting when the STA link is down.
    if (!IsConnected()) {
        return 0;
    }
    wifi_ap_record_t ap_info;
    if (esp_wifi_sta_get_ap_info(&ap_info) != ESP_OK) {
        return 0;
    }
    return ap_info.primary;
}

bool WifiStation::IsConnected() {
    return xEventGroupGetBits(event_group_) & WIFI_EVENT_CONNECTED;
}

// 静态事件处理函数。 / Static event handler functions.
void WifiStation::WifiEventHandler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data) {
    auto* this_ = static_cast<WifiStation*>(arg);
    if (event_id == WIFI_EVENT_STA_START) {
        esp_wifi_scan_start(nullptr, false);
        if (this_->on_scan_begin_) {
            this_->on_scan_begin_();
        }
    } else if (event_id == WIFI_EVENT_SCAN_DONE) {
        this_->HandleScanResult();
    } else if (event_id == WIFI_EVENT_STA_DISCONNECTED) {
        auto* event = static_cast<wifi_event_sta_disconnected_t*>(event_data);
        ESP_LOGW(TAG, "Disconnected from %s, reason=%d, retry=%d/%d",
                 this_->ssid_.c_str(), event->reason,
                 this_->reconnect_count_, MAX_RECONNECT_COUNT);
        xEventGroupClearBits(this_->event_group_, WIFI_EVENT_CONNECTED);
        if (this_->reconnect_count_ < MAX_RECONNECT_COUNT) {
            esp_wifi_connect();
            this_->reconnect_count_++;
            ESP_LOGI(TAG, "Reconnecting %s (attempt %d / %d)", this_->ssid_.c_str(), this_->reconnect_count_, MAX_RECONNECT_COUNT);
            return;
        }

        if (!this_->connect_queue_.empty()) {
            this_->StartConnect();
            return;
        }
        
        // 扫描完成后等待 10 秒再扫描。 / After a scan completes, wait 10 seconds before scanning again.
        esp_timer_start_once(this_->timer_handle_, 10 * 1000 * 1000);
    } else if (event_id == WIFI_EVENT_STA_CONNECTED) {
    }
}

void WifiStation::IpEventHandler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data) {
    auto* this_ = static_cast<WifiStation*>(arg);
    auto* event = static_cast<ip_event_got_ip_t*>(event_data);

    char ip_address[16];
    esp_ip4addr_ntoa(&event->ip_info.ip, ip_address, sizeof(ip_address));
    this_->ip_address_ = ip_address;
    ESP_LOGI(TAG, "Got IP: %s", this_->ip_address_.c_str());
    
    xEventGroupSetBits(this_->event_group_, WIFI_EVENT_CONNECTED);
    if (this_->on_connected_) {
        this_->on_connected_(this_->ssid_);
    }
    this_->connect_queue_.clear();
    this_->reconnect_count_ = 0;
}
