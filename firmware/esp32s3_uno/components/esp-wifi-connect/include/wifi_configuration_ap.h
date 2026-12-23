/**
 * @file wifi_configuration_ap.h
 * @brief Declare the Wi-Fi provisioning access point and validation workflow.
 *
 * 声明 Wi-Fi 配网热点及凭据验证流程。
 */

#ifndef _WIFI_CONFIGURATION_AP_H_
#define _WIFI_CONFIGURATION_AP_H_

#include <string>
#include <stdint.h>
#include <vector>
#include <mutex>
#include <atomic>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_http_server.h>
#include <esp_event.h>
#include <esp_netif.h>
#include <esp_wifi_types_generic.h>

/**
 * Own the SoftAP provisioning portal, explicit Wi-Fi scans, and credential validation.
 * 管理 SoftAP 配网页面、显式 Wi-Fi 扫描和凭据验证。
 */
class WifiConfigurationAp {
public:
    static WifiConfigurationAp& GetInstance();
    void SetSsidPrefix(const std::string &&ssid_prefix);
    void SetLanguage(const std::string &&language);
    void Start();
    /**
     * Validate credentials against the target access point without persisting them first.
     * 验证目标热点凭据，验证成功前不持久化。
     *
     * @param ssid Target Wi-Fi name (目标 Wi-Fi 名称)
     * @param password Target Wi-Fi password (目标 Wi-Fi 密码)
     * @return true after association succeeds (关联成功后返回 true)
     */
    bool ConnectToWifi(const std::string &ssid, const std::string &password);
    void Save(const std::string &ssid, const std::string &password);
    std::vector<wifi_ap_record_t> GetAccessPoints();
    std::string GetSsid();
    std::string GetWebServerUrl();
    std::string GetDiscoverySn();
    void StartDiscoveryServer();
    void StartEchoServer();

    // 配网动作生效后上报网络信息的回调签名。
    // / Signature of the sink notified after a provisioning action applied a network.
    using NetworkForwardCallback = void (*)(const std::string &ssid,
                                           const std::string &password,
                                           const std::string &agent_ip);

    /**
     * Register the sink that forwards an applied network to the vision module.
     * 注册把刚生效网络转发给视觉模块的出口。
     *
     * Each configuration action calls it once on success: the provisioning portal, the
     * port-9026 service and the serial command.
     * 每个配置动作成功后各调用一次：配网页面、9026 端口服务与串口指令。
     *
     * @param callback Function to call, or nullptr to stop forwarding
     *                 (要调用的函数，传 nullptr 表示停止转发)
     */
    void SetNetworkForwardCallback(NetworkForwardCallback callback);

    // 禁用复制构造和复制赋值。 / Delete the copy constructor and copy-assignment operator.
    WifiConfigurationAp(const WifiConfigurationAp&) = delete;
    WifiConfigurationAp& operator=(const WifiConfigurationAp&) = delete;

private:
    enum class StaConnectionState : uint8_t {
        Idle,
        Connecting,
        Connected,
        Failed,
    };

    // 私有构造函数。 / Private constructor.
    WifiConfigurationAp();
    ~WifiConfigurationAp();

    std::mutex mutex_;
    httpd_handle_t server_ = NULL;
    EventGroupHandle_t event_group_;
    std::string ssid_prefix_;
    std::string language_;
    esp_event_handler_instance_t instance_any_id_;
    esp_event_handler_instance_t instance_got_ip_;
    std::atomic<bool> is_connecting_{false};
    std::atomic<bool> scan_in_progress_{false};
    std::atomic<uint32_t> scan_generation_{0};
    std::atomic<StaConnectionState> sta_connection_state_{StaConnectionState::Idle};
    std::atomic<uint32_t> sta_attempt_id_{0};
    std::atomic<int> last_disconnect_reason_{0};
    esp_netif_t* ap_netif_ = nullptr;
    esp_netif_t* sta_netif_ = nullptr;
    // 9026 端口服务的运行标志、监听套接字与任务句柄。
    // / Running flag, listening socket and task handle of the port-9026 service.
    std::atomic<bool> config_server_running_{false};
    int config_server_socket_ = -1;
    TaskHandle_t config_server_task_ = nullptr;
    // 9027 端口发现服务的运行标志、套接字与任务句柄。
    // / Running flag, socket and task handle of the port-9027 discovery service.
    std::atomic<bool> discovery_running_{false};
    int discovery_socket_ = -1;
    TaskHandle_t discovery_task_ = nullptr;
    // 9090 端口 rosbridge 转发服务的运行标志、监听套接字与任务句柄。
    // / Running flag, listening socket and task handle of the port-9090 rosbridge forwarder.
    std::atomic<bool> echo_server_running_{false};
    int echo_server_socket_ = -1;
    TaskHandle_t echo_server_task_ = nullptr;
    std::vector<wifi_ap_record_t> ap_records_;

    // 高级配置项。 / Advanced configuration fields.
    std::string ota_url_;
    int8_t max_tx_power_ = 0;
    bool max_tx_power_set_ = false;
    int32_t ros_domain_id_ = 0;
    bool ros_domain_id_set_ = false;
    std::string agent_ip_;
    std::string ap_agent_ip_;
    uint16_t agent_port_ = 8888;
    std::string wifi_mode_ = "ap";
    // 配网热点的名称、密码与网关地址；名称为空时按 MAC 生成，密码为空时热点开放。
    // / Hotspot name, password and gateway address; an empty name is derived from the MAC,
    // and an empty password leaves the hotspot open.
    std::string ap_ssid_;
    std::string ap_password_ = "hiwonder";
    std::string ap_ip_ = "192.168.149.1";

    void LoadSettings();
    void StartAccessPoint();
    void StartWebServer();
    static void DiscoveryTaskEntry(void *argument);

    // 转发出口，以及使用该出口的通知函数。
    // / The forwarding sink and the notifier that uses it.
    NetworkForwardCallback network_forward_callback_ = nullptr;

    /**
     * Hand one applied network snapshot to the registered sink.
     * 把一份刚生效的网络信息交给已注册的出口。
     *
     * @param ssid SSID to forward (要转发的 SSID)
     * @param password Password of that network (该网络的密码)
     * @param agent_ip Agent address the module must reach, empty when unchanged
     *                 (模块需要连上的 agent 地址，未改动时为空)
     */
    void NotifyNetworkForward(const std::string &ssid, const std::string &password,
                              const std::string &agent_ip);

    // 9026 端口明文配置服务：启动、停止，以及服务单个客户端。
    // / Port-9026 plaintext configuration service: start, stop and serve one client.
    void StartConfigServer();
    void HandleConfigClient(int client_fd);
    static void ConfigServerTaskEntry(void *argument);

    // 9090：把手机 TCP 原样转到电脑 Agent IP:9090。
    // / Port 9090: forward the phone TCP stream to PC Agent IP:9090.
    void HandleEchoClient(int client_fd);
    static void EchoServerTaskEntry(void *argument);

    /**
     * Close the temporary STA link after validation without moving the SoftAP channel.
     * 验证后关闭临时 STA 链路，但不改动 SoftAP 信道。
     */
    void ReleaseTemporaryStaLink();
    bool PersistSettings(const std::string& mode, int32_t ros_domain_id,
                         bool ros_domain_id_set, const std::string& agent_ip,
                         bool agent_ip_set, const std::string& ap_agent_ip,
                         bool ap_agent_ip_set, uint16_t agent_port = 0,
                         bool agent_port_set = false);

    // 事件处理函数。 / Event handlers.
    static void WifiEventHandler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data);
    static void IpEventHandler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data);
};

#endif // _WIFI_CONFIGURATION_AP_H_；结束 Wi-Fi 配网 AP 头文件保护。 / End the Wi-Fi configuration AP header guard.
