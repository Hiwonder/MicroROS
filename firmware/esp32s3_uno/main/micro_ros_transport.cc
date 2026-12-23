#include "micro_ros_transport.h"

#include <errno.h>
#include <fcntl.h>
#include <string.h>

#include <sys/select.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>

#include "driver/usb_serial_jtag.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "rmw_microros/rmw_microros.h"
#include "rmw_microros/custom_transport.h"
#include "uxr/client/transport.h"

namespace {

static const char *TAG = "micro_ros_transport";

struct TransportState {
    MicroRosTransportMode mode = MicroRosTransportMode::WIFI;
    int socket_fd = -1;
    sockaddr_in agent_addr{};
    bool usb_installed = false;
    bool usb_owned = false;
};

static TransportState g_state;

static bool transport_open(uxrCustomTransport *)
{
    if (g_state.mode == MicroRosTransportMode::USB_CDC) {
        if (g_state.usb_installed) {
            return true;
        }
        usb_serial_jtag_driver_config_t config = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
        esp_err_t err = usb_serial_jtag_driver_install(&config);
        if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
            ESP_LOGE(TAG, "USB Serial/JTAG install failed: %s", esp_err_to_name(err));
            return false;
        }
        g_state.usb_owned = (err == ESP_OK);
        g_state.usb_installed = true;
        ESP_LOGI(TAG, "micro-ROS transport opened on native USB CDC (GPIO19=D-, GPIO20=D+)");
        return true;
    }

    if (g_state.socket_fd >= 0) {
        return true;
    }
    g_state.socket_fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (g_state.socket_fd < 0) {
        ESP_LOGE(TAG, "UDP socket create failed: errno=%d", errno);
        return false;
    }
    ESP_LOGI(TAG, "micro-ROS transport opened on Wi-Fi UDP %s:%u",
             inet_ntoa(g_state.agent_addr.sin_addr), ntohs(g_state.agent_addr.sin_port));
    return true;
}

static bool transport_close(uxrCustomTransport *)
{
    if (g_state.socket_fd >= 0) {
        close(g_state.socket_fd);
        g_state.socket_fd = -1;
    }
    if (g_state.usb_installed && g_state.usb_owned) {
        usb_serial_jtag_driver_uninstall();
    }
    g_state.usb_installed = false;
    g_state.usb_owned = false;
    return true;
}

static size_t transport_write(uxrCustomTransport *, const uint8_t *buffer,
                              size_t length, uint8_t *)
{
    if (g_state.mode == MicroRosTransportMode::USB_CDC) {
        int written = usb_serial_jtag_write_bytes(buffer, length, pdMS_TO_TICKS(100));
        return written > 0 ? static_cast<size_t>(written) : 0;
    }
    if (g_state.socket_fd < 0) {
        return 0;
    }
    int written = sendto(g_state.socket_fd, buffer, length, 0,
                         reinterpret_cast<const sockaddr *>(&g_state.agent_addr),
                         sizeof(g_state.agent_addr));
    return written > 0 ? static_cast<size_t>(written) : 0;
}

static size_t transport_read(uxrCustomTransport *, uint8_t *buffer, size_t length,
                             int timeout, uint8_t *)
{
    if (g_state.mode == MicroRosTransportMode::USB_CDC) {
        int read_count = usb_serial_jtag_read_bytes(buffer, length,
                                                     pdMS_TO_TICKS(timeout < 0 ? 0 : timeout));
        return read_count > 0 ? static_cast<size_t>(read_count) : 0;
    }
    if (g_state.socket_fd < 0) {
        return 0;
    }
    fd_set read_set;
    FD_ZERO(&read_set);
    FD_SET(g_state.socket_fd, &read_set);
    timeval wait_time{};
    const int safe_timeout = timeout < 0 ? 0 : timeout;
    wait_time.tv_sec = safe_timeout / 1000;
    wait_time.tv_usec = (safe_timeout % 1000) * 1000;
    int ready = select(g_state.socket_fd + 1, &read_set, nullptr, nullptr, &wait_time);
    if (ready <= 0) {
        return 0;
    }
    sockaddr_in source_addr{};
    socklen_t address_length = sizeof(source_addr);
    int read_count = recvfrom(g_state.socket_fd, buffer, length, 0,
                              reinterpret_cast<sockaddr *>(&source_addr),
                              &address_length);
    return read_count > 0 ? static_cast<size_t>(read_count) : 0;
}

}  // namespace

const char *micro_ros_transport_mode_name(MicroRosTransportMode mode)
{
    return mode == MicroRosTransportMode::USB_CDC ? "USB_CDC" : "WIFI";
}

bool configure_micro_ros_transport(MicroRosTransportMode mode,
                                        const char *agent_ip,
                                        uint16_t agent_port)
{
    transport_close(nullptr);
    g_state.mode = mode;
    memset(&g_state.agent_addr, 0, sizeof(g_state.agent_addr));
    g_state.agent_addr.sin_family = AF_INET;
    g_state.agent_addr.sin_port = htons(agent_port);
    if (mode == MicroRosTransportMode::WIFI &&
        inet_aton(agent_ip, &g_state.agent_addr.sin_addr) == 0) {
        ESP_LOGE(TAG, "Invalid Agent IPv4 address: %s", agent_ip);
        return false;
    }

    // UDP uses one XRCE message per datagram; USB CDC is a byte stream and
    // requires XRCE serial framing.
    const bool framing = mode == MicroRosTransportMode::USB_CDC;
    return rmw_uros_set_custom_transport(
               framing, &g_state, transport_open, transport_close,
               transport_write, transport_read) == RMW_RET_OK;
}
