#include "dns_server.h"
#include <errno.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_log.h>
#include <lwip/sockets.h>
#include <lwip/netdb.h>

#define TAG "DnsServer"

DnsServer::DnsServer() {
}

DnsServer::~DnsServer() {
}

void DnsServer::Start(esp_ip4_addr_t gateway) {
    ESP_LOGI(TAG, "Starting DNS server");
    gateway_ = gateway;

    // 已在运行时不再重复创建 socket，避免第二次 bind 失败与 fd 覆盖泄漏。 / If already running, do not create a second socket; that would fail to bind and leak the old fd.
    if (running_) {
        ESP_LOGW(TAG, "DNS server already running, gateway updated only");
        return;
    }

    fd_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (fd_ < 0) {
        ESP_LOGE(TAG, "Failed to create socket");
        return;
    }

    // 设置接收超时，让任务周期性检查退出标志而不是永久阻塞在 recvfrom。 / Set a receive timeout so the task periodically checks the exit flag instead of blocking forever in recvfrom.
    struct timeval tv;
    tv.tv_sec = 1;
    tv.tv_usec = 0;
    setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    struct sockaddr_in server_addr;
    memset(&server_addr, 0, sizeof(server_addr));
    server_addr.sin_family = AF_INET;
    server_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    server_addr.sin_port = htons(port_);

    if (bind(fd_, (struct sockaddr *)&server_addr, sizeof(server_addr)) < 0) {
        ESP_LOGE(TAG, "failed to bind port %d", port_);
        close(fd_);
        fd_ = -1;
        return;
    }

    running_ = true;
    BaseType_t ret = xTaskCreate([](void* arg) {
        DnsServer* dns_server = static_cast<DnsServer*>(arg);
        dns_server->Run();
    }, "DnsServerTask", 4096, this, 5, &task_handle_);
    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create DNS task");
        running_ = false;
        task_handle_ = NULL;
        close(fd_);
        fd_ = -1;
    }
}

void DnsServer::Stop() {
    ESP_LOGI(TAG, "Stopping DNS server");

    // 通知任务退出循环。 / Ask the task to leave its loop.
    running_ = false;

    // 关闭 socket：既释放 53 端口，也让阻塞中的 recvfrom 立即返回。 / Close the socket: this frees port 53 and makes a blocking recvfrom return at once.
    if (fd_ >= 0) {
        shutdown(fd_, 0);
        close(fd_);
        fd_ = -1;
    }

    // 等待任务自行退出（最多约 300ms），避免旧任务与新任务争抢 socket。 / Wait up to ~300ms for the task to exit so an old task cannot race a new one for the socket.
    for (int i = 0; i < 30 && task_handle_ != NULL; i++) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (task_handle_ != NULL) {
        ESP_LOGW(TAG, "DNS task did not exit in time");
        task_handle_ = NULL;
    }
}

void DnsServer::Run() {
    // 缓冲区比 512 多 16 字节，容纳应答区段，杜绝 memcpy 越界写。 / The buffer is 16 bytes larger than 512 to hold the answer section, preventing an out-of-bounds memcpy.
    char buffer[528];
    const int min_query_len = 12;  // DNS 头部固定长度。 / Fixed DNS header length.
    // 应答区段固定内容：类型 A、类别 IN、TTL 28 秒、数据长度 4。 / Fixed answer-section bytes: type A, class IN, TTL 28s, data length 4.
    static const char answer_section[] = "\x00\x01\x00\x01\x00\x00\x00\x1c\x00\x04";

    while (running_) {
        struct sockaddr_in client_addr;
        socklen_t client_addr_len = sizeof(client_addr);
        int len = recvfrom(fd_, buffer, sizeof(buffer), 0, (struct sockaddr *)&client_addr, &client_addr_len);
        if (len < 0) {
            if (!running_) {
                break;  // Stop() 已关闭 socket 并要求退出。 / Stop() closed the socket and asked for exit.
            }
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                continue;  // 接收超时属于正常现象，继续检查退出标志。 / A receive timeout is normal; keep checking the exit flag.
            }
            if (errno == EBADF || errno == ENOTSOCK) {
                break;  // socket 已被关闭。 / The socket has been closed.
            }
            ESP_LOGE(TAG, "recvfrom failed, errno=%d", errno);
            continue;
        }

        // 丢弃过短报文或无法追加应答区段的报文，避免读未初始化内存与越界写。 / Drop undersized datagrams and ones that cannot hold the appended answer section, avoiding reads of uninitialized memory and out-of-bounds writes.
        if (len < min_query_len || len + 16 > (int)sizeof(buffer)) {
            ESP_LOGW(TAG, "Ignoring malformed DNS query, len=%d", len);
            continue;
        }

        // 简单 DNS 响应：将所有查询指向 192.168.149.1。 / Simple DNS response: point all queries to 192.168.149.1.
        buffer[2] |= 0x80;  // 设置响应标志。 / Set the response flag.
        buffer[3] |= 0x80;  // 设置“可递归”标志。 / Set the Recursion Available flag.
        buffer[7] = 1;      // 将应答数量设置为 1。 / Set the answer count to 1.

        // 添加应答区段。 / Add the answer section.
        memcpy(&buffer[len], "\xc0\x0c", 2);  // 域名压缩指针。 / Compressed name pointer.
        len += 2;
        memcpy(&buffer[len], answer_section, 10);  // 类型、类别、TTL 和数据长度。 / Type, class, TTL, and data length.
        len += 10;
        memcpy(&buffer[len], &gateway_.addr, 4);  // 配网页面地址 192.168.149.1。 / Provisioning page address 192.168.149.1.
        len += 4;
        ESP_LOGI(TAG, "Sending DNS response to %s", inet_ntoa(gateway_.addr));

        sendto(fd_, buffer, len, 0, (struct sockaddr *)&client_addr, client_addr_len);
    }

    // 任务退出前清空自己的句柄，便于 Stop() 判断退出完成。 / Clear our own handle before exiting so Stop() can tell the exit is complete.
    if (task_handle_ == xTaskGetCurrentTaskHandle()) {
        task_handle_ = NULL;
    }
    vTaskDelete(NULL);
}
