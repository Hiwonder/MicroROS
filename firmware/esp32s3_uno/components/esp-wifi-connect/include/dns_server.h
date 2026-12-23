#ifndef _DNS_SERVER_H_
#define _DNS_SERVER_H_

#include <string>
#include <esp_netif_ip_addr.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

class DnsServer {
public:
    DnsServer();
    ~DnsServer();

    void Start(esp_ip4_addr_t gateway);
    void Stop();

private:
    int port_ = 53;
    int fd_ = -1;
    esp_ip4_addr_t gateway_;
    TaskHandle_t task_handle_ = NULL;  // DNS 任务句柄，供 Stop() 判断任务是否退出。 / DNS task handle so Stop() can tell whether the task has exited.
    volatile bool running_ = false;    // 运行标志：Stop() 置 false 使任务跳出循环。 / Run flag: Stop() clears it so the task leaves its loop.
    void Run();
};

#endif // _DNS_SERVER_H_；结束 DNS 服务器头文件保护。 / End the DNS server header guard.
