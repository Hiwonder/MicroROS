/* WiFi station Example

   This example code is in the Public Domain (or CC0 licensed, at your option.)

   Unless required by applicable law or agreed to in writing, this
   software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
   CONDITIONS OF ANY KIND, either express or implied.
*/
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_log.h"
#include "nvs_flash.h"

#include "lwip/apps/netbiosns.h"
#include "esp_netif.h"     /* esp_ip4_addr_t，供 dns_server.h 使用 */

#include "dns_server.h"
#include "mdns.h"

#include "nvs_UserInfo_manager.h"
#include "camera.h"
#include "http_server.h"
#include "wifi_manager.h"
#include "button.h"
#include "i2c_slave.h"
#include "micro_ros_camera_bridge.h"
#include "global.h"


#define MDNS_HOST_NAME             CONFIG_EXAMPLE_MDNS_HOST_NAME /*mDNS服务器设备名*/
#define MDNS_INSTANCE              "dashboard web server"        /*mDNS服务器实例名*/


static const char *TAG = "main";


/*mDNS服务器 初始化函数*/
static void initialise_mdns(void){
    ESP_ERROR_CHECK(mdns_init());
    mdns_hostname_set(MDNS_HOST_NAME);
    mdns_instance_name_set(MDNS_INSTANCE);

    mdns_txt_item_t serviceTxtData[] = {
        {"chip", CONFIG_IDF_TARGET},
        {"path", "/"}
    };

    ESP_ERROR_CHECK(mdns_service_add("ESP32-WebServer", "_http", "_tcp", 80, serviceTxtData,
                                     sizeof(serviceTxtData) / sizeof(serviceTxtData[0])));
}


void app_main(void){
    extern volatile bool Camera_TASK_alive_flag;

    // Initialize NVS 
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
      ESP_ERROR_CHECK(nvs_flash_erase());
      ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    button_init();

    IIC_Slave_Component_entry();

    int cam_init_result = camera_init();
    if(cam_init_result != 0)   goto clean0;

    nvs_UserInfo_manager_init();

    // 先初始化网络栈（esp_netif + lwIP + WiFi）：HTTP/DNS/mDNS/netbios 都要建 socket，必须在其之前就绪
    if (wifi_manager_init() != ESP_OK) {
        goto clean0;
    }

    // Start the server for the first time（初始化HTTP服务器）
    start_webserver();

    // Start the DNS server that will redirect all queries to the softAP IP（设置DNS服务器用于重定向）
    dns_server_config_t config = DNS_SERVER_CONFIG_SINGLE("*" /* all A queries */, "WIFI_AP_DEF" /* softAP netif ID */);
    start_dns_server(&config);

    //mDNS server init
    ESP_LOGI(TAG, "mDNS server init...");
    initialise_mdns();
    netbiosns_init();
    netbiosns_set_name(MDNS_HOST_NAME);
    ESP_LOGI(TAG, "mDNS server init ok");

    /*启动 micro-ROS 相机发布任务：任务内部自等联网与 agent，失败只告警*/
    if (micro_ros_camera_bridge_start() != ESP_OK) {
        ESP_LOGE(TAG, "micro-ROS camera bridge start failed");
    }

    while (1) {
        if(Camera_TASK_alive_flag == false){

            //重启摄像头任务
            ESP_LOGW(TAG, "Camera_TASK not alive, restart...");
            int cam_init_result = camera_reset();
            if(cam_init_result == -1)   goto clean0;

        }
        vTaskDelay(pdMS_TO_TICKS(1000)); 
    }

clean0:
    while(1){
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

}
