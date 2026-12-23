/* WiFi station Example

   This example code is in the Public Domain (or CC0 licensed, at your option.)

   Unless required by applicable law or agreed to in writing, this
   software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
   CONDITIONS OF ANY KIND, either express or implied.
*/
#include <string.h>
#include <stdbool.h>
#include <inttypes.h>
#include <assert.h>
#include "cJSON.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_check.h"
#include "esp_mac.h"
#include "esp_netif.h"

#include "lwip/inet.h"

#include "esp_http_server.h"

#include "nvs_UserInfo_manager.h"
#include "global.h"
#include "micro_ros_camera_bridge.h"

#define Debug_flag  0

#define EXAMPLE_ESP_AP_WIFI_SSID   CONFIG_ESPModule_WIFI_SSID          /*MCU在AP模式下的自身SSID*/
#define EXAMPLE_AP_ESP_WIFI_PASS   CONFIG_ESPModule_WIFI_PASSWORD      /*MCU在AP模式下的自身Password*/
#define EXAMPLE_ESP_MAXIMUM_RETRY  CONFIG_ESPModule_MAXIMUM_RETRY      /*wifi断连最大重试轮数*/
#define EXAMPLE_MAX_STA_CONN       CONFIG_ESP_MAX_STA_CONN       /*在AP模式下，最大可接受同时接入的设备数*/
#define DEFAULT_SCAN_LIST_SIZE     CONFIG_EXAMPLE_SCAN_LIST_SIZE /*ESP32每轮可扫描的最大AP数量*/

wifi_ap_record_t ap_info[CONFIG_EXAMPLE_SCAN_LIST_SIZE];   /*AP扫描信息列表指针*/
uint16_t ap_number = 0;                             /*当前扫描到的（未隐藏信息的）AP数量*/

char * STA_ssid_str = NULL;     /*MCU在STA模式下的指定连接的AP-SSID*/
char * STA_password_str = NULL; /*MCU在STA模式下的指定连接的AP-Password*/

char * PendingVerification_ssid_str = NULL;     /*等待验证有效性的AP-SSID*/
char * PendingVerification_password_str = NULL;  /*等待验证有效性的AP-Password*/
int PendingVerification_channel = -1;  /*待验证AP的目标信道，-1表示未知(手动填写)*/
volatile bool Verification_flag = false; /*在STA_IDLE状态下连接的AP为 指定AP or 待验证AP*/

/*保护 Verification_flag 与 PendingVerification_* 配网验证状态的互斥锁*/
static SemaphoreHandle_t s_verify_mutex = NULL;

/* FreeRTOS event group to signal when we are connected*/
EventGroupHandle_t s_wifi_event_group;

volatile uint8_t Network_state = STA_IDLE_BIT;   /*当前网络状态，用于供外部查询*/

static const char *TAG = "NetWork_Manager";

static int s_retry_num = 0;         /*WI-FI重连尝试累计次数*/
static volatile bool s_sta_connect_wanted = true;   /*STA_START 事件时是否需要主动发起连接*/
int Disconnect_reasoncode = 0;      /*STA连接失败报错码*/
volatile bool ros_domain_id_set = false;     /*ros_domain_id已修改标志位*/
bool nvs_APInfo_SaveFail = false;   /*用户上传AP配置保存失败标志位*/

esp_ip4_addr_t current_ip = {0};    /*当前模块网卡IP*/

/*向外部开放的网络操作相关回调函数 结构体对象*/
Network_ops ops = {0};  

#define bandTypeis2_4G(channelA) ((1 <= (channelA)) && ((channelA) <= 14))
#define bandTypeis5G(channelA)   ((36 <= (channelA)) && ((channelA) <= 177))
#define bandTypeisSame(channelA, channelB) \
    ((bandTypeis2_4G(channelA) && bandTypeis2_4G(channelB)) || \
     (bandTypeis5G(channelA) && bandTypeis5G(channelB)))


/*系统事件循环处理回调*/
static void event_handler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data){
    /*其他事件(调试用)*/
    if (event_base == WIFI_EVENT) {
        ESP_LOGI(TAG, "WIFI_EVENT:%" PRIi32 "", event_id);
    } 

    /*STA事件*/
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {     /*Station start*/
        /* Hosted 架构下每次 esp_wifi_start() 都会按当前模式补发 STA_START，
         * AP 模式下 STA 配置为空，此时 connect 必然返回 ESP_ERR_WIFI_SSID。
         * 只有确实要连 STA 时才发起连接。 */
        if (s_sta_connect_wanted) {
            esp_wifi_connect(); // STA 需要主动发起连接
        }

    /*1.调用了函数 esp_wifi_disconnect() 或 esp_wifi_stop()，且 Wi-Fi station 已成功连接至 AP。
      2.调用了函数 esp_wifi_connect()，但 Wi-Fi 驱动程序因为某些原因未能成功连接至 AP
      3.Wi-Fi 连接因为某些原因而中断*/
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {     /*Station disconnected from AP*/

        /*打印连接失败原因*/
        wifi_event_sta_disconnected_t *event = (wifi_event_sta_disconnected_t *)event_data;
        ESP_LOGW(TAG, "disconnect reason: %d", event->reason);
        Disconnect_reasoncode =  event->reason;
        xSemaphoreTake(s_verify_mutex, portMAX_DELAY);
        int maximum_retry = (Verification_flag) ? 1 : EXAMPLE_ESP_MAXIMUM_RETRY;
        xSemaphoreGive(s_verify_mutex);

        /*如果非主动原因中断连接 且 重连尝试次数没有达到界限，则尝试直接重连*/
        if ((event->reason != WIFI_REASON_AUTH_LEAVE && event->reason != WIFI_REASON_ASSOC_LEAVE) &&
            (s_retry_num < maximum_retry)) {
            ESP_LOGI(TAG, "connect to the AP fail");
            esp_wifi_connect();
            s_retry_num++;
            ESP_LOGI(TAG, "retry to connect to the AP");

        } else {
            if(event->reason == WIFI_REASON_AUTH_LEAVE || event->reason == WIFI_REASON_ASSOC_LEAVE){
                ESP_LOGI(TAG, "Connection terminated by user");
            }else{
                ESP_LOGI(TAG, "connect to the AP fail");
                xEventGroupSetBits(s_wifi_event_group, STA_FAIL_BIT);
            }
        }

    /*AP事件*/
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_AP_STACONNECTED) {     /*A station connected to Soft-AP*/
        wifi_event_ap_staconnected_t *event = (wifi_event_ap_staconnected_t *)event_data;
        ESP_LOGI(TAG, "station " MACSTR " join, AID=%d",
                 MAC2STR(event->mac), event->aid);

    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_AP_STADISCONNECTED) {     /*A station disconnected to Soft-AP*/
        wifi_event_ap_stadisconnected_t *event = (wifi_event_ap_stadisconnected_t *)event_data;
        ESP_LOGI(TAG, "station " MACSTR " leave, AID=%d, reason=%d",
                 MAC2STR(event->mac), event->aid, event->reason);

    /*IP事件*/
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        ESP_LOGI(TAG, "got ip:" IPSTR, IP2STR(&event->ip_info.ip));
        memcpy(&current_ip, &event->ip_info.ip, sizeof(current_ip));
        s_retry_num = 0;
        xEventGroupSetBits(s_wifi_event_group, STA_CONNECTED_BIT);

    } 
}

/*WIFI工作模式切换函数*/
/*note:
    -AP模式：mode=WIFI_MODE_AP, sta_cfg=NULL
    -STA模式：mode=WIFI_MODE_STA, ap_cfg=NULL
    -APSTA模式(仅扫描周边ap，不连接)：mode=WIFI_MODE_APSTA, sta_cfg=NULL
    -APSTA模式(需要连接ap)：mode=WIFI_MODE_APSTA
*/
static void wifi_switch_mode(wifi_mode_t mode, wifi_config_t *ap_cfg, wifi_config_t *sta_cfg,
                      bool restart_flag){

    

    if (restart_flag){

        /*断网前先把 micro-ROS 会话体面地收掉：此时链路仍然可用，DELETE 能送达 agent。
          否则会话会在网络被拔掉的瞬间销毁，旧会话残留在 agent 侧，之后带着同一个
          client key 重连会被永久拒绝（表现为"WiFi 已连接但 agent 永远连不上"）。
          链路正常时该调用通常几百毫秒就返回；只有会话已损坏时才会等到 8 秒上限，
          超时也照常重启 WiFi，不阻塞配网流程。*/
        micro_ros_camera_bridge_suspend();

        esp_wifi_stop();

        esp_wifi_set_mode(mode);              // 切 AP / STA / APSTA
    }

    if (mode == WIFI_MODE_AP || mode == WIFI_MODE_APSTA) {
        if(ap_cfg) {  esp_wifi_set_config(WIFI_IF_AP, ap_cfg); }
    }
    if ((mode == WIFI_MODE_STA || mode == WIFI_MODE_APSTA)) {
        if(sta_cfg){
            
            esp_wifi_set_config(WIFI_IF_STA, sta_cfg);
        }else{
            wifi_config_t sta_cfg_temp = {0};      // 空 STA 配置，仅用于扫描
            
            esp_wifi_set_config(WIFI_IF_STA, &sta_cfg_temp);
        }
    }

    //对于无需重启网络的情况，后续内容无需执行（在上一次启动网络时已执行），可直接在此退出
    if(!restart_flag) return;

    
    esp_wifi_start();
    

    // /*开启双频 2.4G+5G：C5 默认 5G-only，不设 AUTO 会扫不到 2.4G 热点(S3 haven't 5G)*/
    // esp_err_t band_ret = esp_wifi_set_band_mode(WIFI_BAND_MODE_AUTO);
    
    // if (band_ret != ESP_OK) {
    //     ESP_LOGW(TAG, "set_band_mode(AUTO) fail: 0x%x", band_ret);
    // }
    esp_wifi_set_ps(WIFI_PS_NONE);   // 关 modem 省电 操作

    /*网络已经重新起来，解除挂起，允许发布任务重新建立会话*/
    micro_ros_camera_bridge_resume();
    

    /*读取wifi发射功率并设置*/
    uint32_t tx_power = 0;
    
    if(nvs_load_TXpower(&tx_power) == ESP_OK){

        /*检测NVS是否已有存储 wifi发射功率，
          如没有则先向内写入默认发射频率*/
        if(tx_power == (uint32_t)-1){             //键值对的值为-1，之前未存储AP配置
            int8_t tp = 0;
            if(esp_wifi_get_max_tx_power((int8_t *)&tp) == ESP_OK){ //读取系统当前发射功率
                tx_power = (uint32_t)tp;
                nvs_save_TXpower(tx_power);
            }else{
                ESP_LOGE(TAG, "system max_tx_power read fail");
            }            
        } 

        /*设置 wifi发射功率*/
        if(8 <= tx_power && tx_power <= 84){
            if(esp_wifi_set_max_tx_power(tx_power) != ESP_OK){
                ESP_LOGE(TAG, "TXpower set fail on wifi_switch");
            }            
        }

    }else{
        ESP_LOGE(TAG, "TXpower read fail on wifi_switch");
    }

    
}

/*AP扫描函数(Initialize Wi-Fi as sta and set scan method) */
static void wifi_scan(void){

    uint16_t ap_count = 0;
    ap_number = DEFAULT_SCAN_LIST_SIZE;
    memset(ap_info, 0, sizeof(ap_info));

    esp_wifi_scan_start(NULL, true);    //开始扫描周边wifi
    ESP_LOGI(TAG, "Max AP number ap_info can hold = %u", ap_number);
    ESP_ERROR_CHECK(esp_wifi_scan_get_ap_num(&ap_count));   //获取周边wifi数
    ESP_ERROR_CHECK(esp_wifi_scan_get_ap_records(&ap_number, ap_info)); //获取周边WiFi配置信息
    ESP_LOGI(TAG, "Total APs scanned = %u, actual AP number ap_info holds = %u", ap_count, ap_number);

    #if(Debug_flag == 1)
        for (int i = 0; i < ap_number; i++) {
            ESP_LOGI(TAG, "SSID \t\t%s, RSSI \t\t%d, Channel \t\t%d, BSSID \t\t"MACSTR, 
                     ap_info[i].ssid, ap_info[i].rssi, ap_info[i].primary, MAC2STR(ap_info[i].bssid));
            //print_auth_mode(ap_info[i].authmode);
            if (ap_info[i].authmode != WIFI_AUTH_WEP) {
                //print_cipher_type(ap_info[i].pairwise_cipher, ap_info[i].group_cipher);
            }
        }
    #endif
}

/*DHCP强制门户URL 设置*/
#ifdef CONFIG_ESP_ENABLE_DHCP_CAPTIVEPORTAL

    static void dhcp_set_captiveportal_url(void) {
        // get the IP of the access point to redirect to
        esp_netif_ip_info_t ip_info;

        // get a handle to configure DHCP with
        esp_netif_t* netif = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");    
        esp_netif_get_ip_info(netif, &ip_info);

        char ip_addr[16];
        inet_ntoa_r(ip_info.ip.addr, ip_addr, 16);
        ESP_LOGI(TAG, "Set up softAP with IP: %s", ip_addr);

        // turn the IP into a URI
        char* captiveportal_uri = (char*) malloc(32 * sizeof(char));
        assert(captiveportal_uri && "Failed to allocate captiveportal_uri");
        strcpy(captiveportal_uri, "http://");
        strcat(captiveportal_uri, ip_addr);

        // set the DHCP option 114
        ESP_ERROR_CHECK_WITHOUT_ABORT(esp_netif_dhcps_stop(netif));
        /*其他设备连接至本机热点时，DHCP服务器下发配网包时会携带此处设置的“强制门户URL”，其他设备能够感知并自动访问本门户
        解决HTTPS场景 DNS劫持方案无效 的问题*/
        ESP_ERROR_CHECK_WITHOUT_ABORT(esp_netif_dhcps_option(netif, ESP_NETIF_OP_SET, ESP_NETIF_CAPTIVEPORTAL_URI, 
                                                            captiveportal_uri, strlen(captiveportal_uri)));
        ESP_ERROR_CHECK_WITHOUT_ABORT(esp_netif_dhcps_start(netif));
    }

#endif // CONFIG_ESP_ENABLE_DHCP_CAPTIVEPORTAL


/*---------------------------------------------HTTP-各URL标准请求方法 处理回调 begin--------------------------------------------------*/


// HTTP POST Handler for '/submit'（HTTP服务-'/submit'路径-POST请求 处理回调函数）
/*保存 Wi-Fi 配置并触发 STA 连接*/
esp_err_t HTML_submit_post_handler(httpd_req_t *req){
    extern ROS_ops ops1;    /*(向全局开放) MicroROS操作相关回调函数 结构体对象*/
    int total_len = req->content_len;   /*请求中的正文长度*/
    if(total_len> 1024){
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, 
                    "{\"success\": false, \"error\": \"content too long\"}");
        return ESP_OK;
    }

    int cur_len = 0;                    /*已读取的请求正文长度*/
    char *buf = malloc(total_len + 1);  /*存放请求正文的缓冲*/
    int received = 0;                   /*在一轮内读取的请求正文长度*/

    /*从请求中多次读取内容数据，返回值为本轮读取长度*/
    while (cur_len < total_len) {
        received = httpd_req_recv(req, buf + cur_len, total_len - cur_len);
        if (received <= 0) { /*本轮读取异常*/
            /* Respond with Error */
            httpd_resp_set_status(req, HTTPD_200);
            httpd_resp_sendstr(req, "{\"success\": false, \"error\": \"Failed to post control value\"}");
            free(buf);
            return ESP_OK;
        }
        cur_len += received;
    }
    buf[total_len] = '\0';

    /*JSON字符串解析*/
    cJSON *root = cJSON_Parse(buf);
    if(root == NULL){
        /* Respond with Error */
        httpd_resp_set_status(req, HTTPD_200);
        httpd_resp_sendstr(req, "{\"success\": false, \"error\": \"Failed to parse JSON\"}");
        free(buf);
        return ESP_OK;
    }else{
        free(buf);
    }
    /*根据“键”名称提取对应的“值”*/
    cJSON * mode = cJSON_GetObjectItem(root, "mode");   
    cJSON * ssid = cJSON_GetObjectItem(root, "ssid");
    cJSON * password = cJSON_GetObjectItem(root, "password");
    cJSON * Channel = cJSON_GetObjectItem(root, "Channel");
    cJSON * ros_domain_id = cJSON_GetObjectItem(root, "ros_domain_id");
    cJSON * agent_ip = cJSON_GetObjectItem(root, "agent_ip");

    /*数据校验*/
    if(! mode || ! cJSON_IsString(mode)){
        ESP_LOGE(TAG, "mode value not valid or not exist");
        httpd_resp_set_status(req, HTTPD_200);
        httpd_resp_sendstr(req, "{\"success\": false, \"error\": \"mode value not valid or not exist\"}");
        cJSON_Delete(root);
        return ESP_OK;
    }
    if(! ssid || ! cJSON_IsString(ssid)){
        ESP_LOGE(TAG, "ssid value not valid or not exist");
        httpd_resp_set_status(req, HTTPD_200);
        httpd_resp_sendstr(req, "{\"success\": false, \"error\": \"ssid value not valid or not exist\"}");
        cJSON_Delete(root);
        return ESP_OK;
    }
    if(! password || ! cJSON_IsString(password)){
        ESP_LOGE(TAG, "password value not valid or not exist");
        httpd_resp_set_status(req, HTTPD_200);
        httpd_resp_sendstr(req, "{\"success\": false, \"error\": \"password value not valid or not exist\"}");
        cJSON_Delete(root);
        return ESP_OK;
    }
    if(! agent_ip || ! cJSON_IsString(agent_ip)){
        ESP_LOGE(TAG, "agent_ip value not valid or not exist");
        httpd_resp_set_status(req, HTTPD_200);
        httpd_resp_sendstr(req, "{\"success\": false, \"error\": \"agent_ip value not valid or not exist\"}");
        cJSON_Delete(root);
        return ESP_OK;
    }
    if(! ros_domain_id || ! cJSON_IsNumber(ros_domain_id)){
        ESP_LOGE(TAG, "ros_domain_id not valid or not exist");
        httpd_resp_set_status(req, HTTPD_200);
        httpd_resp_sendstr(req, "{\"success\": false, \"error\": \"ros_domain_id value not valid or not exist\"}");
        cJSON_Delete(root);
        return ESP_OK;
    }
    /*Channel 允许缺省或非法：前端手动填写 SSID 时传 -1，统一按未知信道处理*/

    char * mode_value = mode->valuestring;
    char * ssid_value = ssid->valuestring;
    char * password_value = password->valuestring;
    int Channel_value = (Channel && cJSON_IsNumber(Channel)) ? Channel->valueint : -1;
    int ros_domain_id_value = ros_domain_id->valueint;
    char * agent_ip_value = agent_ip->valuestring;

    ESP_LOGI(TAG, "HTML_submit_post: mode = %s, ssid = %s, password = %s, ros_domain_id = %d, agent_ip = %s, Channel = %d",
             mode_value, ssid_value, password_value, ros_domain_id_value, agent_ip_value, Channel_value);

    /*数据合法性校验(ROS_ID\ROS_IP在重载时校验键值)*/
    //channel校验--仅接受合法信道，否则按未知处理（手动填写）
    if (!((1 <= Channel_value && Channel_value <= 14) || (36 <= Channel_value && Channel_value <= 177))) {
        Channel_value = -1;
    }


    /*现场热重载参数*/
    esp_err_t ret;
    if (ops1.ROSConfig) {
        ret = ops1.ROSConfig(agent_ip_value, ros_domain_id_value, -1);   /*ROS_IP\ROS_ID热重载*/
        if(ret != ESP_OK){
            if(ret == ESP_ERR_INVALID_ARG){
                ESP_LOGE(TAG, "ros_domain_id or agent_ip not valid");
                httpd_resp_set_status(req, HTTPD_200);
                httpd_resp_sendstr(req, "{\"success\": false, \"error\": \"ros_domain_id or agent_ip value not valid\"}");
                cJSON_Delete(root);
                return ESP_OK;

            }else{
                ESP_LOGE(TAG, "ros_domain_id or agent_ip value save fail");
                httpd_resp_set_status(req, HTTPD_200);
                httpd_resp_sendstr(req, "{\"success\": false, \"error\": \"ros_domain_id or agent_ip value save fail\"}");
                cJSON_Delete(root);
                return ESP_OK;       
            }            
        }
    }

    /*发送响应回复并释放动态分配空间*/
    xSemaphoreTake(s_verify_mutex, portMAX_DELAY);
    /*覆盖前先释放旧的待验证配置，避免重复提交时泄漏*/
    if (PendingVerification_ssid_str) {
        free(PendingVerification_ssid_str);
    }
    if (PendingVerification_password_str) {
        free(PendingVerification_password_str);
    }
    PendingVerification_ssid_str = (char *)calloc(1, strlen(ssid_value) + 1);
    PendingVerification_password_str = (char *)calloc(1, strlen(password_value) + 1);
    memcpy(PendingVerification_ssid_str, ssid_value, strlen(ssid_value));
    memcpy(PendingVerification_password_str, password_value, strlen(password_value));

    /*存储目标信道，供 STA_IDLE 连接前预切换 SoftAP 信道使用*/
    PendingVerification_channel = Channel_value;

    Verification_flag = true;
    xSemaphoreGive(s_verify_mutex);
    cJSON_Delete(root);

    /*先回 "connecting" 响应，再触发状态机去切信道/连接*/
    httpd_resp_sendstr(req, "{\"success\": true, \"state\": \"connecting\"}");
    vTaskDelay(pdMS_TO_TICKS(300));
    //Verification_flag 为 true，走 APSTA，当前AP连接不中断（new：因协议栈限制无法保证保持连接，直接走STA）
    /*发起新 STA 连接前丢弃排队中的旧状态位，避免残留的 STA_FAIL 在连接建立后把网络拆回 AP*/
    xEventGroupClearBits(s_wifi_event_group, STA_FAIL_BIT | AP_IDLE_BIT | STA_WAIT_BIT | STA_CONNECTED_BIT);
    xEventGroupSetBits(s_wifi_event_group, STA_IDLE_BIT);

    return ESP_OK;
}

// HTTP GET Handler for '/connect/status'（HTTP服务-'/connect/status'路径-GET请求 处理回调函数）
esp_err_t HTML_ConnectStatus_get_handler(httpd_req_t *req){
    char * state_str = NULL;
    int reason_value = 0;

    switch (Network_state) {
        case STA_WAIT_BIT:{
            state_str = "connecting";            
            break;
        }      
        case STA_CONNECTED_BIT:{
            if(nvs_APInfo_SaveFail){
                state_str = "failed";
                reason_value = -1;
            }else{            
                state_str = "connected";  
            }           
            break;
        } 
        case STA_FAIL_BIT:{
            state_str = "failed";
            reason_value = Disconnect_reasoncode;   // wifi 断开原因                
            break;  
        }                                     
        default:{
            state_str = "failed";
            reason_value = Disconnect_reasoncode; 
            break;  // 回退到 AP_IDLE 时原因仍在
        }                
                                
    }

    /*设置回复内容的类型，供请求方浏览器识别后对应处理*/
    httpd_resp_set_type(req, "application/json"); 
    
    /*构造响应的JSON字符串*/
    cJSON *root = cJSON_CreateObject();
    /*添加键值对*/
    cJSON_AddStringToObject(root, "state", state_str);  
    cJSON_AddNumberToObject(root, "reason", reason_value);
    /*合成完整JSON*/
    const char *sys_info = cJSON_Print(root);

    /*发送响应回复并释放动态分配空间*/
    httpd_resp_sendstr(req, sys_info);
    free((void *)sys_info);
    cJSON_Delete(root);
    return ESP_OK;
}

// HTTP GET Handler for '/scan'（HTTP服务-'/scan'路径-GET请求 处理回调函数）
esp_err_t HTML_Scan_get_handler(httpd_req_t *req){
    /*立即触发一次AP SCAN*/
    wifi_scan();

    /* 去重：同名 SSID 只保留 RSSI 最强的，跳过空 SSID（隐藏网络） */
    static wifi_ap_record_t uniq[DEFAULT_SCAN_LIST_SIZE]; //去重列表，内部的AP均为非同名项
    int uniq_cnt = 0;
    for (int i = 0; i < ap_number; i++) {
        if (ap_info[i].ssid[0] == '\0') continue; //跳过空 SSID（隐藏网络）

        int found = -1;
        //检测当前的AP ssid，是否在去重列表已经出现过了(同名),同名的不同频段AP各自独立
        for (int j = 0; j < uniq_cnt; j++) {
            if (strcmp((const char *)uniq[j].ssid, (const char *)ap_info[i].ssid) == 0) {
                if(bandTypeisSame(uniq[j].primary, ap_info[i].primary)){    //频段(2.4G/5G)相同
                    found = j; break;
                }else{  //频段不同
                    continue;
                }
                
            }
        }

        //当前的AP ssid在去重列表已经出现过了(同名)
        if (found >= 0) {
            //比较哪一个配置中的信号更强，更新到去重列表
            if (ap_info[i].rssi > uniq[found].rssi) uniq[found] = ap_info[i];   
        //本项之前未出现，直接添加到去重列表    
        } else if (uniq_cnt < DEFAULT_SCAN_LIST_SIZE) {
            uniq[uniq_cnt++] = ap_info[i];
        }
    }

    /*设置回复内容的类型，供请求方浏览器识别后对应处理*/
    httpd_resp_set_type(req, "application/json"); 
    
    /*构造响应的JSON字符串*/
    cJSON *infolist = cJSON_CreateArray();

    for(int i = 0; i < uniq_cnt; i ++){
        cJSON *info = cJSON_CreateObject();
        /*添加键值对*/
        cJSON_AddStringToObject(info, "ssid", (const char * const)uniq[i].ssid);  
        cJSON_AddNumberToObject(info, "rssi", uniq[i].rssi);
        cJSON_AddNumberToObject(info, "authmode", uniq[i].authmode);
        cJSON_AddNumberToObject(info, "Channel", uniq[i].primary);

        cJSON_AddItemToArray(infolist, info);
    }

    /*合成完整JSON*/
    const char *sys_info = cJSON_Print(infolist);

    /*发送响应回复并释放动态分配空间*/
    httpd_resp_sendstr(req, sys_info);
    free((void *)sys_info);
    cJSON_Delete(infolist);
    return ESP_OK;    
}
 
// HTTP POST Handler for '/advanced/submit'（HTTP服务-'/advanced/submit'路径-POST请求 处理回调函数）
esp_err_t HTML_AdvancedSubmit_post_handler(httpd_req_t *req){
    extern ROS_ops ops1;    /*(向全局开放) MicroROS操作相关回调函数 结构体对象*/
    int total_len = req->content_len;   /*请求中的正文长度*/
    if(total_len> 1024){
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, 
                    "{\"success\": false, \"error\": \"content too long\"}");
        return ESP_OK;
    }

    int cur_len = 0;                    /*已读取的请求正文长度*/
    char *buf = malloc(total_len + 1);  /*存放请求正文的缓冲*/
    int received = 0;                   /*在一轮内读取的请求正文长度*/

    /*从请求中多次读取内容数据，返回值为本轮读取长度*/
    while (cur_len < total_len) {
        received = httpd_req_recv(req, buf + cur_len, total_len - cur_len);
        if (received <= 0) { /*本轮读取异常*/
            /* Respond with 500 Internal Server Error */
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, 
                                "{\"success\": false, \"error\": \"Failed to post control value\"}");
            free(buf);
            return ESP_OK;
        }
        cur_len += received;
    }
    buf[total_len] = '\0';

    /*JSON字符串解析*/
    cJSON *root = cJSON_Parse(buf);
    if(root == NULL){
        /* Respond with Error */
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, 
                            "{\"success\": false, \"error\": \"Failed to parse JSON\"}");
        free(buf);
        return ESP_OK;
    }else{
        free(buf);
    }
    /*根据“键”名称提取对应的“值”*/
    cJSON * max_tx_power = cJSON_GetObjectItem(root, "max_tx_power");   
    cJSON * agent_port = cJSON_GetObjectItem(root, "agent_port");

    /*数据校验*/
    if(! max_tx_power || ! cJSON_IsNumber(max_tx_power)){
        ESP_LOGE(TAG, "max_tx_power not valid or not exist");
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, 
                            "{\"success\": false, \"error\": \"max_tx_power value not valid or not exist\"}");
        cJSON_Delete(root);
        return ESP_OK;
    }
    if(! agent_port || ! cJSON_IsNumber(agent_port)){
        ESP_LOGE(TAG, "agent_port not valid or not exist");
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, 
                            "{\"success\": false, \"error\": \"agent_port value not valid or not exist\"}");
        cJSON_Delete(root);
        return ESP_OK;
    }

    int max_tx_power_value = max_tx_power->valueint;
    int agent_port_value = agent_port->valueint;

    ESP_LOGI(TAG, "HTML_submit_post: max_tx_power = %d, agent_port = %d", 
             max_tx_power_value, agent_port_value);

    /*数据合法性校验(ROS_PORT在重载时校验键值)*/
    if(!(8 <= max_tx_power_value && max_tx_power_value <= 84)){
        ESP_LOGE(TAG, "max_tx_power not valid");
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, 
                            "{\"success\": false, \"error\": \"max_tx_power value not valid\"}");
        cJSON_Delete(root);
        return ESP_OK;
    }

    /*存储提取出的键值(ROS_PORT在重载时存储键值)*/
    esp_err_t ret;
    ret = nvs_save_TXpower(max_tx_power_value);
    if(ret != ESP_OK){
        ESP_LOGE(TAG, "max_tx_power value save fail");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, 
                            "{\"error\": \"max_tx_power value save fail\"}");
        cJSON_Delete(root);
        return ESP_OK;
    }

    /*现场热重载参数*/
    if(esp_wifi_set_max_tx_power(max_tx_power_value) != ESP_OK){
        ESP_LOGE(TAG, "TXpower set fail on http POST");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, 
                            "{\"error\": \"TXpower set fail\"}");
        cJSON_Delete(root);
        return ESP_OK;
    }

    if (ops1.ROSConfig) {
        ret = ops1.ROSConfig(NULL, -1, agent_port_value);   /*ROS_PORT热重载*/
        if(ret != ESP_OK){
            if(ret == ESP_ERR_INVALID_ARG){
                ESP_LOGE(TAG, "agent_port not valid");
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, 
                                    "{\"success\": false, \"error\": \"agent_port value not valid\"}");
                cJSON_Delete(root);
                return ESP_OK;

            }else{
                ESP_LOGE(TAG, "agent_port value save fail");
                httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, 
                                    "{\"error\": \"agent_port value save fail\"}");
                cJSON_Delete(root);
                return ESP_OK;        
            }            
        }
    }

    /*发送响应回复并释放动态分配空间*/
    cJSON_Delete(root);
    httpd_resp_set_status(req, HTTPD_200);
    httpd_resp_sendstr(req, "{\"success\": \"true\"}");
    return ESP_OK;    
}


/*---------------------------------------------NetWork_Manager 状态处理回调 begin--------------------------------------------------*/

/*STA_IDLE 状态处理回调*/
static bool STA_IDLE_callback(){
    char * ssid_temp = NULL;
    char * password_temp = NULL;

    
    xSemaphoreTake(s_verify_mutex, portMAX_DELAY);
    

    Disconnect_reasoncode = 0;
    nvs_APInfo_SaveFail = false;
    s_retry_num = 0;   /*新的连接尝试，重置重连计数*/

    /*当前连接待验证AP*/
    if(Verification_flag){
        ssid_temp = PendingVerification_ssid_str;
        password_temp = PendingVerification_password_str;         

    /*当前连接指定AP*/
    }else{
        /*根据KEY名，在NVS中读取已保存的AP SSID、PASSWORD*/
        
        esp_err_t err = NVS_get_default_APconfig(&STA_ssid_str, &STA_password_str);
        
        if(err != ESP_OK){
            ESP_LOGI(TAG, "Default AP_config not exist!");
            xEventGroupSetBits(s_wifi_event_group, AP_IDLE_BIT);     
            xSemaphoreGive(s_verify_mutex);
            return false;
        }

        ssid_temp = STA_ssid_str;
        password_temp = STA_password_str; 
    }
    
    ESP_LOGI(TAG, "try to connect AP:%s, password:%s", ssid_temp, password_temp);
    

    /*根据SSID、PASSWORD尝试连接对应AP*/
    wifi_config_t sta_config = {0};
    strlcpy((char *)sta_config.sta.ssid, ssid_temp, sizeof(sta_config.sta.ssid));
    strlcpy((char *)sta_config.sta.password, password_temp, sizeof(sta_config.sta.password));

    if(Verification_flag) esp_wifi_disconnect();  // 打断之前(空配置)的连接尝试

    /*读取当前模式：配网验证阶段是 APSTA→APSTA，此时绝不能 restart，
      否则软AP会被一起停掉，把正在轮询 /connect/status 的浏览器踢下线*/
    /*new:因协议栈限制无法通过esp_wifi_set_channel从AP向外发出CSA（频道切换通知），配网验证已无意义，直接STA*/

    s_sta_connect_wanted = true;   /*切 STA 前置位：STA_START 事件里据此发起连接*/
    wifi_switch_mode(WIFI_MODE_STA, NULL, &sta_config, true);
    

    /*配网验证阶段：先把SoftAP信道切到目标热点信道，避免STA连接时再次切换信道把配网设备踢下线。
      (esp_wifi_set_channel 仅当STA未连接时有效，此处位于 esp_wifi_disconnect 之后、connect 之前)*/
    /* hosted 接口不支持,该操作取消 （Hosted RPC_Resp [0x22d], uid [30], resp code [-1]）*/
    // if (Verification_flag && PendingVerification_channel > 0) {
    //     /*disconnect 是异步命令，稍作等待确保 STA 已真正断开，esp_wifi_set_channel 才会生效*/
    //     vTaskDelay(pdMS_TO_TICKS(100));
    //     esp_err_t ch_ret = esp_wifi_set_channel((uint8_t)PendingVerification_channel, WIFI_SECOND_CHAN_NONE);
    //     if (ch_ret != ESP_OK) {
    //         ESP_LOGW(TAG, "pre-switch AP channel to %d fail: 0x%x", PendingVerification_channel, ch_ret);
    //     } else {
    //         ESP_LOGI(TAG, "pre-switch AP channel to %d ok", PendingVerification_channel);
    //     }
    // }

    if(Verification_flag) esp_wifi_connect();  // 用新SSID/PASSWORD发起连接
    
    ESP_LOGI(TAG, "wifi_init_sta finished.");
    xEventGroupSetBits(s_wifi_event_group, STA_WAIT_BIT);
    xSemaphoreGive(s_verify_mutex);
    

    return true;
}

/*AP_IDLE 状态处理回调*/
static bool AP_IDLE_callback(){
    /*产生自身AP*/
    wifi_config_t ap_config = {0};
    strlcpy((char *)ap_config.ap.ssid, EXAMPLE_ESP_AP_WIFI_SSID, sizeof(ap_config.ap.ssid));
    ap_config.ap.ssid_len = strlen(EXAMPLE_ESP_AP_WIFI_SSID);
    strlcpy((char *)ap_config.ap.password, EXAMPLE_AP_ESP_WIFI_PASS, sizeof(ap_config.ap.password));
    ap_config.ap.max_connection = EXAMPLE_MAX_STA_CONN;
    ap_config.ap.authmode = WIFI_AUTH_WPA_WPA2_PSK;
    ap_config.ap.csa_count = 3;

    s_sta_connect_wanted = false;  /*切 APSTA 前清零：STA_START 事件里不再自动 connect*/
    wifi_switch_mode(WIFI_MODE_APSTA, &ap_config, NULL, true);
    

    /*读取AP网卡信息*/
    esp_netif_ip_info_t ip_info;
    esp_netif_get_ip_info(esp_netif_get_handle_from_ifkey("WIFI_AP_DEF"), &ip_info);

    /*从网卡信息中提取AP热点IP信息*/
    char ip_addr[16];
    inet_ntoa_r(ip_info.ip.addr, ip_addr, 16);
    ESP_LOGI(TAG, "Set up softAP with IP: %s", ip_addr);

    ESP_LOGI(TAG, "wifi_init_softap finished. SSID:'%s' password:'%s'",
             EXAMPLE_ESP_AP_WIFI_SSID, EXAMPLE_AP_ESP_WIFI_PASS);

    // Configure DNS-based captive portal, if configured（DHCP强制门户URL设置-可选）
    #ifdef CONFIG_ESP_ENABLE_DHCP_CAPTIVEPORTAL
        dhcp_set_captiveportal_url();
    #endif

    return true;
}

/*STA_CONNECTED 状态处理回调*/
static bool STA_CONNECTED_callback(){
    xSemaphoreTake(s_verify_mutex, portMAX_DELAY);

    /*当前尝试连接的AP为待验证AP*/
    if(Verification_flag){
        Verification_flag = false;

        /*验证通过，将待验证AP配置写入NVS*/
        esp_err_t err = NVS_set_default_APconfig(PendingVerification_ssid_str, 
                                                 PendingVerification_password_str);
        if(err != ESP_OK){
            nvs_APInfo_SaveFail = true;
            ESP_LOGE(TAG, "PendingVerification AP save fail");
        }

        /*释放之前动态分配的SSID、PASSWORD字符串数据空间*/
        free(PendingVerification_ssid_str);
        free(PendingVerification_password_str);
        PendingVerification_ssid_str = NULL;
        PendingVerification_password_str = NULL;
        PendingVerification_channel = -1;

    }else{
        /*释放之前动态分配的SSID、PASSWORD字符串数据空间*/
        free(STA_ssid_str);
        free(STA_password_str);
        STA_ssid_str = NULL;
        STA_password_str = NULL;
    }
    xSemaphoreGive(s_verify_mutex);
    return true;
}

/*STA_FAIL 状态处理回调*/
static bool STA_FAIL_callback(){
    xSemaphoreTake(s_verify_mutex, portMAX_DELAY);

    /*状态重置为 AP_IDLE*/
    xEventGroupSetBits(s_wifi_event_group, AP_IDLE_BIT);

    /*当前尝试连接的AP为待验证AP*/
    if(Verification_flag){
        Verification_flag = false;
      
        /*释放之前动态分配的SSID、PASSWORD字符串数据空间*/
        free(PendingVerification_ssid_str);
        free(PendingVerification_password_str);
        PendingVerification_ssid_str = NULL;
        PendingVerification_password_str = NULL;
        PendingVerification_channel = -1;

    }else{
        /*释放之前动态分配的SSID、PASSWORD字符串数据空间*/
        free(STA_ssid_str);
        free(STA_password_str);      
        STA_ssid_str = NULL;
        STA_password_str = NULL;
    }
    xSemaphoreGive(s_verify_mutex);
    return true;
}

/*---------------------------------------------NetWork_Manager 状态处理回调 end--------------------------------------------------*/


void NetWork_Manager_Task(void * pvParameters){
    for(;;){

        EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group,
                                               ALL_EVENT_BIT,
                                               pdFALSE,
                                               pdFALSE,
                                               portMAX_DELAY);

        /* xEventGroupWaitBits() returns the bits before the call returned, hence we can test which event actually
        *  happened. */
        if (bits & STA_IDLE_BIT) {
            xEventGroupClearBits(s_wifi_event_group, STA_IDLE_BIT);
            ESP_LOGI(TAG, "NetWork State: STA_IDLE");
            STA_IDLE_callback();
            Network_state = STA_IDLE_BIT;

        } else if (bits & STA_CONNECTED_BIT) {
            xEventGroupClearBits(s_wifi_event_group, STA_CONNECTED_BIT);
            ESP_LOGI(TAG, "NetWork State: STA_CONNECTED");
            STA_CONNECTED_callback();
            Network_state = STA_CONNECTED_BIT;

        } else if (bits & STA_FAIL_BIT) {
            xEventGroupClearBits(s_wifi_event_group, STA_FAIL_BIT);
            ESP_LOGI(TAG, "NetWork State: STA_FAIL");
            STA_FAIL_callback();
            Network_state = STA_FAIL_BIT;

        } else if (bits & STA_WAIT_BIT) {
            xEventGroupClearBits(s_wifi_event_group, STA_WAIT_BIT);
            ESP_LOGI(TAG, "NetWork State: STA_WAIT");
            Network_state = STA_WAIT_BIT;

        } else if (bits & AP_IDLE_BIT) {
            xEventGroupClearBits(s_wifi_event_group, AP_IDLE_BIT);
            ESP_LOGI(TAG, "NetWork State: AP_IDLE");
            AP_IDLE_callback();
            Network_state = AP_IDLE_BIT;

        } 
    }
}


/*---------------------------------------------向外部开放函数接口 begin--------------------------------------------------*/

/*获取IP地址 函数接口
  note：仅当模块STA配网成功时，返回STA局域网IP，否则返回自身AP网卡IP
*/
void Get_network_IP_local(char * ip){
    if(Network_state == STA_CONNECTED_BIT){
        sprintf(ip, IPSTR, IP2STR(&current_ip));
        
    }else{
        strcpy(ip, "192.168.4.1");
    }
}

/*获取模块默认连接热点名 函数接口
  note：当读取失败时 或 NVS还未存储热点配置 时，返回空字符串""
*/
void Get_network_SSID_local(char * ssid){
    char * ssid_temp = NULL;
    char * password_temp = NULL;
    if(NVS_get_default_APconfig(&ssid_temp, &password_temp) == ESP_OK && ssid_temp != NULL){
        strcpy(ssid, ssid_temp);
    }else{
        strcpy(ssid, "");
    }
    free(ssid_temp);
    free(password_temp);
}

/*获取网络状态 函数接口*/
int Get_network_state_local(){
    return Network_state;
}

/*设置网络连接状态 函数接口*/
/** 
 * 开启STA连接，使用内部保存的AP配置-connect_flag = true, ssid = NULL, password = NULL
 * 开启STA连接，使用外部提供的AP配置-connect_flag = true, ssid = str, password = str
 * 关闭STA连接回退AP配网-connect_flag = false
 *
*/
int Netconfig_local(bool connect_flag, char * ssid, char * password){

    xSemaphoreTake(s_verify_mutex, portMAX_DELAY);

    //取消可能仍在途的待验证配置，避免泄漏
    if(PendingVerification_ssid_str){
        free(PendingVerification_ssid_str);
        PendingVerification_ssid_str = NULL;
    }
    if(PendingVerification_password_str){
        free(PendingVerification_password_str);
        PendingVerification_password_str = NULL;
    } 
    PendingVerification_channel = -1;
    Verification_flag = false;
    

    if(!connect_flag){
        //断开当前STA连接，重新进入AP配网模式，开启自身AP
        xEventGroupSetBits(s_wifi_event_group, AP_IDLE_BIT);
    }
    else{

        if(ssid && password){   //使用外部提供配置
            Verification_flag = true;
            PendingVerification_ssid_str = (char *)calloc(1, strlen(ssid) + 1);
            PendingVerification_password_str = (char *)calloc(1, strlen(password) + 1);
            memcpy(PendingVerification_ssid_str, ssid, strlen(ssid));
            memcpy(PendingVerification_password_str, password, strlen(password));  

        }

        /*发起新 STA 连接前丢弃排队中的旧状态位，避免残留状态杀新请求*/
        xEventGroupClearBits(s_wifi_event_group, STA_FAIL_BIT | AP_IDLE_BIT | STA_WAIT_BIT | STA_CONNECTED_BIT);
        xEventGroupSetBits(s_wifi_event_group, STA_IDLE_BIT);
    }

    xSemaphoreGive(s_verify_mutex);
    return 0;
}

/*wifi_manager 初始化&启动函数*/
esp_err_t wifi_manager_init(){
    // Initialize networking stack
    ESP_ERROR_CHECK(esp_netif_init());

    // Create default event loop needed by the  main app
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    esp_netif_create_default_wifi_sta();    /*初始化一张STA专用网卡*/
    esp_netif_create_default_wifi_ap();     /*初始化一张AP专用网卡*/

    /*测试：把 wifi 驱动的配置存储改到 RAM，避免驱动在 init/start 阶段往 NVS 写 flash。
      init 前调用一次（若驱动不允许会返回错误，仅打印），init 后再调用一次确保生效。*/
    

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    
    

    esp_event_handler_instance_t instance_any_id;
    esp_event_handler_instance_t instance_got_ip;
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT,
                                                        ESP_EVENT_ANY_ID,
                                                        &event_handler,
                                                        NULL,
                                                        &instance_any_id));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT,
                                                        IP_EVENT_STA_GOT_IP,
                                                        &event_handler,
                                                        NULL,
                                                        &instance_got_ip));

    ESP_LOGI(TAG, "ESP_WIFI work start...");
    s_wifi_event_group = xEventGroupCreate();
    s_verify_mutex = xSemaphoreCreateMutex();
    if (s_verify_mutex == NULL) {
        ESP_LOGE(TAG, "create verification mutex failed");
        return ESP_FAIL;
    }
    xEventGroupSetBits(s_wifi_event_group, STA_IDLE_BIT);   /*设置事件标志-MCU处于STA模式，当前空闲，等待连接*/

    BaseType_t result = xTaskCreate(NetWork_Manager_Task, "NetWork_Manager", 3 * 1024, NULL, 10, NULL);
    if(result == pdPASS){
        /*绑定对全局开放的回调函数*/
        ops.Get_network_state = Get_network_state_local;
        ops.NetConfig = Netconfig_local;
        ops.Get_network_SSID = Get_network_SSID_local;
        ops.Get_network_IP = Get_network_IP_local;
        return ESP_OK;

    }else{
        return ESP_FAIL;
    }

}

/*---------------------------------------------向外部开放函数接口 end--------------------------------------------------*/