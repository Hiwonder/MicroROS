/* WiFi station Example

   This example code is in the Public Domain (or CC0 licensed, at your option.)

   Unless required by applicable law or agreed to in writing, this
   software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
   CONDITIONS OF ANY KIND, either express or implied.
*/
#include <string.h>
#include <stdbool.h>
#include "cJSON.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "esp_err.h"
#include "esp_log.h"

#include "esp_http_server.h"

#include "nvs_UserInfo_manager.h"
#include "http_server.h"
#include "camera.h"
#include "wifi_manager.h"
#include "global.h"


extern const uint8_t index_html_gz_start[] asm("_binary_index_html_gz_start");
extern const uint8_t index_html_gz_end[] asm("_binary_index_html_gz_end");
extern const uint8_t loading_jpg_gz_start[] asm("_binary_loading_jpg_gz_start");
extern const uint8_t loading_jpg_gz_end[] asm("_binary_loading_jpg_gz_end");
extern const uint8_t favicon_ico_gz_start[] asm("_binary_favicon_ico_gz_start");
extern const uint8_t favicon_ico_gz_end[] asm("_binary_favicon_ico_gz_end");
extern const uint8_t assets_index_js_gz_start[] asm("_binary_index_js_gz_start");
extern const uint8_t assets_index_js_gz_end[] asm("_binary_index_js_gz_end");
extern const uint8_t assets_index_css_gz_start[] asm("_binary_index_css_gz_start");
extern const uint8_t assets_index_css_gz_end[] asm("_binary_index_css_gz_end");

extern const char HTML_ConfigurationPage_start[] asm("_binary_wifi_configuration_html_start");
extern const char HTML_ConfigurationPage_end[] asm("_binary_wifi_configuration_html_end");

extern const char HTML_DonePage_start[] asm("_binary_wifi_configuration_done_html_start");
extern const char HTML_DonePage_end[] asm("_binary_wifi_configuration_done_html_end");

static const char *TAG = "http_server";


/*---------------------------------------------HTTP-各URL标准请求方法 处理回调 begin--------------------------------------------------*/

/**
 * @note 此处仅放置与nvs存储读写、前端文件传输等与其他功能耦合度较低，近似于原子实现的处理回调，
 *   其他 与别的功能高度耦合的回调 分别在对应功能的头文件实现
*/

// HTTP GET Handler for '/'（HTTP服务-'/'路径-GET请求 处理回调函数）
static esp_err_t HTML_ConfigurationPage_get_handler(httpd_req_t *req){
    uint32_t HTML_len = HTML_ConfigurationPage_end - HTML_ConfigurationPage_start;

    ESP_LOGI(TAG, "Serve HTML Configuration");
    /*设置回复内容的类型，供请求方浏览器识别后对应处理*/
    httpd_resp_set_type(req, "text/html");  
    httpd_resp_send(req, HTML_ConfigurationPage_start, HTML_len); /*将HTML发送至请求方*/

    return ESP_OK;
}

// HTTP GET Handler for '/done.html'（HTTP服务-'/done.html'路径-GET请求 处理回调函数）
static esp_err_t HTML_DonePage_get_handler(httpd_req_t *req){
    extern Network_ops ops; /*(向全局开放) 网络操作相关回调函数 结构体对象*/

    const uint32_t HTML_len = HTML_DonePage_end - HTML_DonePage_start;

    ESP_LOGI(TAG, "Serve HTML Done");
    /*设置回复内容的类型，供请求方浏览器识别后对应处理*/
    httpd_resp_set_type(req, "text/html");  
    httpd_resp_send(req, HTML_DonePage_start, HTML_len); /*将HTML发送至请求方*/

    /* done 页已下发，现在可以关热点、切纯 STA */
    if(ops.NetConfig){
       ops.NetConfig(true, NULL, NULL);    //Verification_flag 已为 false，走纯 STA 
    }

    return ESP_OK;
}
 
// HTTP GET Handler for '/saved/list'（HTTP服务-'/saved/list'路径-GET请求 处理回调函数）
static esp_err_t HTML_SaveList_get_handler(httpd_req_t *req){
    /*设置回复内容的类型，供请求方浏览器识别后对应处理*/
    httpd_resp_set_type(req, "application/json"); 

    /*读取NVS中已保存的AP配置*/
    char * NVS_APsaved_list;
    esp_err_t ret = nvs_load_APconfig(&NVS_APsaved_list);
    if(ret != ESP_OK){
        ESP_LOGE(TAG, "Saved AP_list read fail");
        return ret;
    }

    cJSON * root = cJSON_Parse(NVS_APsaved_list);   //将NVS中的AP配置字符串转化为JSON
    if(root == NULL){
        return ESP_FAIL;
    }
    int APnum = cJSON_GetArraySize(root);    //已有AP配置项数
    char *APname[APnum];                     //已有AP名称字符串数组

    for(int i = 0; i < APnum; i ++){
        cJSON * item = cJSON_GetArrayItem(root, i);
        APname[i] = cJSON_GetObjectItemCaseSensitive(item, NVS_APconfig_SSID_KEY)->valuestring;
    }
    cJSON * saved_list = cJSON_CreateStringArray((const char *const *)APname, APnum);    //构造CJSON字符串数组
    char * saved_list_str = cJSON_Print(saved_list);

    /*发送响应回复并释放动态分配空间*/
    httpd_resp_sendstr(req, saved_list_str);
    cJSON_Delete(root);
    cJSON_Delete(saved_list);
    free(saved_list_str);
    free(NVS_APsaved_list);
    return ESP_OK;
}

// HTTP GET Handler for '/saved/set_default?index=*'（HTTP服务-'/saved/set_default?index=*'路径-GET请求 处理回调函数）
static esp_err_t HTML_SetDefaultIndex_post_handler(httpd_req_t *req){
    size_t query_len = httpd_req_get_url_query_len(req);
    char * buf = calloc(1, query_len + 1);  //转存http请求中的查询信息字符串
    esp_err_t ret;
    ESP_LOGI(TAG, "receive query set_default");
    if(httpd_req_get_url_query_str(req, buf, query_len + 1) != ESP_OK){ //转存http请求中的查询信息
        ESP_LOGE(TAG, "parse query fail");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, 
                            "{\"success\": false, \"error\": \"parse query fail\"}");
        return ESP_FAIL; 
    }

    /*设置回复内容的类型，供请求方浏览器识别后对应处理*/
    httpd_resp_set_type(req, "application/json"); 

    int index = 0;  //待操作的配置项序号
    char index_query_buf[10]; //转存查询信息中包含index查询值的缓冲区(ps:"index=3")
    ret = httpd_query_key_value(buf, "index", index_query_buf, sizeof(index_query_buf));
    if(ret != ESP_OK){   //无法按指定格式解析
        ESP_LOGE(TAG, "delete_index query not exist");
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, 
                            "{\"success\": false, \"error\": \"delete_index query not exist\"}");
        return ESP_FAIL;
    }else{
        index = atoi(index_query_buf);
    }

    /*执行置顶项操作*/
    if(nvs_saved_set_default_APconfig(index) != ESP_OK){
        ESP_LOGE(TAG, "delete_index operate fail");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, 
                            "{\"success\": false, \"error\": \"delete_index operate fail\"}");
        return ESP_FAIL;        
    }

    httpd_resp_set_status(req, HTTPD_200);
    httpd_resp_sendstr(req, "{\"success\": true}");
    return ESP_OK;
}

// HTTP GET Handler for '/saved/delete?index=*'（HTTP服务-'/saved/delete?index=*'路径-GET请求 处理回调函数）
static esp_err_t HTML_DeleteIndex_get_handler(httpd_req_t *req){
    size_t query_len = httpd_req_get_url_query_len(req);
    char * buf = calloc(1, query_len + 1);  //转存http请求中的查询信息字符串
    esp_err_t ret;
    ESP_LOGI(TAG, "receive query delete");
    if(httpd_req_get_url_query_str(req, buf, query_len + 1) != ESP_OK){ //转存http请求中的查询信息
        ESP_LOGE(TAG, "parse query fail");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, 
                            "{\"success\": false, \"error\": \"parse query fail\"}");
        return ESP_FAIL; 
    }

    /*设置回复内容的类型，供请求方浏览器识别后对应处理*/
    httpd_resp_set_type(req, "application/json"); 

    int index = 0;  //待操作的配置项序号
    char index_query_buf[10]; //转存查询信息中包含index查询值的缓冲区(ps:"index=3")
    ret = httpd_query_key_value(buf, "index", index_query_buf, sizeof(index_query_buf));
    if(ret != ESP_OK){   //无法按指定格式解析
        ESP_LOGE(TAG, "delete_index query not exist");
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, 
                            "{\"success\": false, \"error\": \"delete_index query not exist\"}");
        return ESP_FAIL;
    }else{
        index = atoi(index_query_buf);
    }

    /*执行删除项操作*/
    if(nvs_saved_delete_APconfig(index) != ESP_OK){
        ESP_LOGE(TAG, "delete_index operate fail");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, 
                            "{\"success\": false, \"error\": \"delete_index operate fail\"}");
        return ESP_FAIL;        
    }

    httpd_resp_set_status(req, HTTPD_200);
    httpd_resp_sendstr(req, "{\"success\": true}");
    return ESP_OK;
}

// HTTP GET Handler for '/advanced/config'（HTTP服务-'/advanced/config'路径-GET请求 处理回调函数）
static esp_err_t HTML_AdvancedConfig_get_handler(httpd_req_t *req){
    uint32_t max_tx_power = 0;
    uint32_t agent_port = 0;
    uint32_t ros_domain_id = 0;
    char agent_ip[20] = {0};
    extern volatile bool ros_domain_id_set;     /*ros_domain_id已修改标志位*/
    extern ROS_ops ops1;    /*(向全局开放) MicroROS操作相关回调函数 结构体对象*/

    /*读取NVS*/
    if(nvs_load_TXpower(&max_tx_power) != ESP_OK){
        ESP_LOGE(TAG, "read max_tx_power fail on http GET");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                            "{\"error\": \"read max_tx_power fail\"}");
        return ESP_FAIL;
    }
    if(!ops1.Get_agent_PORT || ops1.Get_agent_PORT(&agent_port) != ESP_OK){
        ESP_LOGE(TAG, "read agent_port fail on http GET");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                            "{\"error\": \"read agent_port fail\"}");
        return ESP_FAIL;
    }
    if(!ops1.Get_agent_ID || ops1.Get_agent_ID(&ros_domain_id) != ESP_OK){
        ESP_LOGE(TAG, "read ros_domain_id fail on http GET");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                            "{\"error\": \"read ros_domain_id fail\"}");
        return ESP_FAIL;
    }
    if(!ops1.Get_agent_IP || ops1.Get_agent_IP(agent_ip, sizeof(agent_ip)) != ESP_OK){
        ESP_LOGE(TAG, "read agent_ip fail on http GET");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                            "{\"error\": \"read agent_ip fail\"}");
        return ESP_FAIL;
    }

    /*设置回复内容的类型，供请求方浏览器识别后对应处理*/
    httpd_resp_set_type(req, "application/json"); 
    
    /*构造响应的JSON字符串*/
    cJSON *root = cJSON_CreateObject();
    /*添加键值对*/
    cJSON_AddNumberToObject(root, "max_tx_power", max_tx_power);
    cJSON_AddNumberToObject(root, "agent_port", agent_port);
    cJSON_AddStringToObject(root, "transport_mode", "WIFI"); 
    cJSON_AddStringToObject(root, "agent_ip", agent_ip);  
    cJSON_AddNumberToObject(root, "ros_domain_id", (ros_domain_id_set) ? ros_domain_id : 0); 
    cJSON_AddBoolToObject(root, "ros_domain_id_set", ros_domain_id_set);

    /*合成完整JSON*/
    const char *sys_info = cJSON_Print(root);
    ESP_LOGI(TAG, "receive /advanced/config request, answer:%s", sys_info);

    /*发送响应回复并释放动态分配空间*/
    httpd_resp_sendstr(req, sys_info);
    free((void *)sys_info);
    cJSON_Delete(root);
    return ESP_OK;
}

/*
 * @brief http服务器 "/video_page" URL处理回调
*/
static esp_err_t static_file_handler(httpd_req_t *req){
    const char *uri = req->uri;
    ESP_LOGI(TAG, "static_file_handler work, URL:%s", uri);

    /* Route to appropriate static file based on URI */
    if (strcmp(uri, "/video_page") == 0) {
        httpd_resp_set_type(req, "text/html");
        httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
        return httpd_resp_send(req, (const char *)index_html_gz_start, index_html_gz_end - index_html_gz_start);
    } else if (strcmp(uri, "/loading.jpg") == 0) {
        httpd_resp_set_type(req, "image/jpeg");
        httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
        return httpd_resp_send(req, (const char *)loading_jpg_gz_start, loading_jpg_gz_end - loading_jpg_gz_start);
    } else if (strcmp(uri, "/favicon.ico") == 0) {
        httpd_resp_set_type(req, "image/x-icon");
        httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
        return httpd_resp_send(req, (const char *)favicon_ico_gz_start, favicon_ico_gz_end - favicon_ico_gz_start);
    } else if (strcmp(uri, "/assets/index.js") == 0) {
        httpd_resp_set_type(req, "application/javascript");
        httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
        return httpd_resp_send(req, (const char *)assets_index_js_gz_start, assets_index_js_gz_end - assets_index_js_gz_start);
    } else if (strcmp(uri, "/assets/index.css") == 0) {
        httpd_resp_set_type(req, "text/css");
        httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
        return httpd_resp_send(req, (const char *)assets_index_css_gz_start, assets_index_css_gz_end - assets_index_css_gz_start);
    }

    /* If no static file matches, return 404 */
    ESP_LOGW(TAG, "File not found: %s", uri);
    httpd_resp_send_404(req);
    return ESP_FAIL;
}


/*HTTP-各URL标准请求方法 注册结构体*/
static const httpd_uri_t root = {
    .uri = "/", //URL路径
    .method = HTTP_GET,
    .handler = HTML_ConfigurationPage_get_handler
};

static const httpd_uri_t done = {
    .uri = "/done.html", //URL路径
    .method = HTTP_GET,
    .handler = HTML_DonePage_get_handler
};

static const httpd_uri_t submit = {
    .uri = "/submit", //URL路径
    .method = HTTP_POST,
    .handler = HTML_submit_post_handler
};

static const httpd_uri_t ConnectStatus = {
    .uri = "/connect/status", //URL路径
    .method = HTTP_GET,
    .handler = HTML_ConnectStatus_get_handler
};

static const httpd_uri_t Scan = {
    .uri = "/scan", //URL路径
    .method = HTTP_GET,
    .handler = HTML_Scan_get_handler
};

static const httpd_uri_t SaveList = {
    .uri = "/saved/list", //URL路径
    .method = HTTP_GET,
    .handler = HTML_SaveList_get_handler
};

static const httpd_uri_t DeleteIndex = {
    .uri = "/saved/delete", //URL路径（查询串?index=N 由 handler 内部解析，不参与 URI 匹配）
    .method = HTTP_GET,
    .handler = HTML_DeleteIndex_get_handler
};

static const httpd_uri_t SetDefaultIndex = {
    .uri = "/saved/set_default", //URL路径（查询串?index=N 由 handler 内部解析，不参与 URI 匹配）
    .method = HTTP_GET,
    .handler = HTML_SetDefaultIndex_post_handler
};

static const httpd_uri_t AdvancedSubmit = {
    .uri = "/advanced/submit", //URL路径
    .method = HTTP_POST,
    .handler = HTML_AdvancedSubmit_post_handler
};

static const httpd_uri_t AdvancedConfig = {
    .uri = "/advanced/config", //URL路径
    .method = HTTP_GET,
    .handler = HTML_AdvancedConfig_get_handler
};

static const httpd_uri_t static_file_uris[] = {
    { .uri = "/video_page",       .method = HTTP_GET, .handler = static_file_handler },
    { .uri = "/loading.jpg",      .method = HTTP_GET, .handler = static_file_handler },
    { .uri = "/favicon.ico",      .method = HTTP_GET, .handler = static_file_handler },
    { .uri = "/assets/index.js",  .method = HTTP_GET, .handler = static_file_handler },
    { .uri = "/assets/index.css", .method = HTTP_GET, .handler = static_file_handler },
};

static const httpd_uri_t capture_image_uri = {
    .uri = "/api/capture_image",
    .method = HTTP_GET,
    .handler = capture_image_handler,
};

static const httpd_uri_t capture_binary_uri = {
    .uri = "/api/capture_binary",
    .method = HTTP_GET,
    .handler = capture_binary_handler,
};

static const httpd_uri_t camera_info_uri = {
    .uri = "/api/get_camera_info",
    .method = HTTP_GET,
    .handler = camera_info_handler,
};

static const httpd_uri_t camera_settings_uri = {
    .uri = "/api/set_camera_config",
    .method = HTTP_POST,
    .handler = camera_settings_handler,
};

static const httpd_uri_t stream_0_uri = {
    .uri = "/stream",
    .method = HTTP_GET,
    .handler = image_stream_handler,
};


/*---------------------------------------------HTTP-各URL标准请求方法 处理回调 end--------------------------------------------------*/


// HTTP Error (404) Handler - Redirects all requests to the root page
/*404:请求没匹配上任何HTTP提供的 URI*/
static esp_err_t http_404_error_handler(httpd_req_t *req, httpd_err_code_t err){
    const char *uri = req->uri;
    // Set status(303-强制客户端用 GET 去请求 Location 指定的地址)
    httpd_resp_set_status(req, "303 See Other");    /*设置响应状态，默认 '200 OK'*/
    // Redirect to the "/" root directory
    httpd_resp_set_hdr(req, "Location", "/");    /*设置响应额外的标头字段*/
    /*将响应内容字符串发送至请求方*/
    // iOS requires content in the response to detect a captive portal, simply redirecting is not sufficient.
    httpd_resp_send(req, "Redirect to the captive portal", HTTPD_RESP_USE_STRLEN);

    ESP_LOGI(TAG, "unregister URL:%s, Redirecting to root", uri);
    return ESP_OK;
}

/*注册单个URI处理程序，失败时打印错误（避免槽位满等静默失败）*/
static void register_uri_handler_checked(httpd_handle_t server, const httpd_uri_t *uri){
    esp_err_t ret = httpd_register_uri_handler(server, uri);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "register URI '%s' fail: %s", uri->uri, esp_err_to_name(ret));
    }
}

/*HTTP服务器初始化函数*/
httpd_handle_t start_webserver(void){
    if (CONFIG_LOG_MAXIMUM_LEVEL > CONFIG_LOG_DEFAULT_LEVEL) {
        /* If you only want to open more logs in the wifi module, you need to make the max level greater than the default level,
         * and call esp_log_level_set() before esp_wifi_init() to improve the log level of the wifi module. */
        esp_log_level_set("wifi", CONFIG_LOG_MAXIMUM_LEVEL);
    }
    esp_log_level_set("httpd_uri", ESP_LOG_WARN);

    /*Turn of warnings from HTTP server as redirecting traffic will yield
      lots of invalid requests*/  
    esp_log_level_set("httpd_uri", ESP_LOG_ERROR);
    esp_log_level_set("httpd_txrx", ESP_LOG_ERROR);
    esp_log_level_set("httpd_parse", ESP_LOG_ERROR);
    

    httpd_handle_t server = NULL;
    httpd_config_t config = HTTPD_DEFAULT_CONFIG(); /*HTTP服务器配置*/
    config.stack_size = 8192;       /*默认仅4KB，/scan阻塞扫描(经esp_hosted RPC)会栈溢出，需调大*/
    config.max_open_sockets = 13;   /*最大运行客户端/套接字同时连接的个数（预留3个底层自用）*/
    config.max_uri_handlers = 25;   /*URI handler上限，默认仅8个；本工程注册了22个URI，需调大，否则回调注册失败*/
    config.lru_purge_enable = true; /*长时间未使用的连接将被清除*/
    /*选择URL匹配算法/函数，默认使用strcmp(需完全契合)，httpd_uri_match_wildcard支持通配符'*','?'匹配*/
    config.uri_match_fn = httpd_uri_match_wildcard; 

    // Start the httpd server
    ESP_LOGI(TAG, "Starting server on port: '%d'", config.server_port); /*收发HTTP流量的TCP端口号*/
    if (httpd_start(&server, &config) == ESP_OK) {  /*创建 HTTP 服务器的实例*/
        // Set URI handlers
        ESP_LOGI(TAG, "Registering URI handlers");
        register_uri_handler_checked(server, &root);  /*注册URL处理程序*/
        register_uri_handler_checked(server, &done);
        register_uri_handler_checked(server, &submit);
        register_uri_handler_checked(server, &ConnectStatus);
        register_uri_handler_checked(server, &Scan);
        register_uri_handler_checked(server, &SaveList);
        register_uri_handler_checked(server, &DeleteIndex);
        register_uri_handler_checked(server, &SetDefaultIndex);
        register_uri_handler_checked(server, &AdvancedSubmit);
        register_uri_handler_checked(server, &AdvancedConfig);

        register_uri_handler_checked(server, &capture_image_uri);
        register_uri_handler_checked(server, &capture_binary_uri);
        register_uri_handler_checked(server, &camera_info_uri);
        register_uri_handler_checked(server, &camera_settings_uri);
        register_uri_handler_checked(server, &stream_0_uri);
        for (int i = 0; i < sizeof(static_file_uris) / sizeof(static_file_uris[0]); i++) {
            register_uri_handler_checked(server, &static_file_uris[i]);
        }

        esp_err_t err_ret = httpd_register_err_handler(server, HTTPD_404_NOT_FOUND, http_404_error_handler); /*注册错误码处理程序*/
        if (err_ret != ESP_OK) {
            ESP_LOGE(TAG, "register 404 err handler fail: %s", esp_err_to_name(err_ret));
        }

    }
    return server;
}

