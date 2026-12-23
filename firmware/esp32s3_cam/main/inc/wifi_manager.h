#ifndef _wifi_manager_h_
#define _wifi_manager_h_

#include "esp_http_server.h"   /* httpd_req_t */

// HTTP POST Handler for '/submit'（HTTP服务-'/submit'路径-POST请求 处理回调函数）
/*保存 Wi-Fi 配置并触发 STA 连接*/
esp_err_t HTML_submit_post_handler(httpd_req_t *req);

// HTTP GET Handler for '/connect/status'（HTTP服务-'/connect/status'路径-GET请求 处理回调函数）
esp_err_t HTML_ConnectStatus_get_handler(httpd_req_t *req);

// HTTP GET Handler for '/scan'（HTTP服务-'/scan'路径-GET请求 处理回调函数）
esp_err_t HTML_Scan_get_handler(httpd_req_t *req);

// HTTP POST Handler for '/advanced/submit'（HTTP服务-'/advanced/submit'路径-POST请求 处理回调函数）
esp_err_t HTML_AdvancedSubmit_post_handler(httpd_req_t *req);


/*wifi_manager 初始化&启动函数*/
esp_err_t wifi_manager_init();

#endif