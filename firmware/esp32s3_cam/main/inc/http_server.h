#ifndef _http_server_h_
#define _http_server_h_

#include "esp_http_server.h"   /* httpd_handle_t */

/*HTTP服务器初始化函数*/
httpd_handle_t start_webserver(void);

#endif