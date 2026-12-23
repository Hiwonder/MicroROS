/* WiFi station Example

   This example code is in the Public Domain (or CC0 licensed, at your option.)

   Unless required by applicable law or agreed to in writing, this
   software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
   CONDITIONS OF ANY KIND, either express or implied.
*/
#include <string.h>
#include <stdbool.h>
#include <inttypes.h>
#include <unistd.h>
#include <fcntl.h>
#include <time.h>
#include <assert.h>
#include "cJSON.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_check.h"
#include "driver/gpio.h"
#include "esp_heap_caps.h"

#include <sys/ioctl.h>

#include "esp_http_server.h"
#include "micro_ros_camera_bridge.h"

#include "camera.h"
#include "global.h"

#define Debug_flag  0

// ==============================================================================
// Camera resolution configuration (six supported sizes) / 摄像头分辨率配置（保留 6 种支持的分辨率）:
//   - FRAMESIZE_QQVGA (160x120, lowest resolution; maximum frame rate) / 最低分辨率，帧率最高
//   - FRAMESIZE_QVGA (320x240, standard 4:3; recommended for high frame rates) / 标准 4:3 画面，适合高帧率，默认推荐
//   - FRAMESIZE_CIF (400x296, wide view with smooth motion) / 宽幅画面，运动更流畅
//   - FRAMESIZE_HVGA (480x320, enhanced image quality and wider view) / 画质更细腻，视野更广
//   - FRAMESIZE_VGA (640x480, high definition with rich detail) / 高清画面，细节丰富
//   - FRAMESIZE_SVGA (800x600, maximum detail for high-resolution streaming) / 细节最丰富，适合高分辨率图传
// ==============================================================================
#define CAMERA_DEFAULT_FRAMESIZE    FRAMESIZE_QVGA
#define CAMERA_DEFAULT_PIXFORMAT    PIXFORMAT_RGB565
#define CAMERA_DEFAULT_FB_COUNT     4

// Current resolution and pixel format, shared with other modules / 当前分辨率和像素格式，供其他模块读取或配置
framesize_t g_camera_framesize = CAMERA_DEFAULT_FRAMESIZE;
pixformat_t g_camera_pixformat = CAMERA_DEFAULT_PIXFORMAT;

static QueueHandle_t xQueueFrameO = NULL;
/*摄像头驱动重配 互斥锁：串行化“启动推流任务”与“切换分辨率（重建驱动）”，避免二者交叉执行*/
static SemaphoreHandle_t xMutex_camera_reconfig = NULL;

#define EXAMPLE_JPEG_ENC_QUALITY   CONFIG_EXAMPLE_JPEG_COMPRESSION_QUALITY /*JPEG图像质量压缩百分比*/

//http额外响应标头（分隔符声明）
#define EXAMPLE_PART_BOUNDARY      CONFIG_EXAMPLE_HTTP_PART_BOUNDARY   /*http流分隔字符串*/

static const char *STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" EXAMPLE_PART_BOUNDARY;  
//http分块响应分隔符
static const char *STREAM_BOUNDARY = "\r\n--" EXAMPLE_PART_BOUNDARY "\r\n";    
//http分块响应头 
static const char *STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\nX-Timestamp: %lld.%06ld\r\n\r\n";

static const char *TAG = "camera";

volatile bool Camera_TASK_alive_flag = false;   /*Camera_TASK实时存活状态标志位*/
volatile bool Camera_TASK_CloseNotify_flag = false;   /*Camera_TASK关闭通知标志位（与Camera_TASK的生存周期不完全同步！）*/
Camera_TASK_info info = {0};
web_cam_video_t video = {0};

cam_ops ops2;   /*(向全局开放) camera操作相关回调函数 结构体对象*/



/*---------------------------------------------HTTP-各URL标准请求方法 处理回调 begin--------------------------------------------------*/

/**
 * @note 此处仅放置与摄像头&图像数据的http处理回调
*/

static char *get_cameras_json(web_cam_video_t web_cam){

    cJSON *root = cJSON_CreateObject();
    cJSON *cameras = cJSON_CreateArray();
    cJSON_AddItemToObject(root, "cameras", cameras);

    char src_str[32];

    cJSON *camera = cJSON_CreateObject();
    cJSON_AddNumberToObject(camera, "index", web_cam.index);
    assert(snprintf(src_str, sizeof(src_str), "/stream") > 0);
    cJSON_AddStringToObject(camera, "src", src_str);
    cJSON_AddNumberToObject(camera, "currentFrameRate", web_cam.frame_rate);
    cJSON_AddNumberToObject(camera, "currentImageFormat", web_cam.obj.frm_format);
    assert(snprintf(src_str, sizeof(src_str), "JPEG %" PRIu32 "x%" PRIu32, web_cam.width, web_cam.height) > 0);
    cJSON_AddStringToObject(camera, "currentImageFormatDescription", src_str);

    if (web_cam.support_control_jpeg_quality) {
        cJSON_AddNumberToObject(camera, "currentQuality", web_cam.obj.jpeg_quality);
    }

    cJSON *current_resolution = cJSON_CreateObject();
    cJSON_AddNumberToObject(current_resolution, "width", web_cam.width);
    cJSON_AddNumberToObject(current_resolution, "height", web_cam.height);
    cJSON_AddItemToObject(camera, "currentResolution", current_resolution);   /*字段名与前端 Camera.currentResolution 保持一致*/

    cJSON *image_formats = cJSON_CreateArray();
    cJSON *image_format = cJSON_CreateObject();
    cJSON_AddNumberToObject(image_format, "id", 0);
    assert(snprintf(src_str, sizeof(src_str), "JPEG %" PRIu32 "x%" PRIu32, web_cam.width, web_cam.height) > 0);
    cJSON_AddStringToObject(image_format, "description", src_str);

    if (web_cam.support_control_jpeg_quality) {
        cJSON *image_format_quality = cJSON_CreateObject();

        int min_quality = 0;
        int max_quality = 100;
        int step_quality = 1;
        int default_quality = EXAMPLE_JPEG_ENC_QUALITY;

        cJSON_AddNumberToObject(image_format_quality, "min", min_quality);
        cJSON_AddNumberToObject(image_format_quality, "max", max_quality);
        cJSON_AddNumberToObject(image_format_quality, "step", step_quality);
        cJSON_AddNumberToObject(image_format_quality, "default", default_quality);
        cJSON_AddItemToObject(image_format, "quality", image_format_quality);
    }
    cJSON_AddItemToArray(image_formats, image_format);

    cJSON_AddItemToObject(camera, "imageFormats", image_formats);
    cJSON_AddItemToArray(cameras, camera);

    // cJSON_AddNumberToObject(camera, "measuredFrameRate", measured_fps);

    char *output = cJSON_Print(root);
    cJSON_Delete(root);
    return output;
}

/*
 * @brief http服务器 "/api/get_camera_info" URL处理回调
*/
esp_err_t camera_info_handler(httpd_req_t *req){
    esp_err_t ret;
    char *output = get_cameras_json(video);
    if (!output) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "out of memory");
        return ESP_ERR_NO_MEM;
    }

    httpd_resp_set_type(req, "application/json");
    ret = httpd_resp_sendstr(req, output);
    free(output);

    return ret;
}

/*
 * @brief http服务器 "/api/set_camera_config" URL处理回调
*/
esp_err_t camera_settings_handler(httpd_req_t *req){
    esp_err_t ret;
    char *content;

    /*动态分配空间，获取请求体正文内容*/
    content = (char *)calloc(1, req->content_len + 1);
    ESP_RETURN_ON_FALSE(content, ESP_ERR_NO_MEM, TAG, "failed to allocate memory");
    ESP_GOTO_ON_FALSE(httpd_req_recv(req, content, req->content_len) > 0, ESP_FAIL, 
                      camera_settings_handler_fail0, TAG, "failed to recv content");
    ESP_LOGD(TAG, "content: %s", content);

    /*解析请求体正文*/
    cJSON *json_root = cJSON_Parse(content);
    free(content);
    content = NULL;
    ESP_GOTO_ON_FALSE(json_root, ESP_FAIL, camera_settings_handler_fail0, TAG, "failed to parse JSON");

    /*获取index字段数据，并检验数据有效性*/
    cJSON *json_index = cJSON_GetObjectItem(json_root, "index");
    ESP_GOTO_ON_FALSE(json_index && cJSON_IsNumber(json_index), ESP_ERR_INVALID_ARG, 
                      camera_settings_handler_fail1, TAG, "missing or invalid index field");
    int index = json_index->valueint;
    ESP_GOTO_ON_FALSE((index >= 0), ESP_ERR_INVALID_ARG, 
                      camera_settings_handler_fail1, TAG, "invalid index");

    /*获取image_format字段数据，并检验数据有效性*/
    cJSON *json_image_format = cJSON_GetObjectItem(json_root, "image_format");
    ESP_GOTO_ON_FALSE(json_image_format && cJSON_IsNumber(json_image_format), ESP_ERR_INVALID_ARG, 
                      camera_settings_handler_fail1, TAG, "missing or invalid image_format field");
    int image_format = json_image_format->valueint;
    /*当前仅支持 id=0（JPEG），其他格式直接拒绝，避免客户端误以为已生效*/
    ESP_GOTO_ON_FALSE(image_format == 0, ESP_ERR_INVALID_ARG,
                      camera_settings_handler_fail1, TAG, "unsupported image_format");

    /*获取jpeg_quality字段数据，并检验数据有效性*/
    cJSON *json_jpeg_quality = cJSON_GetObjectItem(json_root, "jpeg_quality");
    ESP_GOTO_ON_FALSE(json_jpeg_quality && cJSON_IsNumber(json_jpeg_quality), ESP_ERR_INVALID_ARG, 
                      camera_settings_handler_fail1, TAG, "missing or invalid jpeg_quality field");
    int jpeg_quality = json_jpeg_quality->valueint;

    /*获取resolution字段数据（可选字段，缺省表示不修改分辨率；取值为 framesize_t 枚举）*/
    cJSON *json_resolution = cJSON_GetObjectItem(json_root, "resolution");
    int resolution = -1;
    if (json_resolution) {
        ESP_GOTO_ON_FALSE(cJSON_IsNumber(json_resolution), ESP_ERR_INVALID_ARG,
                          camera_settings_handler_fail1, TAG, "invalid resolution field");
        resolution = json_resolution->valueint;
    }

    ESP_LOGI(TAG, "JSON parse success - index:%d, image_format:%d, jpeg_quality:%d, resolution:%d",
             index, image_format, jpeg_quality, resolution);
    cJSON_Delete(json_root);
    json_root = NULL;

    /*热重载分辨率（内部会重建驱动并重启推流）*/
    if(resolution >= 0 && app_camera_set_resolution((framesize_t)resolution) != ESP_OK){    
        ESP_LOGW(TAG, "failed to set camera resolution: %d", resolution);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "unsupported resolution");
        return ESP_ERR_INVALID_ARG;
    }

    if(set_camera_jpeg_quality(jpeg_quality) != ESP_OK){    /*热重载图像质量参数*/
        ESP_LOGW(TAG, "failed to set camera jpeg quality");
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "invalid jpeg_quality");
        return ESP_ERR_INVALID_ARG;
    }

    httpd_resp_sendstr(req, "OK");
    return ESP_OK;

camera_settings_handler_fail1:
    if (json_root) {
        cJSON_Delete(json_root);
    }
camera_settings_handler_fail0:
    if (ret == HTTPD_SOCK_ERR_TIMEOUT) {
        httpd_resp_send_408(req);
    } else {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON format");
    }
    if (content) {
        free(content);
    }
    return ret;
}

static esp_err_t capture_video_image(httpd_req_t *req, bool is_jpeg){
    esp_err_t ret;
    const char *type_str = is_jpeg ? "JPEG" : "binary";
    uint32_t SendData_length = 0;
    uint8_t * SendData = NULL;


    if (!is_jpeg || video.obj.frm_format == PIXFORMAT_JPEG) {
        /* RAW 分支 */
        if (xSemaphoreTake(video.Mutex_raw, portMAX_DELAY) != pdPASS) {
            return ESP_FAIL;
        }

        if (video.buffer == NULL) {
            /* 尚无可用帧 */
            xSemaphoreGive(video.Mutex_raw);        /* 无条件还锁 */
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no frame yet");
            return ESP_FAIL;

        }else{
            SendData_length  = video.buffer_size;
            SendData = malloc(SendData_length);
            if (SendData) memcpy(SendData, video.buffer, SendData_length);
            xSemaphoreGive(video.Mutex_raw);        /* 无条件还锁 */
        }        

    } else {
        /* JPEG 分支 */
        if (xSemaphoreTake(video.Mutex_encoder, portMAX_DELAY) != pdPASS) {
            return ESP_FAIL;
        }

        if(video.jpeg_out_buf == NULL){
            /* 尚无可用帧 */
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no frame yet");
            xSemaphoreGive(video.Mutex_encoder);        /* 无条件还锁 */
            return ESP_FAIL;

        }else{
            SendData_length  = video.jpeg_encoded_size;         /* 用编码后长度 */
            SendData = malloc(SendData_length);
            if (SendData) memcpy(SendData, video.jpeg_out_buf, SendData_length);            
        }

        xSemaphoreGive(video.Mutex_encoder);    /* 无条件还锁 */
    }

    if (!SendData) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "out of memory");
        return ESP_ERR_NO_MEM;                  /* 此时锁已还 */
    }

    /*结束本次响应发送*/
    ret = httpd_resp_send(req, (char *)SendData, SendData_length);

    free(SendData);                            /* 发送后统一释放 */

    ESP_LOGD(TAG, "send %s image%d size: %" PRIu32, type_str, video.index, SendData_length);

    return ret;

}

/*
 * @brief http服务器 "/stream" URL处理回调
*/
static void image_stream_task(void *arg);
esp_err_t image_stream_handler(httpd_req_t *req){
    char http_string[128];
    httpd_req_t *req_copy = NULL;
    ESP_LOGI(TAG, "image_stream_handler work");

    ESP_RETURN_ON_FALSE(snprintf(http_string, sizeof(http_string), "%" PRIu32, video.frame_rate) > 0,
                        ESP_FAIL, TAG, "failed to format framerate buffer");

    /* 响应头必须在 begin 之前设置，begin 会把它们拷贝到异步请求副本 */
    /*设置HTTP内容类型*/
    ESP_RETURN_ON_ERROR(httpd_resp_set_type(req, STREAM_CONTENT_TYPE), TAG, "failed to set content type");
    /*设置额外响应标头*/
    ESP_RETURN_ON_ERROR(httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*"), TAG, "failed to set access control allow origin");
    ESP_RETURN_ON_ERROR(httpd_resp_set_hdr(req, "X-Framerate", http_string), TAG, "failed to set x framerate");

    ESP_RETURN_ON_ERROR(httpd_req_async_handler_begin(req, &req_copy), TAG, "failed to begin async handler");   //启动异步请求

    if (xTaskCreate(image_stream_task, "image_stream", 4096, req_copy, 5, NULL) != pdPASS) {
        httpd_req_async_handler_complete(req_copy); //结束异步请求
        return ESP_FAIL;
    }
    return ESP_OK;
}

/*
 * @brief http服务器 "/api/capture_image" URL处理回调
*/
esp_err_t capture_image_handler(httpd_req_t *req){

    /*构造HTTP内容类型字符串*/
    char type_ptr[32];
    ESP_RETURN_ON_FALSE(snprintf(type_ptr, sizeof(type_ptr), "image/jpeg;name=image%d.jpg", video.index) > 0, ESP_FAIL, TAG, "failed to format buffer");
    /*设置HTTP内容类型*/
    ESP_RETURN_ON_ERROR(httpd_resp_set_type(req, type_ptr), TAG, "failed to set content type");

    return capture_video_image(req, true);
}

/*
 * @brief http服务器 "/api/capture_binary" URL处理回调
*/
esp_err_t capture_binary_handler(httpd_req_t *req){

    /*构造HTTP内容类型字符串*/
    char type_ptr[56];
    ESP_RETURN_ON_FALSE(snprintf(type_ptr, sizeof(type_ptr), "application/octet-stream;name=image_binary%d.bin", video.index) > 0, ESP_FAIL, TAG, "failed to format buffer");
    /*设置HTTP内容类型*/
    ESP_RETURN_ON_ERROR(httpd_resp_set_type(req, type_ptr), TAG, "failed to set content type");

    return capture_video_image(req, false);
}


/*---------------------------------------------HTTP-各URL标准请求方法 处理回调 end--------------------------------------------------*/

/*---------------------------------------------RTOS任务 begin--------------------------------------------------*/


/* 推流任务：在独立任务里跑，避免占用 httpd 单线程 */
static void image_stream_task(void *arg){
    ESP_LOGI(TAG, "image_stream_task work");
    httpd_req_t *req = (httpd_req_t *)arg;
    char http_string[128];
    uint8_t *jpeg_out_buf_local = (uint8_t *)heap_caps_malloc(video.jpeg_encoded_size, 
                                                              MALLOC_CAP_SPIRAM);  /*动态分配空间用于存放图像数据副本*/
    uint32_t jpeg_out_buf_len_local = video.jpeg_encoded_size;      /*存放图像数据副本空间长度*/
    if (!jpeg_out_buf_local && jpeg_out_buf_len_local > 0) {  //内存分配失败 (排除分配长度在初始时短暂为0的特殊情况)
        ESP_LOGE(TAG, "no enough heap mem for malloc on image_stream_task");
        httpd_req_async_handler_complete(req); 
        return; 
    }

    while (1) {
        /*外接下达 关闭Camera_task 通知，后续不会再有新的消费帧生产，推流任务收到后自行退出*/
        if(Camera_TASK_CloseNotify_flag) break; 

        int64_t t0 = esp_timer_get_time();
        int hlen;
        struct timespec ts;
        uint32_t jpeg_encoded_size_local = 0;

        /* 阻塞等待信号量 */
        if (xSemaphoreTake(video.Sem_FrameAvailable, pdMS_TO_TICKS(5000)) != pdTRUE) {
            ESP_LOGW(TAG, "stream exit: wait frame timeout (5s)");
            break;
        }
        int64_t t1 = esp_timer_get_time();               /* t1-t0 = 等新帧耗时 */

        /*分块发送一次响应，允许后续继续填充发送（now:发送分隔符隔离上下文）*/
        if (httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY)) != ESP_OK) {
            ESP_LOGW(TAG, "stream exit: send boundary fail");
            break;
        }
        //获取时间戳
        if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
            ESP_LOGW(TAG, "stream exit: clock_gettime fail");
            break;
        }

        //获取锁，拷贝JPEG编码器输出帧数据并备份到本地待用
        if (xSemaphoreTake(video.Mutex_encoder, portMAX_DELAY) != pdPASS) {
            ESP_LOGW(TAG, "stream exit: take encoder mutex fail");
            break;
        }

        if(video.jpeg_out_buf){
            jpeg_encoded_size_local = video.jpeg_encoded_size;
            /*本地存放图像数据副本空间长度 小于 JPEG编码器输出帧数据长度，需要扩容*/
            if(jpeg_out_buf_len_local < jpeg_encoded_size_local){
                uint8_t * temp = (uint8_t *)heap_caps_realloc(jpeg_out_buf_local, jpeg_encoded_size_local, MALLOC_CAP_SPIRAM);
                if(temp){   /*若扩容失败，则保留原地址并取消本帧后续转存发送*/
                    jpeg_out_buf_local = temp;
                    jpeg_out_buf_len_local = jpeg_encoded_size_local;
                }else{
                    ESP_LOGE(TAG, "no enough heap mem for realloc on image_stream_task");
                    xSemaphoreGive(video.Mutex_encoder);
                    continue;
                }
                
            }
            memcpy(jpeg_out_buf_local, video.jpeg_out_buf, jpeg_encoded_size_local);
            xSemaphoreGive(video.Mutex_encoder);

        }else{
            xSemaphoreGive(video.Mutex_encoder);
            continue;
        }
        

        //填写http分块响应头
        if ((hlen = snprintf(http_string, sizeof(http_string), STREAM_PART,
                            jpeg_encoded_size_local, ts.tv_sec, ts.tv_nsec)) <= 0) {
            ESP_LOGW(TAG, "stream exit: snprintf header fail");
            break;
        }
        /*分块发送一次响应，允许后续继续填充发送（now:发送http分块响应头）*/
        if (httpd_resp_send_chunk(req, http_string, hlen) != ESP_OK) {
            ESP_LOGW(TAG, "stream exit: send part header fail");
            break;
        }

        int64_t t2 = esp_timer_get_time();               /* 发 JPEG 数据前 */
        /*分块发送一次响应，允许后续继续填充发送（now:发送一帧JPEG图像数据）*/
        esp_err_t send_ret = httpd_resp_send_chunk(req, (char *)jpeg_out_buf_local, jpeg_encoded_size_local);
        if (send_ret != ESP_OK) {

            ESP_LOGW(TAG, "stream send fail: 0x%x, free_heap=%u min_free=%u",
                    send_ret, (unsigned)esp_get_free_heap_size(),
                    (unsigned)esp_get_minimum_free_heap_size());
            break;
        }
        int64_t t3 = esp_timer_get_time();               /* t3-t2 = 发 JPEG 耗时 */

        if ((t1 - t0) > 20000 || (t3 - t2) > 100000) {
            ESP_LOGW(TAG, "wait_frame=%lldus  send_boundary+hdr=%lldus  send_jpeg=%lldus  size=%"PRIu32,
                 t1 - t0, t2 - t1, t3 - t2, jpeg_encoded_size_local);
        }

    }

    heap_caps_free(jpeg_out_buf_local);
    httpd_resp_sendstr_chunk(req, NULL);
    httpd_req_async_handler_complete(req);
    vTaskDelete(NULL);
}


/*
 * @brief 摄像头视频流图像帧数据处理回调
 * @param StreamData 单帧图像数据
 * @note 该函数在Camera_task被自行调用，用户可自行实现内部细节
*/
static void Camera_StreamData_handler(camera_fb_t *StreamData){
    static int64_t  s_last_us = 0;  /*上一次记录帧率的系统时间*/
    esp_err_t ret = ESP_OK;

    video.width = StreamData->width;
    video.height = StreamData->height;
    video.s_frame_counter ++;

    /* 实测帧率：生产帧数计数差 ÷ 时间差（1s） */
    int64_t now_us = esp_timer_get_time();
    uint64_t time_diff_us = now_us - s_last_us;
    if (s_last_us != 0) {
        if(time_diff_us >= 1000000ULL){ /*每秒计算1次帧率*/
            video.frame_rate = (uint32_t)((uint64_t)video.s_frame_counter * 1000000ULL / time_diff_us);
            ESP_LOGI(TAG, "measured_fps:%" PRIu32 " total count:%" PRIu32" time(us):%" PRIu64 "", 
                    video.frame_rate, video.s_frame_counter, time_diff_us);      
            s_last_us = now_us;   
            video.s_frame_counter = 0;       
        }

    }else{
        s_last_us = now_us;
    } 

    /*持锁拷贝 原始图像帧数据 至 video.buffer*/
    if(xSemaphoreTake(video.Mutex_raw, portMAX_DELAY) != pdPASS){
        ESP_LOGE(TAG, "failed to take Mutex_raw");
        return;
    }
    video.buffer = StreamData->buf;
    video.buffer_size = StreamData->len;

    xSemaphoreGive(video.Mutex_raw);

    /*如果采集到的原始图像格式不是JPEG，则进行JPEG编码，输出到jpeg_out_buf*/
    if (StreamData->format != PIXFORMAT_JPEG) {

        int q = video.obj.jpeg_quality;
        q = (q < 0) ? 0 : ((q > 100) ? 100 : q);
        uint8_t jpg_q = (uint8_t)((q == 0) ? 1 : q);   // 0→1(最小), 100→100(最大)；数值越小输出越小

        /*先在锁外完成本帧编码到全新缓冲区；锁内只做指针交换。
          避免长时间持有 Mutex_encoder 阻塞 HTTP 推流任务拷贝上一帧 JPEG。*/
        size_t jpeg_len = 0;
        uint8_t *new_jpeg = NULL;
        if (!frame2jpg(StreamData, jpg_q, &new_jpeg, &jpeg_len)){
            ESP_LOGE(TAG, "JPEG compression failed");
            new_jpeg = NULL;
            jpeg_len = 0;
        }

        /*持锁交换 jpeg_out_buf 指针（微秒级，不阻塞消费端）*/
        if(xSemaphoreTake(video.Mutex_encoder, portMAX_DELAY) != pdPASS){
            if (new_jpeg) free(new_jpeg);
            ESP_LOGE(TAG, "failed to take Mutex_encoder");
            return;
        }
        uint8_t *old_jpeg = video.jpeg_out_buf;
        video.jpeg_out_buf = new_jpeg;
        video.jpeg_encoded_size = (uint32_t)jpeg_len;
        xSemaphoreGive(video.Mutex_encoder);

        if (old_jpeg) free(old_jpeg);    /*释放上一帧JPEG编码数据的动态内存（锁外）*/

    }else{

        /*持锁拷贝 JPEG编码帧数据 至 video.jpeg_out_buf*/
        if(xSemaphoreTake(video.Mutex_encoder, portMAX_DELAY) != pdPASS){
            ESP_LOGE(TAG, "failed to take Mutex_encoder");
            return;
        }

        video.jpeg_out_buf = StreamData->buf;
        video.jpeg_encoded_size = StreamData->len;

        xSemaphoreGive(video.Mutex_encoder);        
    }

    const uint8_t *bridge_jpeg = video.jpeg_out_buf;
    const uint32_t bridge_jpeg_len = video.jpeg_encoded_size;
    micro_ros_camera_bridge_submit(StreamData->format, video.buffer, video.buffer_size,
                                   bridge_jpeg, bridge_jpeg_len, video.width, video.height);

    /*释放信号量，通知其他任务有新图像帧可供消费*/
    xSemaphoreGive(video.Sem_FrameAvailable);
}

/*
 * @brief 摄像头视频流捕获处理任务
*/
static void Camera_task(void *arg){
    Camera_TASK_info * param = (Camera_TASK_info *)arg;

    while(1){
        /*外接下达 关闭Camera_task 通知，任务收到后自行退出*/
        if(Camera_TASK_CloseNotify_flag) goto Camera_TASK_exit;

        /*测试用*/
        #if(Debug_flag == 1)
            static uint32_t log_cnt = 0;
            UBaseType_t high_water = uxTaskGetStackHighWaterMark(NULL);
            if (++log_cnt % 100 == 0 || high_water < 200) {      
                ESP_LOGI(TAG, "stack high water mark: %u bytes", high_water);
            }

        #endif

        /*获取一帧新的原始图像帧*/
        camera_fb_t *buf = esp_camera_fb_get();
        if (buf == NULL){
            goto Camera_TASK_exit;
        }

        /*视频流图像帧数据处理回调（内部已完成JPEG编码，编码结果在 video.jpeg_out_buf）*/
        Camera_StreamData_handler(buf);

        /*乒乓：归还“上一块”缓冲区，把“当前块”保留为下一轮的last_buf。
          保留当前块的原因：capture_binary_handler 直接读 video.buffer 里的原始RGB565数据，
          必须保证 video.buffer 指向的缓冲区在被读走前不被归还底层（否则后续底层DMA会覆盖它，
          导致读到的原始数据被撕裂）。
          Camera_StreamData_handler 会先取 Mutex_raw，因此若读原始数据的请求正持锁拷贝，
          Camera_task 会阻塞在 Mutex_raw 上，从而推迟下方对 last_buf 的 归还，保证拷贝安全。*/
        if(param->has_last){
            esp_camera_fb_return(param->last_buf);
        }

        /*当前帧成为下一轮的“上一帧”*/
        param->last_buf = buf;
        param->has_last = true;

        /*主动让出 CPU：传感器出帧(30fps)快于本任务的编码消费(约10fps)，esp_camera_fb_get()
          总能立刻拿到已缓存的帧、几乎从不阻塞；而本任务优先级(10)远高于 IDLE(0)，于是该核
          长期没有空闲时间，IDLE 无法喂任务看门狗（日志：IDLE1 (CPU 1) did not reset）。
          每 500ms 让出 1 个 tick，开销可忽略，保证 IDLE 与低优先级任务(如心跳)能被调度。*/
        static int64_t s_last_yield_us = 0;
        int64_t now_yield_us = esp_timer_get_time();
        if (now_yield_us - s_last_yield_us > 500000) {
            s_last_yield_us = now_yield_us;
            vTaskDelay(1);
        }

    }

Camera_TASK_exit:

    /*归还（已保存的上一帧的）原始图像帧缓冲区，video.buffer将指向无效地址，在此处先提前清空，
      避免在彻底重置video前，该资源被HTTP客户端请求（需要先获取Mutex_raw锁再清空）*/
    if (xSemaphoreTake(video.Mutex_raw, portMAX_DELAY) != pdPASS) {
        ESP_LOGE(TAG, "failed to take Mutex_raw");
    }else{
        if(param->has_last){
            param->has_last = false;
            esp_camera_fb_return(param->last_buf);
        }
        video.buffer = NULL;
        xSemaphoreGive(video.Mutex_raw);        /* 无条件还锁 */        
    }

    
    /*归还（已保存的上一帧的）JPEG编码图像帧缓冲区，video.buffer将指向无效地址，在此处先提前清空，
      避免在彻底重置video前，该资源被HTTP客户端请求（需要先获取Mutex_encoder锁再清空）*/
    if(xSemaphoreTake(video.Mutex_encoder, portMAX_DELAY) != pdPASS){
        ESP_LOGE(TAG, "failed to take Mutex_encoder");
    }

    if(video.jpeg_out_buf && video.obj.frm_format != PIXFORMAT_JPEG){     /*释放上一帧JPEG编码数据的动态内存*/
        free(video.jpeg_out_buf); 
        video.jpeg_out_buf = NULL;
    }   

    xSemaphoreGive(video.Mutex_encoder);

    Camera_TASK_alive_flag = false;
    vTaskDelete(NULL);
}


/*---------------------------------------------RTOS任务 end--------------------------------------------------*/

/*
 * @brief 开始捕获视频流
*/
static esp_err_t camera_stream_start(){
    /*调用者需已持有 xMutex_camera_reconfig*/
    if (Camera_TASK_alive_flag) {   /*任务已在运行，无需重复创建*/
        return ESP_OK;
    }
    if (xTaskCreate(Camera_task, "Camera_task", 1024 * 4, &info, 10, &info.xHandle) != pdPASS) {
        return ESP_FAIL;
    }
    Camera_TASK_alive_flag = true;
    return ESP_OK;
}

esp_err_t camera_capture_stream_by_format(){
    esp_err_t ret;

    /*与“切换分辨率（重建驱动）”互斥，避免在驱动重配期间又拉起一个新的采集任务*/
    if (xMutex_camera_reconfig && xSemaphoreTake(xMutex_camera_reconfig, portMAX_DELAY) != pdPASS) {
        return ESP_FAIL;
    }

    ret = camera_stream_start();

    if (xMutex_camera_reconfig) xSemaphoreGive(xMutex_camera_reconfig);
    return ret;
}

/*
 * @brief 停止捕获视频流
*/
esp_err_t camera_capture_stream_stop(){
    /* 只在任务还活着时才杀它（不强杀，下达任务关闭通知等待任务自行退出）*/
    if(Camera_TASK_alive_flag)  Camera_TASK_CloseNotify_flag = true;

    return ESP_OK;
}

/*
 * @brief 摄像头模块硬件初始化
*/
esp_err_t register_camera(const pixformat_t pixel_fromat,
                        const framesize_t frame_size,
                        const uint8_t fb_count,
                        const QueueHandle_t frame_o){

    ESP_LOGI(TAG, "Camera module is %s", CAMERA_MODULE_NAME);

    #if CONFIG_CAMERA_MODULE_ESP_EYE || CONFIG_CAMERA_MODULE_ESP32_CAM_BOARD
        /* IO13, IO14 is designed for JTAG by default,
        * to use it as generalized input,
        * firstly declair it as pullup input */
        gpio_config_t conf;
        conf.mode = GPIO_MODE_INPUT;
        conf.pull_up_en = GPIO_PULLUP_ENABLE;
        conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
        conf.intr_type = GPIO_INTR_DISABLE;
        conf.pin_bit_mask = 1LL << 13;
        gpio_config(&conf);
        conf.pin_bit_mask = 1LL << 14;
        gpio_config(&conf);
    #endif

    camera_config_t camera_config = {
        .pin_pwdn  = CAMERA_PIN_PWDN,
        .pin_reset = CAMERA_PIN_RESET,
        .pin_xclk = CAMERA_PIN_XCLK,
        .pin_sccb_sda = CAMERA_PIN_SIOD,
        .pin_sccb_scl = CAMERA_PIN_SIOC,

        .pin_d7 = CAMERA_PIN_D7,
        .pin_d6 = CAMERA_PIN_D6,
        .pin_d5 = CAMERA_PIN_D5,
        .pin_d4 = CAMERA_PIN_D4,
        .pin_d3 = CAMERA_PIN_D3,
        .pin_d2 = CAMERA_PIN_D2,
        .pin_d1 = CAMERA_PIN_D1,
        .pin_d0 = CAMERA_PIN_D0,
        .pin_vsync = CAMERA_PIN_VSYNC,
        .pin_href = CAMERA_PIN_HREF,
        .pin_pclk = CAMERA_PIN_PCLK,

        .xclk_freq_hz = XCLK_FREQ_HZ,
        .ledc_timer = LEDC_TIMER_0,
        .ledc_channel = LEDC_CHANNEL_0,

        .pixel_format = pixel_fromat,//YUV422,GRAYSCALE,RGB565,JPEG
        /*
        * The JPEG frame buffer size can be set independently of frame_size, for
        * example:
        *
        *     .frame_size = FRAMESIZE_UXGA,
        *     .jpeg_buffer_size = 128 * 1024,
        *
        * Set jpeg_buffer_size to 0 to use the default size derived from frame_size or
        * CONFIG_CAMERA_JPEG_MODE_FRAME_SIZE.
        */
        .frame_size = frame_size,//QQVGA-UXGA, For ESP32, do not use sizes above QVGA when not JPEG. The performance of the ESP32-S series has improved a lot, but JPEG mode always gives better frame rates.
        .jpeg_buffer_size = 0,//Set to a custom size in bytes for JPEG mode, or 0 to use the default size

        .jpeg_quality = EXAMPLE_JPEG_ENC_QUALITY, //0-100, higher means higher quality (only used by sensors with hardware JPEG)
        .fb_count = fb_count, //When jpeg mode is used, if fb_count more than one, the driver will work in continuous mode.
        .fb_location = CAMERA_FB_IN_PSRAM,
        .grab_mode = CAMERA_GRAB_LATEST,//CAMERA_GRAB_LATEST. Sets when buffers should be filled
    };

    // camera init
    esp_err_t err = esp_camera_init(&camera_config);
    if (err != ESP_OK){
        ESP_LOGE(TAG, "Camera init failed with error 0x%x", err);
        return err;
    }

    sensor_t *s = esp_camera_sensor_get();
    if (s->id.PID == OV3660_PID || s->id.PID == OV2640_PID) {
        s->set_vflip(s, 1); //flip it back    
    } else if (s->id.PID == GC0308_PID) {
        s->set_hmirror(s, 0);
    } else if (s->id.PID == GC032A_PID) {
        s->set_vflip(s, 1);
    }
    
    //initial sensors are flipped vertically and colors are a bit saturated
    if (s->id.PID == OV3660_PID){
        s->set_brightness(s, 1);  //up the blightness just a bit
        s->set_saturation(s, -2); //lower the saturation
    }

    if(s->id.PID == GC2145_PID){

        // Vertical flip, method 1 / 垂直翻转，方法 1
        // s->set_reg(s, 0xfe, 0xFF, 0);
        // s->set_reg(s, 0x17, 0x03, 2);



        // // Horizontal mirror / 水平镜像
        // s->set_reg(s, 0xfe, 0xFF, 0);
        // s->set_reg(s, 0x17, 0x03, 1);



        // // Vertical flip plus horizontal mirror / 垂直翻转并水平镜像
        // s->set_reg(s, 0xfe, 0xFF, 0);
        // s->set_reg(s, 0x17, 0x03, 3);



        // Method 2; verify this approach before use / 方法 2；使用前请先验证
        //s->set_vflip(s, 1); //垂直反转  

        // A delay may be needed between these operations / 这些操作之间可能需要延时
        // s->set_hmirror(s, 1); //水平镜像


        // Configure GC2145 initialization using its datasheet and demo as references / 参考 GC2145 芯片手册和示例配置传感器
        // Internal AWB and AE are enabled by default; avoid the sensor register 0x42 write that causes errors / 默认启用内部 AWB 和 AE；不要写入会导致异常的传感器寄存器 0x42

    }

    xQueueFrameO = frame_o;
    return ESP_OK;
}


/*---------------------------------------------向外部开放函数接口 begin--------------------------------------------------*/

/*设置输出JPEG图像压缩质量接口*/
esp_err_t set_camera_jpeg_quality(int quality){
    static bool hardware_support_flag = true;
    if(!(0<= quality && quality <= 100)) return ESP_ERR_INVALID_ARG;  
    int quality_reset = quality;

    if(Camera_TASK_alive_flag){
        sensor_t *s = esp_camera_sensor_get();

        if (s && s->set_quality && hardware_support_flag){
            /*若摄像头模组不支持该操作，返回值为-1，后续将不再调用该接口*/
            if(s->set_quality(s, quality_reset) == -1) hardware_support_flag = false;
            s->status.quality = quality_reset;
        }

    }else{
        ESP_LOGW(TAG, "cam is not alive, do nothing...");
    }

    video.obj.jpeg_quality = quality_reset;
    return ESP_OK;
}

/*读取输出JPEG图像压缩质量接口*/
int get_camera_jpeg_quality(){
    return video.obj.jpeg_quality;    
}

/*
 * @brief 把 framesize 映射为宽高
 * @note  仅用于首帧到达前给出一个合理的分辨率，供 /api/get_camera_info 使用；
 *        首帧到达后会被 Camera_StreamData_handler 里实测的宽高覆盖
*/
static void framesize_to_wh(framesize_t frame_size, uint32_t *width, uint32_t *height){
    switch (frame_size) {
        case FRAMESIZE_QQVGA: *width = 160; *height = 120; break;
        case FRAMESIZE_QVGA: *width = 320; *height = 240; break;
        case FRAMESIZE_CIF:  *width = 400; *height = 296; break;
        case FRAMESIZE_HVGA: *width = 480; *height = 320; break;
        case FRAMESIZE_VGA:  *width = 640; *height = 480; break;
        case FRAMESIZE_SVGA: *width = 800; *height = 600; break;
        default:             *width = 0;   *height = 0;   break;
    }
}

/*
 * @brief 等待 Camera_task 自行退出
 * @note  重建驱动前必须确认采集任务已退出，否则它会持有（即将被释放的）帧缓冲区
*/
static bool wait_camera_task_stop(TickType_t timeout){
    TickType_t start = xTaskGetTickCount();
    while (Camera_TASK_alive_flag) {
        if ((xTaskGetTickCount() - start) > timeout) return false;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return true;
}

/**
 * @brief Set the camera resolution (six supported sizes) / 设置摄像头分辨率（仅支持保留的 6 种分辨率）
 * @param frame_size Target resolution (QQVGA, QVGA, CIF, HVGA, VGA, or SVGA) / 目标分辨率（仅限QQVGA、 QVGA、CIF、HVGA、VGA 或 SVGA）
 * @return esp_err_t ESP_OK on success; another error code on failure / 成功时返回 ESP_OK，失败时返回其他错误码
 */
esp_err_t app_camera_set_resolution(framesize_t frame_size){
    if (frame_size != FRAMESIZE_QQVGA &&
        frame_size != FRAMESIZE_QVGA &&
        frame_size != FRAMESIZE_CIF  &&
        frame_size != FRAMESIZE_HVGA &&
        frame_size != FRAMESIZE_VGA  &&
        frame_size != FRAMESIZE_SVGA) {         /*传参不合法*/
        ESP_LOGE(TAG, "Unsupported framesize: %d. Only 160x120(QQVGA), 320x240(QVGA), 400x296(CIF), 480x320(HVGA), 640x480(VGA), 800x600(SVGA) are supported.", (int)frame_size);
        return ESP_ERR_INVALID_ARG;
    }
    if (!esp_camera_sensor_get()) {
        ESP_LOGE(TAG, "Sensor not found");
        return ESP_FAIL;
    }
    if (frame_size == g_camera_framesize) {     /*新分辨率与当前分辨率一致*/
        ESP_LOGI(TAG, "Camera resolution is already %d, nothing to do", (int)frame_size);
        return ESP_OK;
    }

    /*
     * 驱动的 DMA 描述符与帧缓冲区尺寸是在 esp_camera_init 时按当时的分辨率算定的，
     * 只调用 sensor->set_framesize 会让传感器输出与缓冲区不匹配（放大溢出、缩小丢帧），
     * 因此这里必须 停流 -> 释放旧驱动 -> 按新分辨率重新初始化 -> 恢复推流。
     * 同时与 camera_capture_stream_by_format 互斥，防止主任务的看门狗在窗口期内拉起新任务。
    */
    if (xMutex_camera_reconfig && xSemaphoreTake(xMutex_camera_reconfig, portMAX_DELAY) != pdPASS) {
        return ESP_FAIL;
    }

    //暂存当前分辨率，并确认是否摄像头以及开始工作
    framesize_t old_framesize = g_camera_framesize;
    bool was_streaming = Camera_TASK_alive_flag;

    //摄像头已在工作，先停流，关闭Camera_TASK
    if (was_streaming) {
        camera_capture_stream_stop();
        if (!wait_camera_task_stop(pdMS_TO_TICKS(5000))) {
            ESP_LOGE(TAG, "Camera_task did not stop in time, resolution change aborted");
            if (xMutex_camera_reconfig) xSemaphoreGive(xMutex_camera_reconfig);  //停流失败，还锁
            return ESP_ERR_TIMEOUT;
        }
    }

    esp_camera_deinit();   /*esp_camera_init 不支持重复调用，先释放旧配置（含 DMA 与帧缓冲区）*/
    /*按新的分辨率参数重新初始化摄像头硬件*/
    esp_err_t ret = register_camera(g_camera_pixformat, frame_size, CAMERA_DEFAULT_FB_COUNT, xQueueFrameO);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "re-init camera at %d failed: %s", (int)frame_size, esp_err_to_name(ret));
        /*按新参数初始化失败，回滚到原分辨率，尽量让推流恢复*/
        esp_camera_deinit();    
        if (register_camera(g_camera_pixformat, old_framesize, CAMERA_DEFAULT_FB_COUNT, xQueueFrameO) == ESP_OK && was_streaming) {
            Camera_TASK_CloseNotify_flag = false;
            if (camera_stream_start() != ESP_OK) {
                ESP_LOGE(TAG, "failed to restart camera stream after rollback");
            }
        }
        if (xMutex_camera_reconfig) xSemaphoreGive(xMutex_camera_reconfig); //新分辨率加载失败，还锁
        return ret;
    }

    g_camera_framesize = frame_size;
    video.obj.frmsize = frame_size;
    /*先按目标分辨率同步宽高，首帧到达后会被实测帧尺寸覆盖*/
    framesize_to_wh(frame_size, &video.width, &video.height);

    if (was_streaming) {
        Camera_TASK_CloseNotify_flag = false;   /*清除停流标志，否则新任务启动后会立刻退出*/
        if (camera_stream_start() != ESP_OK) {
            ESP_LOGE(TAG, "failed to restart camera stream");
            if (xMutex_camera_reconfig) xSemaphoreGive(xMutex_camera_reconfig);  //开启视频流失败，还锁
            return ESP_FAIL;
        }
    }

    if (xMutex_camera_reconfig) xSemaphoreGive(xMutex_camera_reconfig); //新分辨率加载成功，还锁
    ESP_LOGI(TAG, "Camera resolution changed to %d", (int)frame_size);
    return ESP_OK;
}

/**
 * @brief Get the current camera resolution / 获取当前摄像头分辨率
 */
framesize_t app_camera_get_resolution(void){
    return g_camera_framesize;
}

/**
 * @brief camera初始化函数
 * @return -1 摄像头硬件初始化时发生错误
 *         -2 摄像头工作时发生错误
 *         0  执行成功
 */
int camera_init(){
    esp_err_t ret = ESP_OK;

    xMutex_camera_reconfig = xSemaphoreCreateMutex();
    if (!xMutex_camera_reconfig) {
        ESP_LOGE(TAG, "failed to create camera reconfig mutex");
        return -2;
    }

    /*初始化摄像头设备*/
    if(register_camera(g_camera_pixformat, g_camera_framesize,
                    CAMERA_DEFAULT_FB_COUNT, NULL) != ESP_OK)   return -1;

    video.obj.frm_format = g_camera_pixformat;
    video.obj.frmsize = g_camera_framesize;   
    video.frame_rate = 1;   /*默认为一个最低兜底值，后续开始推流后会持续刷新*/
    framesize_to_wh(g_camera_framesize, &video.width, &video.height);   /*首帧到达前先给出宽高，避免 /api/get_camera_info 返回 0x0*/
    video.support_control_jpeg_quality = 1;
    video.obj.jpeg_quality = EXAMPLE_JPEG_ENC_QUALITY;

    video.Mutex_encoder = xSemaphoreCreateMutex();
    ESP_GOTO_ON_FALSE(video.Mutex_encoder, ESP_ERR_NO_MEM, fail1, TAG, "failed to create Mutex_encoder");
    video.Mutex_raw = xSemaphoreCreateMutex();
    ESP_GOTO_ON_FALSE(video.Mutex_raw, ESP_ERR_NO_MEM, fail2, TAG, "failed to create Mutex_raw");
    video.Sem_FrameAvailable = xSemaphoreCreateBinary();
    ESP_GOTO_ON_FALSE(video.Sem_FrameAvailable, ESP_ERR_NO_MEM, fail3, TAG, "failed to create Sem_FrameAvailable");

    if(camera_capture_stream_by_format() != ESP_OK) goto fail4;       /*开始捕获视频流*/

    ops2.set_jpeg_quality = set_camera_jpeg_quality;                  /*绑定全局回调*/
    ops2.get_jpeg_quality = get_camera_jpeg_quality;

    return 0;

fail4: 
    vSemaphoreDelete(video.Sem_FrameAvailable); 
    video.Sem_FrameAvailable = NULL;
fail3:
    vSemaphoreDelete(video.Mutex_raw);
    video.Mutex_raw = NULL;
fail2:
    vSemaphoreDelete(video.Mutex_encoder);
    video.Mutex_encoder = NULL;
fail1:
    return -2;
}

/**
 * @brief camera重启函数
 * @return -1 摄像头硬件初始化时发生错误
 *         0  执行成功
 * @note 本函数调用前必须保证已初始化camera
 */
int camera_reset(){
    Camera_TASK_CloseNotify_flag = false;

    if(camera_capture_stream_by_format() != ESP_OK){       /*开始捕获视频流*/
        ESP_LOGE(TAG, "camera_reset fail");
        return -1;
    }
    return 0;
}


/*---------------------------------------------向外部开放函数接口 end--------------------------------------------------*/


