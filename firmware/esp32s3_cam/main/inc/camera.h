#ifndef _camera_h_
#define _camera_h_

#include "esp_http_server.h"   /* httpd_req_t */
#include "esp_camera.h"
#include "hiwonder_camera.h"
#include "global.h"           

/*帧参数结构体*/
typedef struct _frame_info{
    framesize_t frmsize;               /*分辨率*/
    pixformat_t frm_format;            /*像素格式（代号）*/
    uint8_t jpeg_quality;              /*JPEG图像质量*/
}frame_info;

/**
 * @brief Web cam control structure
 */
typedef struct web_cam_video {
    uint8_t index;                            /*编号，从0开始，一般用于该类型的数组，单变量默认0*/

    uint8_t *jpeg_out_buf;                    /*图像编码器输出缓冲区*/
    uint32_t jpeg_encoded_size;               /*图像编码器输出缓冲区 当前有效数据长度*/

    frame_info obj;                           /*帧参数结构体对象*/

    uint8_t *buffer;                          /*此数组指针指向存放当前消费帧的缓冲区*/
    uint32_t buffer_size;                     /*当前消费帧的缓冲区的长度*/

    uint32_t width;                           /*分辨率-宽度*/
    uint32_t height;                          /*分辨率-高度*/

    uint32_t frame_rate;                      /*帧率（FPS）*/
    uint32_t s_frame_counter;                 /* 累计采集帧数（实测帧率用） */

    SemaphoreHandle_t Mutex_encoder;          /*JPEG编码器缓冲区保护 互斥锁*/
    SemaphoreHandle_t Mutex_raw;              /*原始图像帧缓冲区保护 互斥锁*/
    SemaphoreHandle_t Sem_FrameAvailable;     /*新图像帧可消费 信号量*/

    uint32_t support_control_jpeg_quality   : 1;    /*配置“JPEG图像质量压缩百分比”标志位*/

} web_cam_video_t;

/*Camera_TASK任务参数结构体*/
typedef struct _Camera_TASK_info{
    TaskHandle_t xHandle;                /*任务句柄*/
    camera_fb_t *last_buf;                /*上一帧信息（乒乓回队用）*/
    bool has_last;                       /*last_buf是否有效（首帧前为false）*/
}Camera_TASK_info;


/*
 * @brief http服务器 "/api/get_camera_info" URL处理回调
*/
esp_err_t camera_info_handler(httpd_req_t *req);

/*
 * @brief http服务器 "/api/set_camera_config" URL处理回调
*/
esp_err_t camera_settings_handler(httpd_req_t *req);

/*
 * @brief http服务器 "/stream" URL处理回调
*/
esp_err_t image_stream_handler(httpd_req_t *req);

/*
 * @brief http服务器 "/api/capture_image" URL处理回调
*/
esp_err_t capture_image_handler(httpd_req_t *req);

/*
 * @brief http服务器 "/api/capture_binary" URL处理回调
*/
esp_err_t capture_binary_handler(httpd_req_t *req);


/*
 * @brief 开始捕获视频流
*/
esp_err_t camera_capture_stream_by_format();

/*
 * @brief 停止捕获视频流
*/
esp_err_t camera_capture_stream_stop();

/*
 * @brief 摄像头模块硬件初始化
*/
esp_err_t register_camera(const pixformat_t pixel_fromat,
                          const framesize_t frame_size,
                          const uint8_t fb_count,
                          const QueueHandle_t frame_o);

/*
 * @brief 设置输出JPEG图像压缩质量接口
*/
esp_err_t set_camera_jpeg_quality(int quality);

/*
 * @brief 读取输出JPEG图像压缩质量接口
 */
int get_camera_jpeg_quality();

/*
 * @brief 设置输出图像分辨率接口
 * @param frame_size  Camera resolution configuration (six supported sizes) / 摄像头分辨率配置（保留 6 种支持的分辨率）:
   - FRAMESIZE_QQVGA (160x120, lowest resolution; maximum frame rate) / 最低分辨率，帧率最高
   - FRAMESIZE_QVGA (320x240, standard 4:3; recommended for high frame rates) / 标准 4:3 画面，适合高帧率，默认推荐
   - FRAMESIZE_CIF (400x296, wide view with smooth motion) / 宽幅画面，运动更流畅
   - FRAMESIZE_HVGA (480x320, enhanced image quality and wider view) / 画质更细腻，视野更广
   - FRAMESIZE_VGA (640x480, high definition with rich detail) / 高清画面，细节丰富
   - FRAMESIZE_SVGA (800x600, maximum detail for high-resolution streaming) / 细节最丰富，适合高分辨率图传
 * @note 分辨率变化时会 停止推流 -> 释放并重建摄像头驱动 -> 恢复推流（驱动缓冲区按分辨率分配，无法热切换），
 *       期间画面会短暂中断，耗时约数百毫秒；分辨率不变时直接返回 ESP_OK。
 *       Resolution change stops the stream and re-initializes the camera driver (buffers are sized at init),
 *       so the live stream is briefly interrupted.
*/
esp_err_t app_camera_set_resolution(framesize_t frame_size);

/*
 * @brief 获取输出图像分辨率接口
*/
framesize_t app_camera_get_resolution(void);


/**
 * @brief camera初始化函数
 * @return -1 摄像头硬件初始化时发生错误
 *         -2 摄像头工作时发生错误
 *         0  执行成功
 */
int camera_init();

/**
 * @brief camera重启函数
 * @return -1 摄像头硬件初始化时发生错误
 *         0  执行成功
 * @note 本函数调用前必须保证已初始化camera
 */
int camera_reset();

#endif