#ifndef _h264_encoder_h_
#define _h264_encoder_h_

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * H.264 硬件编码器模块（独立于 esp_video 的 V4L2 封装）。
 *
 * 设计动机：
 *   esp_video 的 /dev/video11 H.264 设备只是把输入的 V4L2_PIX_FMT_YUV420 假标成
 *   ESP_H264_RAW_FMT_O_UYY_E_VYY 后透传，不做任何像素格式转换，且丢弃 frame_type。
 *   而本工程相机经 MIPI 输出的是 RGB565，ESP32-P4 v1.3（rev < 3.0）硬件编码器
 *   仅接受 O_UYY_E_VYY 输入。因此绕开 esp_video，直接调用 esp_h264 底层 API，
 *   并在此处完成 RGB565 -> O_UYY_E_VYY 的软件转换。
 *
 * 说明：
 *   - 硬件编码器要求宽高 16 对齐（内部自动对齐，多余像素补黑）。
 *   - 本模块对 process 调用做了互斥保护，可在单任务（如 Camera_task）中逐帧调用。
 *   - process 返回的码流指针在下一次 process 或 deinit 之前有效（内部复用输出缓冲）。
 */

/**
 * @brief H.264 硬件编码器句柄（不透明指针）
 */
typedef struct h264_encoder *h264_encoder_handle_t;

/**
 * @brief H.264 硬件编码器配置
 */
typedef struct {
    uint16_t width;      /*!< 原始图像宽度，内部会 16 对齐 */
    uint16_t height;     /*!< 原始图像高度，内部会 16 对齐 */
    uint8_t  fps;        /*!< 帧率，写入 SPS（1~255），0 表示使用默认 30 */
    uint8_t  gop;        /*!< GOP 周期，通常取 fps（1~255），0 表示使用 fps 值 */
    uint32_t bitrate;    /*!< 目标码率（bps），0 表示使用默认 width*height*2 */
    uint8_t  qp_min;     /*!< 最小 QP [0,51]，0 表示使用默认 15 */
    uint8_t  qp_max;     /*!< 最大 QP [0,51]，须 >= qp_min，0 表示使用默认 30 */
    bool     byte_swap;  /*!< 输入为 RGB565X（字节交换）时置 true；RGB565(LE) 置 false */
} h264_encoder_config_t;

/**
 * @brief 初始化 H.264 硬件编码器
 * @param cfg 编码器配置
 * @return 成功返回句柄，失败返回 NULL
 */
h264_encoder_handle_t h264_encoder_init(const h264_encoder_config_t *cfg);

/**
 * @brief 将一帧 RGB565 图像转换为 O_UYY_E_VYY 并交给硬件编码
 * @param h             编码器句柄
 * @param rgb565        输入 RGB565 图像数据（长度应 >= width*height*2）
 * @param rgb565_len    输入数据长度（字节）
 * @param out_nal       输出：编码后 NAL 码流指针（下次调用前有效）
 * @param out_nal_len   输出：码流长度（字节）
 * @param out_frame_type 输出：帧类型（ESP_H264_FRAME_TYPE_IDR/I/P），可为 NULL
 * @return 0 成功，-1 失败
 */
int h264_encoder_process(h264_encoder_handle_t h,
                         const uint8_t *rgb565, uint32_t rgb565_len,
                         const uint8_t **out_nal, uint32_t *out_nal_len,
                         int *out_frame_type);

/**
 * @brief 强制下一帧为 IDR 帧（如新客户端接入时生成关键帧）
 * @param h 编码器句柄
 * @return 0 成功，-1 失败
 */
int h264_encoder_force_idr(h264_encoder_handle_t h);

/**
 * @brief 反初始化并释放编码器资源
 * @param h 编码器句柄
 */
void h264_encoder_deinit(h264_encoder_handle_t h);

#ifdef __cplusplus
}
#endif

#endif /* _h264_encoder_h_ */
