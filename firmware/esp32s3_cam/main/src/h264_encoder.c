/*
 * H.264 硬件编码器模块：RGB565 -> O_UYY_E_VYY 转换 + esp_h264 底层 HW 编码。
 *
 * 移植说明：
 *   - 编码器生命周期（esp_h264_enc_hw_new/open/process/close/del）移植自
 *     esp_h264 组件 test_apps/main/esp_h264_hw_enc_test.c 的 single_hw_enc_process。
 *   - RGB565 -> O_UYY_E_VYY 转换函数（rgb565_to_ouev）为本工程新写代码，
 *     参考 esp_h264_types.h 中 O_UYY_E_VYY 的字节排布与 h264_io.c 的 BT.601 系数。
 *   - test_apps 只用内部内存；本工程相机为 RGB565 大帧，输入/输出缓冲改用 SPIRAM，
 *     组件底层 enc_process 内部已对 PSRAM 做 cache writeback/invalidate，可直接使用。
 */
#include <string.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "esp_h264_types.h"
#include "esp_h264_alloc.h"
#include "esp_h264_enc_single.h"
#include "esp_h264_enc_single_hw.h"
#include "esp_h264_enc_param.h"

#include "h264_encoder.h"

static const char *TAG = "h264_encoder";

/* 硬件编码器宽高约束（见 esp_h264_types.h esp_h264_resolution_t 注释） */
#define H264_MIN_DIM      80
#define H264_MAX_WIDTH    1920
#define H264_MAX_HEIGHT   2032

struct h264_encoder {
    esp_h264_enc_handle_t         enc;         /* 底层编码器句柄 */
    esp_h264_enc_param_hw_handle_t param_hd;   /* 硬件参数句柄（force_idr 用） */
    uint16_t                      aligned_w;   /* 16 对齐后的编码宽度 */
    uint16_t                      aligned_h;   /* 16 对齐后的编码高度 */
    uint16_t                      src_w;       /* 原始图像宽度 */
    uint16_t                      src_h;       /* 原始图像高度 */
    bool                          byte_swap;   /* 输入 RGB565X 字节交换标志 */
    uint8_t                      *in_buf;      /* O_UYY_E_VYY 输入缓冲（对齐尺寸） */
    uint32_t                      in_buf_len;  /* 输入缓冲实际长度 */
    uint8_t                      *out_buf;     /* 编码输出码流缓冲 */
    uint32_t                      out_buf_len; /* 输出缓冲实际长度 */
    SemaphoreHandle_t             mutex;       /* 串行化 process 调用 */
};

/*-------------------------------- 颜色空间转换 start --------------------------------*/

static inline uint16_t bswap16(uint16_t v)
{
    return (uint16_t)((v << 8) | (v >> 8));
}

static inline uint8_t clamp8(int v)
{
    return (uint8_t)(v < 0 ? 0 : (v > 255 ? 255 : v));
}

/* RGB565(5-6-5) 展开为 8bit RGB */
static inline void rgb565_to_rgb(uint16_t v, int *r, int *g, int *b)
{
    int r5 = (v >> 11) & 0x1F;
    int g6 = (v >> 5)  & 0x3F;
    int b5 =  v        & 0x1F;
    *r = (r5 << 3) | (r5 >> 2);   /* 5bit -> 8bit */
    *g = (g6 << 2) | (g6 >> 4);   /* 6bit -> 8bit */
    *b = (b5 << 3) | (b5 >> 2);   /* 5bit -> 8bit */
}

/* BT.601 视频范围整数系数（+16 / +128 偏移），与 h264_io.c 一致 */
static inline int y_from_rgb(int r, int g, int b)
{
    return ((66 * r + 129 * g + 25 * b + 128) >> 8) + 16;
}

static inline int cb_from_rgb(int r, int g, int b)
{
    return ((-38 * r - 74 * g + 112 * b + 128) >> 8) + 128;
}

static inline int cr_from_rgb(int r, int g, int b)
{
    return ((112 * r - 94 * g - 18 * b + 128) >> 8) + 128;
}

/*
 * RGB565 -> O_UYY_E_VYY 转换。
 *
 * 目标排布（esp_h264_types.h）：
 *   偶数行: u y y u y y u y y...
 *   奇数行: v y y v y y v y y...
 * 即每个 2x2 像素块输出 6 字节，行步长 = dst_w * 3 / 2。
 *
 * @param src      RGB565 源图像
 * @param src_w/h  源图像尺寸（未对齐）
 * @param byte_swap 源为 RGB565X 时逐像素字节交换
 * @param dst      输出缓冲（dst_w*dst_h*3/2 字节）
 * @param dst_w/h  目标尺寸（16 对齐，>= src），越界像素补黑（Y=16,Cb=Cr=128）
 */
static void rgb565_to_ouev(const uint8_t *src, uint16_t src_w, uint16_t src_h, bool byte_swap,
                           uint8_t *dst, uint16_t dst_w, uint16_t dst_h)
{
    const uint16_t *px = (const uint16_t *)src;
    const uint32_t dst_stride = (uint32_t)dst_w * 3 / 2;

    for (uint16_t by = 0; by < dst_h; by += 2) {
        uint8_t *row_e = dst + (uint32_t)by * dst_stride;      /* 偶数行 u y y */
        uint8_t *row_o = row_e + dst_stride;                    /* 奇数行 v y y */

        for (uint16_t bx = 0; bx < dst_w; bx += 2) {
            uint16_t p00 = 0, p01 = 0, p10 = 0, p11 = 0;

            if (by < src_h) {
                const uint16_t *line = px + (uint32_t)by * src_w;
                if (bx < src_w)       p00 = line[bx];
                if (bx + 1 < src_w)   p01 = line[bx + 1];
            }
            if (by + 1 < src_h) {
                const uint16_t *line = px + (uint32_t)(by + 1) * src_w;
                if (bx < src_w)       p10 = line[bx];
                if (bx + 1 < src_w)   p11 = line[bx + 1];
            }

            if (byte_swap) {
                p00 = bswap16(p00); p01 = bswap16(p01);
                p10 = bswap16(p10); p11 = bswap16(p11);
            }

            int r00, g00, b00, r01, g01, b01, r10, g10, b10, r11, g11, b11;
            rgb565_to_rgb(p00, &r00, &g00, &b00);
            rgb565_to_rgb(p01, &r01, &g01, &b01);
            rgb565_to_rgb(p10, &r10, &g10, &b10);
            rgb565_to_rgb(p11, &r11, &g11, &b11);

            /* 色度：2x2 块内 RGB 平均后各算一次 Cb/Cr */
            int r_avg = (r00 + r01 + r10 + r11 + 2) >> 2;
            int g_avg = (g00 + g01 + g10 + g11 + 2) >> 2;
            int b_avg = (b00 + b01 + b10 + b11 + 2) >> 2;
            uint8_t cb = clamp8(cb_from_rgb(r_avg, g_avg, b_avg));
            uint8_t cr = clamp8(cr_from_rgb(r_avg, g_avg, b_avg));

            uint32_t o = (uint32_t)(bx >> 1) * 3;   /* 块在行内的字节偏移 */
            row_e[o + 0] = cb;
            row_e[o + 1] = clamp8(y_from_rgb(r00, g00, b00));
            row_e[o + 2] = clamp8(y_from_rgb(r01, g01, b01));
            row_o[o + 0] = cr;
            row_o[o + 1] = clamp8(y_from_rgb(r10, g10, b10));
            row_o[o + 2] = clamp8(y_from_rgb(r11, g11, b11));
        }
    }
}

/*-------------------------------- 颜色空间转换 end ----------------------------------*/

h264_encoder_handle_t h264_encoder_init(const h264_encoder_config_t *cfg)
{
    if (cfg == NULL) {
        return NULL;
    }

    h264_encoder_handle_t h = (h264_encoder_handle_t)calloc(1, sizeof(struct h264_encoder));
    if (h == NULL) {
        return NULL;
    }

    h->src_w = cfg->width;
    h->src_h = cfg->height;
    h->byte_swap = cfg->byte_swap;

    /* 16 对齐 */
    h->aligned_w = (uint16_t)((cfg->width + 15) & ~15U);
    h->aligned_h = (uint16_t)((cfg->height + 15) & ~15U);

    /* 硬件约束校验（最小 80，最大 1920x2032） */
    if (h->aligned_w < H264_MIN_DIM || h->aligned_h < H264_MIN_DIM ||
        h->aligned_w > H264_MAX_WIDTH || h->aligned_h > H264_MAX_HEIGHT) {
        ESP_LOGE(TAG, "unsupported resolution %ux%u (aligned %ux%u)",
                 cfg->width, cfg->height, h->aligned_w, h->aligned_h);
        free(h);
        return NULL;
    }

    /* 当前芯片版本需支持 O_UYY_E_VYY（v1.3 为唯一支持格式） */
    if (!ESP_H264_HW_IS_SUPPORTED_PIC_TYPE(ESP_H264_RAW_FMT_O_UYY_E_VYY)) {
        ESP_LOGE(TAG, "chip revision does not support O_UYY_E_VYY");
        free(h);
        return NULL;
    }

    uint8_t fps = cfg->fps ? cfg->fps : 30;
    uint8_t gop = cfg->gop ? cfg->gop : fps;

    esp_h264_enc_cfg_hw_t hw_cfg = {
        .pic_type = ESP_H264_RAW_FMT_O_UYY_E_VYY,
        .gop = gop,
        .fps = fps,
        .res = { .width = h->aligned_w, .height = h->aligned_h },
        .rc = {
            .bitrate = cfg->bitrate ? cfg->bitrate : (uint32_t)h->aligned_w * h->aligned_h * 2,
            .qp_min = cfg->qp_min ? cfg->qp_min : 15,
            .qp_max = cfg->qp_max ? cfg->qp_max : 30,
        },
    };

    /* 输入缓冲：O_UYY_E_VYY = 1.5 字节/像素，SPIRAM（组件内部会做 cache 同步） */
    h->in_buf_len = (uint32_t)h->aligned_w * h->aligned_h * 3 / 2;
    h->in_buf = (uint8_t *)esp_h264_aligned_calloc(16, 1, h->in_buf_len, &h->in_buf_len,
                                                   ESP_H264_MEM_SPIRAM);
    if (h->in_buf == NULL) {
        ESP_LOGE(TAG, "alloc input buffer failed (%u bytes)", (unsigned)h->in_buf_len);
        goto fail;
    }

    /* 输出缓冲：按文档至少与输入等长，保证码流不溢出 */
    h->out_buf_len = h->in_buf_len;
    h->out_buf = (uint8_t *)esp_h264_aligned_calloc(16, 1, h->out_buf_len, &h->out_buf_len,
                                                    ESP_H264_MEM_SPIRAM);
    if (h->out_buf == NULL) {
        ESP_LOGE(TAG, "alloc output buffer failed (%u bytes)", (unsigned)h->out_buf_len);
        goto fail;
    }

    esp_h264_err_t ret = esp_h264_enc_hw_new(&hw_cfg, &h->enc);
    if (ret != ESP_H264_ERR_OK) {
        ESP_LOGE(TAG, "esp_h264_enc_hw_new failed: %d", ret);
        goto fail;
    }
    ret = esp_h264_enc_hw_get_param_hd(h->enc, &h->param_hd);
    if (ret != ESP_H264_ERR_OK) {
        ESP_LOGE(TAG, "esp_h264_enc_hw_get_param_hd failed: %d", ret);
        goto fail;
    }
    ret = esp_h264_enc_open(h->enc);
    if (ret != ESP_H264_ERR_OK) {
        ESP_LOGE(TAG, "esp_h264_enc_open failed: %d", ret);
        goto fail;
    }

    h->mutex = xSemaphoreCreateMutex();
    if (h->mutex == NULL) {
        ESP_LOGE(TAG, "create mutex failed");
        goto fail;
    }

    ESP_LOGI(TAG, "init ok: %ux%u aligned %ux%u, fps=%u gop=%u bitrate=%u",
             cfg->width, cfg->height, h->aligned_w, h->aligned_h,
             fps, gop, (unsigned)hw_cfg.rc.bitrate);
    return h;

fail:
    h264_encoder_deinit(h);
    return NULL;
}

int h264_encoder_process(h264_encoder_handle_t h,
                         const uint8_t *rgb565, uint32_t rgb565_len,
                         const uint8_t **out_nal, uint32_t *out_nal_len,
                         int *out_frame_type)
{
    if (h == NULL || rgb565 == NULL || out_nal == NULL || out_nal_len == NULL) {
        return -1;
    }

    uint32_t need = (uint32_t)h->src_w * h->src_h * 2;
    if (rgb565_len < need) {
        ESP_LOGE(TAG, "input too small: got %u, need %u", (unsigned)rgb565_len, (unsigned)need);
        return -1;
    }

    if (xSemaphoreTake(h->mutex, pdMS_TO_TICKS(1000)) != pdTRUE) {
        ESP_LOGE(TAG, "take mutex timeout");
        return -1;
    }

    /* RGB565 -> O_UYY_E_VYY（补黑对齐到编码尺寸） */
    rgb565_to_ouev(rgb565, h->src_w, h->src_h, h->byte_swap,
                   h->in_buf, h->aligned_w, h->aligned_h);

    esp_h264_enc_in_frame_t in_frame = {0};
    in_frame.raw_data.buffer = h->in_buf;
    in_frame.raw_data.len = h->in_buf_len;
    in_frame.pts = 0;

    esp_h264_enc_out_frame_t out_frame = {0};
    out_frame.raw_data.buffer = h->out_buf;
    out_frame.raw_data.len = h->out_buf_len;

    esp_h264_err_t ret = esp_h264_enc_process(h->enc, &in_frame, &out_frame);
    xSemaphoreGive(h->mutex);

    if (ret != ESP_H264_ERR_OK) {
        ESP_LOGE(TAG, "encode failed: %d", ret);
        return -1;
    }

    *out_nal = out_frame.raw_data.buffer;
    *out_nal_len = out_frame.length;
    if (out_frame_type != NULL) {
        *out_frame_type = (int)out_frame.frame_type;
    }
    return 0;
}

int h264_encoder_force_idr(h264_encoder_handle_t h)
{
    if (h == NULL) {
        return -1;
    }
    if (xSemaphoreTake(h->mutex, pdMS_TO_TICKS(1000)) != pdTRUE) {
        ESP_LOGE(TAG, "take mutex timeout");
        return -1;
    }
    esp_h264_err_t ret = esp_h264_enc_force_idr(&h->param_hd->base);
    xSemaphoreGive(h->mutex);
    if (ret != ESP_H264_ERR_OK) {
        ESP_LOGE(TAG, "force_idr failed: %d", ret);
        return -1;
    }
    return 0;
}

void h264_encoder_deinit(h264_encoder_handle_t h)
{
    if (h == NULL) {
        return;
    }
    if (h->enc != NULL) {
        esp_h264_enc_close(h->enc);
        esp_h264_enc_del(h->enc);
        h->enc = NULL;
    }
    if (h->in_buf != NULL) {
        esp_h264_free(h->in_buf);
        h->in_buf = NULL;
    }
    if (h->out_buf != NULL) {
        esp_h264_free(h->out_buf);
        h->out_buf = NULL;
    }
    if (h->mutex != NULL) {
        vSemaphoreDelete(h->mutex);
        h->mutex = NULL;
    }
    free(h);
}
