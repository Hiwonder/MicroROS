/**
 * @file status_led.cc
 * @brief Drive the onboard WS2812-compatible RGB LED through an RMT channel.
 *
 * 通过 RMT 通道驱动板载 WS2812 兼容 RGB 指示灯。
 */
#include "status_led.h"

#include <driver/rmt_tx.h>
#include <esp_log.h>

static const char *TAG = "status_led";

// Data pin of the onboard addressable RGB LED.
// 板载地址式 RGB 指示灯的数据引脚。
static constexpr gpio_num_t STATUS_LED_GPIO = GPIO_NUM_45;
// A 10 MHz resolution makes one RMT tick equal 0.1 us, matching WS2812 bit timing.
// 10 MHz 分辨率使一个 RMT tick 等于 0.1 us，与 WS2812 位时序一致。
static constexpr uint32_t STATUS_LED_RMT_RESOLUTION_HZ = 10 * 1000 * 1000;
// WS2812 bit timing converted to ticks: T0H 0.3 us, T0L 0.9 us, T1H 0.6 us, T1L 0.6 us.
// WS2812 位时序换算成 tick：T0H 0.3 us、T0L 0.9 us、T1H 0.6 us、T1L 0.6 us。
static constexpr uint32_t STATUS_LED_BIT0_HIGH_TICKS = 3;
static constexpr uint32_t STATUS_LED_BIT0_LOW_TICKS = 9;
static constexpr uint32_t STATUS_LED_BIT1_HIGH_TICKS = 6;
static constexpr uint32_t STATUS_LED_BIT1_LOW_TICKS = 6;
static constexpr int STATUS_LED_TX_TIMEOUT_MS = 100;

static rmt_channel_handle_t s_channel = nullptr;
static rmt_encoder_handle_t s_encoder = nullptr;

bool status_led_init()
{
    rmt_tx_channel_config_t channel_config = {};
    channel_config.gpio_num = STATUS_LED_GPIO;
    channel_config.clk_src = RMT_CLK_SRC_DEFAULT;
    channel_config.resolution_hz = STATUS_LED_RMT_RESOLUTION_HZ;
    channel_config.mem_block_symbols = 64;
    channel_config.trans_queue_depth = 2;
    esp_err_t result = rmt_new_tx_channel(&channel_config, &s_channel);
    if (result != ESP_OK) {
        ESP_LOGW(TAG, "Cannot create RGB LED RMT channel: %s", esp_err_to_name(result));
        s_channel = nullptr;
        return false;
    }

    // The LED takes green first with the most significant bit leading.
    // 该灯先接收绿色分量，且数据高位在前。
    rmt_bytes_encoder_config_t encoder_config = {};
    encoder_config.bit0.level0 = 1;
    encoder_config.bit0.duration0 = STATUS_LED_BIT0_HIGH_TICKS;
    encoder_config.bit0.level1 = 0;
    encoder_config.bit0.duration1 = STATUS_LED_BIT0_LOW_TICKS;
    encoder_config.bit1.level0 = 1;
    encoder_config.bit1.duration0 = STATUS_LED_BIT1_HIGH_TICKS;
    encoder_config.bit1.level1 = 0;
    encoder_config.bit1.duration1 = STATUS_LED_BIT1_LOW_TICKS;
    encoder_config.flags.msb_first = 1;
    result = rmt_new_bytes_encoder(&encoder_config, &s_encoder);
    if (result != ESP_OK) {
        ESP_LOGW(TAG, "Cannot create RGB LED encoder: %s", esp_err_to_name(result));
        rmt_del_channel(s_channel);
        s_channel = nullptr;
        return false;
    }

    result = rmt_enable(s_channel);
    if (result != ESP_OK) {
        ESP_LOGW(TAG, "Cannot enable RGB LED RMT channel: %s", esp_err_to_name(result));
        rmt_del_encoder(s_encoder);
        rmt_del_channel(s_channel);
        s_encoder = nullptr;
        s_channel = nullptr;
        return false;
    }
    return true;
}

void status_led_set_rgb(uint8_t red, uint8_t green, uint8_t blue)
{
    if (s_channel == nullptr || s_encoder == nullptr) {
        return;
    }
    // The LED consumes green first while the caller keeps the familiar RGB order.
    // 该灯先消费绿色分量，调用方仍按常见的 RGB 顺序传参。
    const uint8_t frame[3] = {green, red, blue};
    rmt_transmit_config_t transmit_config = {};
    transmit_config.loop_count = 0;
    if (rmt_transmit(s_channel, s_encoder, frame, sizeof(frame), &transmit_config) != ESP_OK) {
        return;
    }
    // Wait for the frame to leave the channel so the next colour cannot interleave it.
    // 等待本帧发送完成，避免下一种颜色与之交错。
    (void)rmt_tx_wait_all_done(s_channel, STATUS_LED_TX_TIMEOUT_MS);
}
