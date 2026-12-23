/**
 * @file status_led.h
 * @brief Drive the onboard addressable RGB LED that shows the active device mode.
 *
 * 驱动板载地址式 RGB 指示灯，用于显示当前设备模式。
 */
#pragma once

#include <stdint.h>

/**
 * Prepare the RMT channel that drives the onboard RGB LED data pin.
 *
 * 初始化驱动板载 RGB 数据引脚的 RMT 通道。
 *
 * @return true when the channel is ready to transmit (通道就绪可发送时返回 true)
 */
bool status_led_init();

/**
 * Show one colour on the onboard LED.
 *
 * 在板载指示灯上显示一种颜色。
 *
 * @param red   Red component 0-255 (红色分量 0-255)
 * @param green Green component 0-255 (绿色分量 0-255)
 * @param blue  Blue component 0-255 (蓝色分量 0-255)
 */
void status_led_set_rgb(uint8_t red, uint8_t green, uint8_t blue);
