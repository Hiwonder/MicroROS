#include <stdio.h>
#include "esp_log.h"
#include "iot_button.h"
#include "button.h"

#define TAG "button"

#define BUTTON_IO_NUM           CONFIG_Button_0_GPIO
#define BUTTON_ACTIVE_LEVEL     CONFIG_Button_0_Active_Level

static void button_tap_cb(void* arg){
    extern Network_ops ops; /*(向全局开放) 网络操作相关回调函数 结构体对象*/

    ESP_LOGI(TAG, "tap cb (%s)", (char *)arg);

    //断开当前STA连接，重新进入AP配网模式，开启自身AP
    if(ops.NetConfig){
        ops.NetConfig(false, NULL, NULL);
    }

}

void button_init(void){
    button_handle_t btn_handle = iot_button_create(BUTTON_IO_NUM, BUTTON_ACTIVE_LEVEL);
    if (btn_handle) {
        iot_button_set_evt_cb(btn_handle, BUTTON_CB_RELEASE, button_tap_cb, "RELEASE");
    }
}