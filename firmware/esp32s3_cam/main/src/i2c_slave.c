/*
 * SPDX-FileCopyrightText: 2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

#include <stdio.h>
#include <string.h>
#include "esp_log.h"
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_slave.h"
#include "hal/i2c_ll.h"
#include "esp_timer.h"
#include "nvs_UserInfo_manager.h"

#include "global.h"

#define Debug_flag          0   /*调试功能开关，0-关闭，1-开启*/


static const char *IIC_TAG = "IIC_Slave";

#define I2C_SLAVE_SCL_IO CONFIG_I2C_SLAVE_SCL               /*!< gpio number for i2c slave clock */
#define I2C_SLAVE_SDA_IO CONFIG_I2C_SLAVE_SDA               /*!< gpio number for i2c slave data */
#define I2C_SLAVE_NUM    1
#define ESP_SLAVE_ADDR   CONFIG_I2C_SLAVE_ADDRESS           /*!< ESP slave address, you can set any 7bit value */

#define RESP_BUF_SIZE    256   /*主机固定读长：线上回复始终只发 256 字节*/


// Master_command(JSON规范)
#define AP_ID_command               "{\"AP_ID\":\"%49[^\"]\"}"
#define AP_KEY_command              "{\"AP_KEY\":\"%63[^\"]\"}"
#define AP_Operation_command        "{\"AP_Operation\":%d}"
#define ROS_PORT_command            "{\"ROS_PORT\":%d}"
#define ROS_ID_command              "{\"ROS_ID\":%d}"
#define ROS_IP_command              "{\"ROS_IP\":\"%16[^\"]\"}"
#define ROS_Operation_command       "{\"ROS_Operation\":1}"
#define BASIC_INFO_command          "{\"BASIC_INFO\":1}"
#define CAM_QUALITY_command         "{\"CAM_QUALITY\":%d}"
#define ROS_NAMESPACE_command_head  "{\"ROS_NAMESPACE\":\""   /*固定前缀匹配（支持空串，不用 sscanf）*/


// Master_command_Type
#define Type_AP_ID                 (0x10)   
#define Type_AP_KEY                (0x20)
#define Type_AP_Operation          (0x30)
#define Type_ROS_PORT              (0x40)
#define Type_ROS_ID                (0x50)
#define Type_ROS_IP                (0x60)
#define Type_ROS_Operation         (0x70)
#define Type_BASIC_INFO            (0x80)
#define Type_CAM_QUALITY           (0x90)
#define Type_ROS_NAMESPACE         (0xA0)


//AP_OPERATION_Type
#define Connect_operation     (0x01)
#define DisConnect_operation  (0x02)
#define InQuire_operation     (0x03)


// Slave_response(JSON规范)
#define BASIC_INFO_response         "{\"BASIC_INFO\":{\"STA_SSID\":\"%s\","\
                                                     "\"CURRENT_IP\":\"%s\","\
                                                     "\"VERSION\":\"%s\","\
                                                     "\"ROS_IP\":\"%s\","\
                                                     "\"ROS_ID\":%d,"\
                                                     "\"ROS_PORT\":%d,"\
                                                     "\"ROS_CONNECT\":%d,"\
                                                     "\"CAM_QUALITY\":%d,"\
                                                     "\"ROS_NAMESPACE\":\"%s\""\
                                                     "}}"

#define InQuire_response            "{\"STATE\":%d}"



typedef struct _AP_net_info{
    char AP_ID_buffer[51];
    char AP_KEY_buffer[64];
    int AP_Operation_buffer;
    int AP_Connect_State;
}AP_net_info;

typedef struct _ROS_agent_info{
    char ROS_IP_buffer[17];
    int ROS_ID_buffer;
    int ROS_PORT_buffer;
    int ROS_Operation_buffer;
}ROS_agent_info;

typedef struct {
    char buffer_MasterCommand[100];
    char buffer_SlaveData[320];   /*本地构造空间：容纳编译器悲观估算的最坏 288 字节，线上仍只发 RESP_BUF_SIZE 字节*/
    QueueHandle_t event_queue;
    i2c_slave_dev_handle_t handle;
    uint8_t command_Type;
    uint32_t response_len;   /*RX 阶段预生成的响应长度；0=非查询命令（不预加载，读时回空 FIFO/0xFF）*/

    int64_t prepare_us;   /*NVS 构造回复完成时刻（任务内，诊断用）*/
    int64_t request_us;   /*主机读请求/on_request 时刻（ISR 内，诊断用）*/
    int64_t clear_us;     /*ISR 内清时钟拉伸完成时刻（诊断用）*/
    uint32_t tx_fifo_cnt;   /*读时刻 TX FIFO 剩余字节数（ISR 内读，诊断用）*/
    uint32_t auto_start_en; /*读时刻 slv_tx_auto_start_en 寄存器值（ISR 内读，诊断用）*/
    uint32_t stretch_cause; /*读时刻 stretch_cause 寄存器值（ISR 内读，诊断）：0=地址匹配 1=TX空 2=RX满 3=发ACK*/
    uint32_t tx_fifo_after;   /*读事务结束后 TX FIFO 剩余字节数（任务内延时后读，诊断）：0=主机已读走，>0=主机没读走*/
    AP_net_info NetInfo;
    ROS_agent_info AgentInfo;
    int cam_quality_buffer; 

} i2c_slave_context_t;

typedef enum {
    I2C_SLAVE_EVT_RX,
    I2C_SLAVE_EVT_TX
} i2c_slave_event_t;


static bool IRAM_ATTR i2c_slave_request_cb(i2c_slave_dev_handle_t i2c_slave, const i2c_slave_request_event_data_t *evt_data, void *arg){
    i2c_slave_context_t *context = (i2c_slave_context_t *)arg;
    context->request_us = esp_timer_get_time();   /*记录读请求/时钟拉伸起始时刻（微秒，ISR 安全，诊断用）*/
    /*响应已在 RX 阶段预加载到 FIFO/ringbuffer，这里直接在 ISR 里清除时钟拉伸，让从机立即应答主机读地址。
     * 若改走 中断->队列->任务->i2c_slave_write 路径，任务唤醒+flash冷缓存会超过 25.6us 的拉伸保护上限，
     * 从机会在应答前被硬件强制释放 SCL，主机读到 0 字节。*/
    i2c_ll_slave_clear_stretch(I2C_LL_GET_HW(I2C_SLAVE_NUM));   /*释放 SCL，auto_start（已在 init 置1）接管预取+移位*/
    context->tx_fifo_cnt = I2C_LL_GET_HW(I2C_SLAVE_NUM)->sr.txfifo_cnt;      /*读时刻 FIFO 剩余字节数（诊断）*/
    context->auto_start_en = I2C_LL_GET_HW(I2C_SLAVE_NUM)->ctr.slv_tx_auto_start_en; /*读时刻 auto_start 寄存器值（诊断）*/
    context->stretch_cause = I2C_LL_GET_HW(I2C_SLAVE_NUM)->sr.stretch_cause;  /*读时刻拉伸原因（诊断）*/
    context->clear_us = esp_timer_get_time();     /*清拉伸完成时刻（ISR 内，诊断用）*/

    /*入队 TX，仅用于让任务打印诊断时间戳，不写数据（数据已在 RX 阶段预加载）*/
    i2c_slave_event_t evt = I2C_SLAVE_EVT_TX;
    BaseType_t xTaskWoken = 0;
    xQueueSendFromISR(context->event_queue, &evt, &xTaskWoken);
    return (xTaskWoken == pdTRUE);
}

static bool IRAM_ATTR i2c_slave_receive_cb(i2c_slave_dev_handle_t i2c_slave, const i2c_slave_rx_done_event_data_t *evt_data, void *arg){
    i2c_slave_context_t *context = (i2c_slave_context_t *)arg;
    i2c_slave_event_t evt = I2C_SLAVE_EVT_RX;
    BaseType_t xTaskWoken = 0;

    uint32_t len = evt_data->length;
    if (len >= sizeof(context->buffer_MasterCommand)) {
        len = sizeof(context->buffer_MasterCommand) - 1;   // 防越界
    }
    memcpy(context->buffer_MasterCommand, evt_data->buffer, len);
    context->buffer_MasterCommand[len] = '\0';             // 手动补 NUL

    xQueueSendFromISR(context->event_queue, &evt, &xTaskWoken);
    return (xTaskWoken == pdTRUE);
}

/*在 RX 阶段构造响应到 buffer_SlaveData，返回响应长度（0=非查询命令，不预加载）。
 * BASIC_INFO 需多次 NVS 读取（毫秒级），若放到读时钟拉伸期间临时生成会超时；
 * 故在 RX 阶段提前构造并预加载，读应答由 on_request 在 ISR 内清拉伸完成。*/
static uint32_t i2c_slave_prepare_response(i2c_slave_context_t *context){
    uint32_t resp_len = 0;
    memset(context->buffer_SlaveData, 0, sizeof(context->buffer_SlaveData));

    switch (context->command_Type) {
        case Type_AP_Operation:{
            if(context->NetInfo.AP_Operation_buffer == InQuire_operation){
                int state = 0;
                if(ops.Get_network_state){
                    state = ops.Get_network_state();
                }
                sprintf(context->buffer_SlaveData, InQuire_response, state);
                resp_len = (uint32_t)strlen(context->buffer_SlaveData);
            }
            break;
        }

        case Type_BASIC_INFO:{
            char ssid[51] = "";
            char current_ip[17] = "192.168.4.1";   /*未连接时兜底：自身AP热点IP*/
            char agent_ip[17] = {0};
            char ros_namespace[ROS_NAMESPACE_MAX_LEN + 1] = "";
            uint32_t ros_id = 0;
            uint32_t ros_port = 0;
            int ros_connect = 0;
            int cam_quality = 0;

            if(ops.Get_network_SSID){               /*默认连接热点名，失败时回调内部兜底""*/
                ops.Get_network_SSID(ssid);
            }
            if(ops.Get_network_IP){                 /*当前局域网IP，未连接时回调内部返回AP热点IP*/
                ops.Get_network_IP(current_ip);
            }
            if(!ops1.Get_agent_IP || ops1.Get_agent_IP(agent_ip, sizeof(agent_ip)) != ESP_OK || agent_ip[0] == '\0'){
                strcpy(agent_ip, "0.0.0.0");        /*ROS_IP兜底*/
            }
            if(!ops1.Get_agent_ID || ops1.Get_agent_ID(&ros_id) != ESP_OK || ros_id == (uint32_t)-1){
                ros_id = 0;                         /*ROS_ID兜底，-1为未设置哨兵值*/
            }
            if(!ops1.Get_agent_PORT || ops1.Get_agent_PORT(&ros_port) != ESP_OK || ros_port == (uint32_t)-1){
                ros_port = 0;                       /*ROS_PORT兜底，-1为未设置哨兵值*/
            }
            if(ops1.Agent_is_connected){            /*agent连接状态 0-未连接/1-已连接*/
                ros_connect = ops1.Agent_is_connected() ? 1 : 0;
            }
            if(ops2.get_jpeg_quality){              /*JPEG图像质量*/
                cam_quality = ops2.get_jpeg_quality();
            }
            if(!ops1.Get_agent_Namespace || ops1.Get_agent_Namespace(ros_namespace, sizeof(ros_namespace)) != ESP_OK){
                ros_namespace[0] = '\0';            /*ROS_NAMESPACE兜底空串*/
            }

            snprintf(context->buffer_SlaveData, sizeof(context->buffer_SlaveData), BASIC_INFO_response,
                     ssid, current_ip, FirewareVersion, agent_ip,
                     (int)ros_id, (int)ros_port, ros_connect, cam_quality, ros_namespace);
            resp_len = (uint32_t)strlen(context->buffer_SlaveData);
            break;
        }

        default:
            resp_len = 0;
            break;
    }

    return resp_len;
}

static void i2c_slave_task(void *arg){
    i2c_slave_context_t *context = (i2c_slave_context_t *)arg;
    i2c_slave_dev_handle_t handle = (i2c_slave_dev_handle_t)context->handle;

    extern Network_ops ops; /*(向全局开放) 网络操作相关回调函数 结构体对象*/
    extern ROS_ops ops1;    /*(向全局开放) MicroROS操作相关回调函数 结构体对象*/
    extern cam_ops ops2;    /*(向全局开放) camera操作相关回调函数 结构体对象*/
    uint32_t write_len = 0;


    while (true) {
        i2c_slave_event_t evt;
        if (xQueueReceive(context->event_queue, &evt, 10) == pdTRUE) {
            if(evt == I2C_SLAVE_EVT_TX){
                /*主机读请求：响应已在 RX 阶段预加载、on_request ISR 已清拉伸，这里只打印诊断时间戳，不发送*/
                int64_t task_us = esp_timer_get_time();   /*RTOS任务开始处理 TX 事件时刻（诊断用）*/
                ESP_LOGI(IIC_TAG, "DIAG req=%lld clear=%lld task=%lld prep=%lld | isr=%lldus wake=%lldus fifo=%u auto=%u cause=%u",
                         context->request_us, context->clear_us, task_us, context->prepare_us,
                         context->clear_us - context->request_us,   /*ISR内：进入→清拉伸完成（须<25.6us）*/
                         task_us - context->request_us,             /*任务唤醒延迟*/
                         context->tx_fifo_cnt, context->auto_start_en, context->stretch_cause);  /*读时刻FIFO剩余/auto_start/拉伸原因（诊断）*/

                /*等主机读完后复查 FIFO：256字节@100kHz≈23ms，延时50ms足够；
                 * 0=数据被主机全部读走（读成功），>0=主机没读走（读失败/超时）。*/
                vTaskDelay(pdMS_TO_TICKS(50));
                i2c_dev_t *hw = I2C_LL_GET_HW(I2C_SLAVE_NUM);
                context->tx_fifo_after = hw->sr.txfifo_cnt;
                ESP_LOGI(IIC_TAG, "DIAG fifo_after=%u state=%u ack=%u busy=%u addr=%u rw=%u => %s",
                         context->tx_fifo_after,
                         hw->sr.scl_main_state_last, hw->sr.resp_rec, hw->sr.bus_busy,
                         hw->sr.slave_addressed, hw->sr.slave_rw,
                         (context->tx_fifo_after == 0) ? "host read OK" : "host read FAILED");
            }else if(evt == I2C_SLAVE_EVT_RX){
                /*接收到AP_ID、AP_KEY信息后，设备不会自行开始配网，需要接收到AP_OPERATION才会触发配网*/
                if(sscanf(context->buffer_MasterCommand, AP_ID_command, context->NetInfo.AP_ID_buffer)){
                    context->command_Type = Type_AP_ID;
                    ESP_LOGI(IIC_TAG, "RX:AP_ID-%s", context->NetInfo.AP_ID_buffer);

                }else if(sscanf(context->buffer_MasterCommand, AP_KEY_command, context->NetInfo.AP_KEY_buffer)){
                    context->command_Type = Type_AP_KEY;
                    ESP_LOGI(IIC_TAG, "RX:AP_KEY-%s", context->NetInfo.AP_KEY_buffer);

                }else if(sscanf(context->buffer_MasterCommand, AP_Operation_command, &context->NetInfo.AP_Operation_buffer)){
                    context->command_Type = Type_AP_Operation;
                    ESP_LOGI(IIC_TAG, "RX:AP_OPERATION-%d", context->NetInfo.AP_Operation_buffer);

                    if(context->NetInfo.AP_Operation_buffer == Connect_operation){
                        bool AP_info_completed = (strlen(context->NetInfo.AP_ID_buffer) && 
                                                  strlen(context->NetInfo.AP_KEY_buffer));

                        if(ops.NetConfig){ //配置网络
                            ops.NetConfig(true, (AP_info_completed) ? context->NetInfo.AP_ID_buffer : NULL, 
                                            (AP_info_completed) ? context->NetInfo.AP_KEY_buffer : NULL);  
                        }

                    }else if(context->NetInfo.AP_Operation_buffer == DisConnect_operation){

                        memset(context->NetInfo.AP_ID_buffer, 0, sizeof(context->NetInfo.AP_ID_buffer));
                        memset(context->NetInfo.AP_KEY_buffer, 0, sizeof(context->NetInfo.AP_KEY_buffer));

                        if(ops.NetConfig){ //配置网络
                            ops.NetConfig(false, NULL, NULL);  
                        }

                    }

                }else if(sscanf(context->buffer_MasterCommand, ROS_PORT_command, &context->AgentInfo.ROS_PORT_buffer)){
                    context->command_Type = Type_ROS_PORT;
                    ESP_LOGI(IIC_TAG, "RX:ROS_PORT-%d", context->AgentInfo.ROS_PORT_buffer);

                }else if(sscanf(context->buffer_MasterCommand, ROS_ID_command, &context->AgentInfo.ROS_ID_buffer)){
                    context->command_Type = Type_ROS_ID;
                    ESP_LOGI(IIC_TAG, "RX:ROS_ID-%d", context->AgentInfo.ROS_ID_buffer);
                    
                }else if(sscanf(context->buffer_MasterCommand, ROS_IP_command, context->AgentInfo.ROS_IP_buffer)){
                    context->command_Type = Type_ROS_IP;
                    ESP_LOGI(IIC_TAG, "RX:ROS_IP-%s", context->AgentInfo.ROS_IP_buffer);

                }else if(strncmp(context->buffer_MasterCommand, ROS_NAMESPACE_command_head, strlen(ROS_NAMESPACE_command_head)) == 0){
                    context->command_Type = Type_ROS_NAMESPACE;
                    /*固定前缀匹配：提取前缀后的值，直到结尾的 '"'，支持空串。*/
                    const char *val = context->buffer_MasterCommand + strlen(ROS_NAMESPACE_command_head);
                    const char *end = val;
                    size_t val_len;
                    char ns_buffer[ROS_NAMESPACE_MAX_LEN + 1];

                    while(*end && *end != '"') ++end;
                    val_len = (size_t)(end - val);

                    if(val_len > ROS_NAMESPACE_MAX_LEN){
                        ESP_LOGE(IIC_TAG, "RX:ROS_NAMESPACE too long (%u > %d)", (unsigned)val_len, ROS_NAMESPACE_MAX_LEN);
                    }else{
                        memcpy(ns_buffer, val, val_len);
                        ns_buffer[val_len] = '\0';
                        ESP_LOGI(IIC_TAG, "RX:ROS_NAMESPACE-%s", ns_buffer);

                        /*执行回调，热加载命名空间（字符集/规范化在桥接层完成）*/
                        if (ops1.ROSConfig_Namespace) {
                            esp_err_t ret = ops1.ROSConfig_Namespace(ns_buffer);
                            if(ret != ESP_OK){
                                ESP_LOGE(IIC_TAG, "ROS_NAMESPACE fail:%s", esp_err_to_name(ret));
                            }else{
                                ESP_LOGI(IIC_TAG, "RX:ROS_NAMESPACE-OK");
                            }
                        }
                    }

                }else if(strcmp(context->buffer_MasterCommand, ROS_Operation_command) == 0){
                    context->command_Type = Type_ROS_Operation;
                    ESP_LOGI(IIC_TAG, "RX:ROS_Operation-1");
                    char * ip_temp = NULL;
                    int id_temp = -1;
                    int port_temp = -1;

                    if(strlen(context->AgentInfo.ROS_IP_buffer) > 0){
                        ip_temp = context->AgentInfo.ROS_IP_buffer;               
                    }
                    if(context->AgentInfo.ROS_PORT_buffer > -1){
                        port_temp = context->AgentInfo.ROS_PORT_buffer;                
                    }
                    if(context->AgentInfo.ROS_ID_buffer > -1){
                        id_temp = context->AgentInfo.ROS_ID_buffer;  
                    }
                    
                    /*执行回调，热重载参数*/
                    if (ops1.ROSConfig) {
                        esp_err_t ret = ops1.ROSConfig(ip_temp, id_temp, port_temp);
                        if(ret != ESP_OK){
                            ESP_LOGE(IIC_TAG, "ROS_Operation fail:%s", esp_err_to_name(ret));
                        }else{
                            ESP_LOGI(IIC_TAG, "RX:ROS_Operation-OK");
                        }
                    }

                    /*清理本轮参数*/
                    memset(context->AgentInfo.ROS_IP_buffer, 0, strlen(context->AgentInfo.ROS_IP_buffer) + 1);
                    context->AgentInfo.ROS_PORT_buffer = -1;
                    context->AgentInfo.ROS_ID_buffer = -1;
                    
                }else if(strcmp(context->buffer_MasterCommand, BASIC_INFO_command) == 0){
                    context->command_Type = Type_BASIC_INFO;
                    ESP_LOGI(IIC_TAG, "RX:BASIC_INFO-1");
                    
                }else if(sscanf(context->buffer_MasterCommand, CAM_QUALITY_command, &context->cam_quality_buffer)){                 
                    context->command_Type = Type_CAM_QUALITY;
                    ESP_LOGI(IIC_TAG, "RX:CAM_QUALITY-%d", context->cam_quality_buffer);
                    
                    /*执行回调，热重载参数*/
                    if (ops2.set_jpeg_quality) {
                        esp_err_t ret = ops2.set_jpeg_quality(context->cam_quality_buffer);
                        if(ret != ESP_OK){
                            ESP_LOGE(IIC_TAG, "CAM_QUALITY fail:%s", esp_err_to_name(ret));
                        }else{
                            ESP_LOGI(IIC_TAG, "CAM_QUALITY-OK");
                        }
                    }
                    
                }

                /*解析完成后立即构造回复并预加载到发送 FIFO/ringbuffer，主机读时数据已就绪；
                 * 读应答由 on_request 在 ISR 里直接清拉伸完成，不再经过任务发送。*/
                context->response_len = i2c_slave_prepare_response(context);
                context->prepare_us = esp_timer_get_time();   /*记录回复构造完成时刻（诊断用）*/
                ESP_LOGI(IIC_TAG, "should response %d byte data", context->response_len);

                if (context->response_len) {
                    /*主机固定读 256 字节（RESP_BUF_SIZE）。从机把回复用 0xFF 补齐到 256 字节后一次性预加载，
                     * 使 FIFO/ringbuffer 全程有数据；否则读空后触发 TX_EMPTY 时钟拉伸把总线拉死，
                     * 主机在 50ms 超时后 requestFrom 返回 0（即使 fifo_after=0 也读不到）。*/
                    uint32_t pad_len = RESP_BUF_SIZE;   /*线上始终只发 256 字节，与主机固定读长一致*/
                    if (context->response_len < pad_len) {
                        memset((uint8_t *)context->buffer_SlaveData + context->response_len,
                               0xFF, pad_len - context->response_len);
                    }
                    int64_t send_us0 = esp_timer_get_time();   /*发送前时刻（诊断用）*/
                    i2c_slave_write(handle, (uint8_t *)context->buffer_SlaveData,
                                    pad_len, &write_len, 1000);
                    int64_t send_us1 = esp_timer_get_time();   /*发送完成时刻（诊断用）*/
                    ESP_LOGI(IIC_TAG, "DIAG preload send0=%lld send1=%lld send=%lldus sent=%u (resp=%u pad=%u)",
                             send_us0, send_us1, send_us1 - send_us0, write_len,
                             context->response_len, pad_len);
                }
            }
        }
    
        /*测试用*/
        #if(Debug_flag == 1)
            static uint32_t log_cnt = 0;
            UBaseType_t high_water = uxTaskGetStackHighWaterMark(NULL);
            if (++log_cnt % 100 == 0 || high_water < 200) {      
                ESP_LOGI(IIC_TAG, "stack high water mark: %u bytes", high_water);
            }

        #endif
    
    }
    vTaskDelete(NULL);
}

static bool IIC_Slave_init(){
    static i2c_slave_context_t context = {0};
    context.AgentInfo.ROS_ID_buffer = -1;   //未填写时的哨兵值，下同
    context.AgentInfo.ROS_PORT_buffer = -1;
    context.event_queue = xQueueCreate(16, sizeof(i2c_slave_event_t));
    if (!context.event_queue) {
        ESP_LOGE(IIC_TAG, "Creating IIC_slave queue failed");
        return false;
    }

    i2c_slave_config_t i2c_slv_config = {
        .i2c_port = I2C_SLAVE_NUM,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .scl_io_num = I2C_SLAVE_SCL_IO,
        .sda_io_num = I2C_SLAVE_SDA_IO,
        .slave_addr = ESP_SLAVE_ADDR,
        .send_buf_depth = 256,
        .receive_buf_depth = 100,
    };

    ESP_ERROR_CHECK(i2c_new_slave_device(&i2c_slv_config, &context.handle));

    /* ESP32-P4 从机 TX：auto_start=1 让硬件在读地址匹配时可靠预取并移出数据；
     * 实测手动 trans_start 预取不稳定（STATE 预取 1 字节、BASIC_INFO 未预取）。
     * on_request ISR 里只 clear_stretch 释放 SCL，数据已在 RX 阶段预加载。*/
    i2c_ll_slave_enable_auto_start(I2C_LL_GET_HW(I2C_SLAVE_NUM), true);
    i2c_ll_update(I2C_LL_GET_HW(I2C_SLAVE_NUM));
    i2c_slave_event_callbacks_t cbs = {
        .on_receive = i2c_slave_receive_cb,
        .on_request = i2c_slave_request_cb,
    };
    ESP_ERROR_CHECK(i2c_slave_register_event_callbacks(context.handle, &cbs, &context));

    BaseType_t ret = xTaskCreate(i2c_slave_task, "i2c_slave_task", 1024 * 4, &context, 15, NULL);
    if (ret != pdPASS) {
        return false;
    }
  
    return true;
}

/*工程作为组件时调用*/
bool IIC_Slave_Component_entry(){
    return IIC_Slave_init();
}

// /*工程单独作为主工程时调用*/
// void app_main(void){
//     ops.Get_network_state = NULL;
//     ops.NetConfig = NULL;

//     ESP_ERROR_CHECK(nvs_flash_init());

//     IIC_Slave_init();
// }
