#ifndef _global_h_
#define _global_h_

#include <stdint.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"


#define FirewareVersion "1.0.6"

typedef int (*Get_network_state_FuncPointer)(void);             /*读取网络连接状态函数指针*/
typedef int (*NetConfig_FuncPointer)(bool, char *, char *);     /*重载配网参数函数指针*/
typedef void (*Get_network_SSID_FuncPointer)(char *);           /*读取默认连接热点名称函数指针*/
typedef void (*Get_network_IP_FuncPointer)(char *);             /*读取设备IP函数指针*/

/*(向全局开放) 网络操作相关回调函数 结构体*/
typedef struct _Network_ops{
    Get_network_state_FuncPointer Get_network_state;
    NetConfig_FuncPointer NetConfig;
    Get_network_SSID_FuncPointer Get_network_SSID;
    Get_network_IP_FuncPointer Get_network_IP;
}Network_ops;
extern Network_ops ops;


typedef esp_err_t (*ROSConfig_FuncPointer)(char *, int, int);        /*重载agent 参数函数指针*/
typedef esp_err_t (*Get_agent_IP_FuncPointer)(char *, uint32_t);     /*读取agent IP函数指针*/
typedef esp_err_t (*Get_agent_ID_FuncPointer)(uint32_t *);           /*读取agent ID(domain id)函数指针*/
typedef esp_err_t (*Get_agent_PORT_FuncPointer)(uint32_t *);         /*读取agent端口函数指针*/
typedef bool (*Agent_is_connected_FuncPointer)(void);                /*判断agent是否连接函数指针*/
typedef esp_err_t (*ROSConfig_Namespace_FuncPointer)(char *);        /*设置ROS话题命名空间函数指针*/
typedef esp_err_t (*Get_agent_Namespace_FuncPointer)(char *, uint32_t); /*读取ROS话题命名空间函数指针*/

/*(向全局开放) MicroROS操作相关回调函数 结构体*/
typedef struct _ROS_ops{
    ROSConfig_FuncPointer ROSConfig;
    Get_agent_IP_FuncPointer Get_agent_IP;
    Get_agent_ID_FuncPointer Get_agent_ID;
    Get_agent_PORT_FuncPointer Get_agent_PORT;
    Agent_is_connected_FuncPointer Agent_is_connected;
    ROSConfig_Namespace_FuncPointer ROSConfig_Namespace;
    Get_agent_Namespace_FuncPointer Get_agent_Namespace;
}ROS_ops;
extern ROS_ops ops1;


typedef esp_err_t (*set_jpeg_quality_FuncPointer)(int);
typedef int (*get_jpeg_quality_FuncPointer)(void);

/*(向全局开放) camera操作相关回调函数 结构体*/
typedef struct _cam_ops{
    set_jpeg_quality_FuncPointer set_jpeg_quality;
    get_jpeg_quality_FuncPointer get_jpeg_quality;
}cam_ops;
extern cam_ops ops2;


/* The event group allows multiple bits for each event, but we only care about two events:
 * - STA_IDLE_BIT : MCU进入STA模式，尝试连接指定AP热点
 * - STA_CONNECTED_BIT : MCU成功在STA模式下连接到指定AP热点
 * - STA_FAIL_BIT : MCU在STA模式下与指定AP热点断开连接/连接AP热点失败 
 * - STA_WAIT_BIT : MCU尝试连接指定AP热点，等待连接结果
 * - AP_IDLE_BIT : MCU进入AP模式，自身广播AP热点，等待用户配网操作
 * */
#define STA_IDLE_BIT      BIT0
#define STA_CONNECTED_BIT BIT1
#define STA_FAIL_BIT      BIT2
#define STA_WAIT_BIT      BIT3
#define AP_IDLE_BIT       BIT4
#define ALL_EVENT_BIT     BIT0 | BIT1 | BIT2 | BIT3 | BIT4

extern volatile bool ros_domain_id_set;      /*ros_domain_id已修改标志位*/
extern volatile bool Camera_TASK_alive_flag; /*Camera_TASK视频流采集任务存活标志位*/

#endif
