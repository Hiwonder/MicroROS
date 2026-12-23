#ifndef _nvs_UserInfo_manager_h_
#define _nvs_UserInfo_manager_h_

#include "esp_log.h"
#include "stdbool.h"
#include "stdlib.h"
#include "string.h"

#define NVS_NameSpace             "nvs"             // NVS区域名（≤15 字符）

#define NVS_ROSDomainID_KEY       "ros_domain_id"   //存储ROS 节点ID的键值对 键名（≤15 字符，下同）
#define NVS_AgentIP_KEY           "agent_ip"        //存储ROS agent IP的键值对 键名
#define NVS_AgentPort_KEY         "agent_port"      //存储ROS agent UDP端口的键值对 键名
#define NVS_ROS_NAMESPACE_KEY     "ros_namespace"   //存储ROS话题命名空间的键值对 键名
#define ROS_NAMESPACE_MAX_LEN     24                //ROS话题命名空间最大长度（含多级目录）
#define NVS_MaxTXPower_KEY        "max_tx_power"    //存储WIFI最大发射功率的键值对 键名
#define NVS_APconfig_LIST_KEY     "saved_list"      //存储AP配置的键值对 键名

#define NVS_APconfig_SSID_KEY     "ssid"            //存储AP名称的键值对 键名
#define NVS_APconfig_PASSWORD_KEY "password"        //存储AP密码的键值对 键名

/*ROS节点ID 读取*/
esp_err_t nvs_load_DomainID(uint32_t *id);

/*ROS节点ID 写入*/
esp_err_t nvs_save_DomainID(uint32_t id);

/*ROS agent IP 读取*/
esp_err_t nvs_load_agentIP(char **ip);

/*ROS agent IP 写入*/
esp_err_t nvs_save_agentIP(char *ip);

/*ROS agent UDP端口 读取*/
esp_err_t nvs_load_agentPort(uint32_t *port);

/*ROS agent UDP端口 写入*/
esp_err_t nvs_save_agentPort(uint32_t port);

/*ROS 话题命名空间 读取*/
esp_err_t nvs_load_rosNamespace(char **ns);

/*ROS 话题命名空间 写入*/
esp_err_t nvs_save_rosNamespace(char *ns);

/*WIFI 发射功率 读取*/
esp_err_t nvs_load_TXpower(uint32_t *power);

/*WIFI 发射功率 写入*/
esp_err_t nvs_save_TXpower(uint32_t power);

/*完整AP配置列表 读取*/
esp_err_t nvs_load_APconfig(char **APconfigs);

/*完整AP配置列表 写入*/
esp_err_t nvs_save_APconfig(char *APconfigs);

/*删除第 N 项AP配置（其余自动前移）*/
esp_err_t nvs_saved_delete_APconfig(int index);

/*把第 N 项AP配置置顶（其余自动后移）*/
esp_err_t nvs_saved_set_default_APconfig(int index);

/*置顶AP配置 读取*/
esp_err_t NVS_get_default_APconfig(char ** ssid, char ** password);

/*完整AP配置列表 追加写入（新增项自动置顶）*/
esp_err_t NVS_set_default_APconfig(char * ssid, char * password);

/*nvs_UserInfo_manager初始化函数*/
void nvs_UserInfo_manager_init();

#endif