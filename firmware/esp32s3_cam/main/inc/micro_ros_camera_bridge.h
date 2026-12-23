/**
 * @file micro_ros_camera_bridge.h
 * @brief Publish camera frames to a ROS 2 agent over micro-ROS.
 *
 * 通过 micro-ROS 把相机帧发布到 ROS 2 agent：
 * 采集路径把刚采到的一帧交给本模块，由独立任务完成格式转换与话题发布。
 */
#ifndef MICRO_ROS_CAMERA_BRIDGE_H
#define MICRO_ROS_CAMERA_BRIDGE_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

/**
 * Create the micro-ROS camera publishing task.
 *
 * 创建 micro-ROS 相机发布任务，任务内部自行等待联网与 agent，无需外部同步。
 *
 * @return ESP_OK when the task was created (任务创建成功返回 ESP_OK)
 */
esp_err_t micro_ros_camera_bridge_start(void);

/**
 * Request a hot reload of the micro-ROS connection parameters.
 *
 * 请求热重载 micro-ROS 连接参数：发布任务会重建会话，并重新从 NVS 读取
 * domain ID、agent IP 与 agent 端口，使已保存的新值立即生效（无需重启）。
 * 本函数负责写 NVS + 触发重建。
 *
 * @return ESP_OK when the reload was scheduled (已安排重载返回 ESP_OK)
 */
esp_err_t micro_ros_camera_bridge_reload(char * ip, int id, int port);

/**
 * Read the micro-ROS agent IP saved in NVS into a caller-provided buffer.
 *
 * 从 NVS 读取已保存的 micro-ROS agent IP，写入调用方提供的缓冲。
 *
 * @param ip_out      Caller buffer receiving the IP string (接收 IP 的缓冲)
 * @param ip_out_len  Capacity of ip_out in bytes (ip_out 容量，字节)
 * @return ESP_OK on success; ESP_ERR_INVALID_ARG on bad args,
 *         ESP_ERR_INVALID_SIZE when ip_out is too small
 */
esp_err_t micro_ros_camera_bridge_get_agent_ip(char * ip_out, uint32_t ip_out_len);

/**
 * Read the micro-ROS domain id saved in NVS.
 *
 * 从 NVS 读取已保存的 ROS domain id。
 *
 * @param id_out Destination (输出参数)
 * @return ESP_OK on success, otherwise the nvs_load_DomainID error code
 */
esp_err_t micro_ros_camera_bridge_get_agent_id(uint32_t * id_out);

/**
 * Read the micro-ROS agent UDP port saved in NVS.
 *
 * 从 NVS 读取已保存的 ROS agent UDP 端口。
 *
 * @param port_out Destination (输出参数)
 * @return ESP_OK on success, otherwise the nvs_load_agentPort error code
 */
esp_err_t micro_ros_camera_bridge_get_agent_port(uint32_t * port_out);

/**
 * Query whether the micro-ROS agent session is currently established.
 *
 * 查询 micro-ROS agent 会话当前是否已建立。
 *
 * @return true when the session is up (会话已建立返回 true)
 */
bool micro_ros_camera_bridge_agent_connected(void);

/**
 * Set the ROS topic namespace and persist it to NVS.
 *
 * 设置 ROS 话题命名空间：规范化（去首尾 `/`、校验字符集）后写入 NVS，
 * 若会话已建立则请求重建，使所有发布话题带上前缀，例如
 * `/esp32_camera/image` → `/robot_1/esp32_camera/image`。
 * 传入空串 `""` 或 `NULL` 以外的非法字符会返回错误；传 `""` 清除前缀。
 *
 * @param ns Namespace string, e.g. "robot_1" or "robot_1/sensors" (命名空间字符串)
 * @return ESP_OK on success; ESP_ERR_INVALID_ARG on bad charset/too long
 */
esp_err_t micro_ros_camera_bridge_set_namespace(char * ns);

/**
 * Read the ROS topic namespace saved in NVS into a caller-provided buffer.
 *
 * 从 NVS 读取已保存的 ROS 话题命名空间，写入调用方提供的缓冲。
 *
 * @param ns_out      Caller buffer receiving the namespace (接收命名空间的缓冲)
 * @param ns_out_len  Capacity of ns_out in bytes (ns_out 容量，字节)
 * @return ESP_OK on success; ESP_ERR_INVALID_ARG on bad args,
 *         ESP_ERR_INVALID_SIZE when ns_out is too small
 */
esp_err_t micro_ros_camera_bridge_get_namespace(char * ns_out, uint32_t ns_out_len);

/**
 * Close the current session cleanly before the network is torn down.
 *
 * 在 WiFi 整栈重启（esp_wifi_stop/start）之前调用：通知发布任务退出会话并完成销毁，
 * 本函数最多阻塞 BRIDGE_SUSPEND_TIMEOUT_MS 毫秒等待这一过程结束。
 *
 * 之所以必须在上层调用而不是等发布失败后再重建：会话必须在链路还通的时候销毁，
 * 否则 DELETE_ENTITY / DELETE_CLIENT 送不到 agent，旧会话会残留在 agent 侧，
 * 之后带着同一个 client key 重连会被拒，表现为"WiFi 正常但 agent 永远连不上"。
 *
 * 调用方在微-ROS 会话关闭后即可安全重启 WiFi，网络就绪后必须调用
 * micro_ros_camera_bridge_resume()。
 */
void micro_ros_camera_bridge_suspend(void);

/**
 * Allow the publishing task to establish a session again.
 *
 * 解除挂起，允许发布任务重新建立会话（应在网络重新就绪后调用）。
 */
void micro_ros_camera_bridge_resume(void);

/**
 * Hand one freshly captured frame to the bridge.
 *
 * 把刚采集到的一帧交给桥接层：按配置限频，未通过限频或没有空闲缓冲时直接丢弃本帧。
 * 调用者无需持锁，本函数内部只做一次快照，不阻塞采集路径。
 *
 * @param pixel_format V4L2 pixel format of the raw frame (原始帧的 V4L2 像素格式)
 * @param raw          Raw frame pointer, may be NULL (原始帧指针，可为 NULL)
 * @param raw_len      Raw frame length in bytes, 0 when absent (原始帧字节数，缺失时填 0)
 * @param jpeg         Hardware JPEG frame pointer, may be NULL (硬件 JPEG 帧指针，可为 NULL)
 * @param jpeg_len     JPEG length in bytes, 0 when absent (JPEG 字节数，缺失时填 0)
 * @param width        Frame width in pixels (帧宽，单位像素)
 * @param height       Frame height in pixels (帧高，单位像素)
 */
void micro_ros_camera_bridge_submit(uint32_t pixel_format,
                                    const uint8_t *raw, uint32_t raw_len,
                                    const uint8_t *jpeg, uint32_t jpeg_len,
                                    uint32_t width, uint32_t height);

#endif /* MICRO_ROS_CAMERA_BRIDGE_H */
