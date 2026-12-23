/**
 * @file micro_ros_camera_bridge.c
 * @brief Publish camera frames to a ROS 2 agent over micro-ROS.
 *
 * 通过 micro-ROS 把相机帧发布到 ROS 2 agent。
 * 结构：自定义 UDP 传输 + 独立发布任务。
 * 采集路径调用 submit() 交出刚采到的一帧（限频、非阻塞），
 * 发布任务负责连 agent、把 RGB565 转成 rgb8 或直接取用硬件 JPEG、再发布话题。
 */

#include "micro_ros_camera_bridge.h"
#include "global.h"
#include "sdkconfig.h"

/*向外部开放的MicroROS操作相关回调函数 结构体对象*/
ROS_ops ops1 = {0};  

volatile bool ROS_Agent_connect_flag = false;

#if !CONFIG_ESP_CAM_ROS_ENABLE

/* Bridge disabled at build time: keep the capture path linkable (编译期关闭桥接，保持采集路径可链接) */
esp_err_t micro_ros_camera_bridge_start(void)
{
    return ESP_OK;
}

esp_err_t micro_ros_camera_bridge_reload(char * ip, int id, int port)
{
    return ESP_OK;
}

esp_err_t micro_ros_camera_bridge_get_agent_ip(char * ip_out, uint32_t ip_out_len)
{
    (void)ip_out;
    (void)ip_out_len;
    return ESP_ERR_NOT_SUPPORTED;
}

esp_err_t micro_ros_camera_bridge_get_agent_id(uint32_t * id_out)
{
    (void)id_out;
    return ESP_ERR_NOT_SUPPORTED;
}

esp_err_t micro_ros_camera_bridge_get_agent_port(uint32_t * port_out)
{
    (void)port_out;
    return ESP_ERR_NOT_SUPPORTED;
}

esp_err_t micro_ros_camera_bridge_set_namespace(char * ns)
{
    (void)ns;
    return ESP_ERR_NOT_SUPPORTED;
}

esp_err_t micro_ros_camera_bridge_get_namespace(char * ns_out, uint32_t ns_out_len)
{
    (void)ns_out;
    (void)ns_out_len;
    return ESP_ERR_NOT_SUPPORTED;
}

bool micro_ros_camera_bridge_agent_connected(void)
{
    return false;
}

void micro_ros_camera_bridge_suspend(void)
{
}

void micro_ros_camera_bridge_resume(void)
{
}

void micro_ros_camera_bridge_submit(uint32_t pixel_format,
                                    const uint8_t *raw, uint32_t raw_len,
                                    const uint8_t *jpeg, uint32_t jpeg_len,
                                    uint32_t width, uint32_t height)
{
    (void)pixel_format;
    (void)raw;
    (void)raw_len;
    (void)jpeg;
    (void)jpeg_len;
    (void)width;
    (void)height;
}

#else /* CONFIG_ESP_CAM_ROS_ENABLE */

#include <errno.h>
#include <stdio.h>
#include <string.h>

#include <sys/select.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "rcl/rcl.h"
#include "rclc/rclc.h"
#include "rmw_microros/custom_transport.h"
#include "rmw_microros/rmw_microros.h"
#include "rmw_microros/time_sync.h"
#include "rosidl_runtime_c/string_functions.h"
#include "sensor_msgs/msg/compressed_image.h"
#include "sensor_msgs/msg/image.h"
#include "uxr/client/transport.h"

#include "nvs_UserInfo_manager.h"

/* V4L2 pixel format of the camera frames accepted by the bridge (桥接接受的相机帧 V4L2 像素格式) */
#define BRIDGE_PIXFMT_RGB565 0u

/* Topic fallbacks, so the bridge still compiles when a topic option is hidden
   (话题名兜底值：某个话题选项被隐藏时仍可编译) */
#ifndef CONFIG_ESP_CAM_ROS_IMAGE_TOPIC
#define CONFIG_ESP_CAM_ROS_IMAGE_TOPIC "/esp32_camera/image"
#endif
#ifndef CONFIG_ESP_CAM_ROS_COMPRESSED_TOPIC
#define CONFIG_ESP_CAM_ROS_COMPRESSED_TOPIC "/esp32_camera/image_compressed"
#endif
#ifndef CONFIG_ESP_CAM_ROS_IMAGE_DECIMATION
#define CONFIG_ESP_CAM_ROS_IMAGE_DECIMATION 1
#endif

static const char *TAG = "cam_ros";

/* Agent probing, pacing and retry (agent 探测、节奏与重试) */
#define BRIDGE_SESSION_PROBE_TIMEOUT_MS 2000
#define BRIDGE_PROBE_PERIOD_US        5000000
#define BRIDGE_PROBE_FAILURE_LIMIT    2
#define BRIDGE_FRAME_WAIT_MS          200
#define BRIDGE_RETRY_DELAY_MS         2000
#define BRIDGE_RETRY_DELAY_MAX_MS     10000
#define BRIDGE_PUBLISH_FAILURE_LIMIT  3
/* Longest the network layer waits for the session to close before restarting WiFi
   (网络层等待会话关闭的上限，超时就照常重启 WiFi). */
#define BRIDGE_SUSPEND_TIMEOUT_MS     8000
#define BRIDGE_REPORT_PERIOD_US       5000000
#define BRIDGE_MIN_FRAME_INTERVAL_US  (1000000 / CONFIG_ESP_CAM_ROS_MAX_FPS)

/* Longest accepted ROS topic name: base topic + up to ROS_NAMESPACE_MAX_LEN namespace prefix
   (运行期话题名上限：基础话题 + 最多 24 字符命名空间前缀) */
#define BRIDGE_TOPIC_MAX_LEN 128

/* Each snapshot pool keeps two buffers, so the publisher can serialise one while
   the capture path fills the other (每个快照池两份缓冲：发布与采集互不覆盖) */
#define BRIDGE_BUFFER_COUNT 2

/* Snapshot buffer states (快照缓冲状态) */
enum {
    BRIDGE_BUFFER_FREE = 0,   /* Capture path may write it (采集路径可写) */
    BRIDGE_BUFFER_FILLED,     /* Snapshot waiting for the publisher (等待发布) */
    BRIDGE_BUFFER_READING,    /* Publisher is serialising it (正在序列化) */
};

typedef struct {
    uint8_t *data;        /* PSRAM buffer holding the payload (存放载荷的 PSRAM 缓冲) */
    uint32_t capacity;    /* Allocated bytes (已分配字节数) */
    uint32_t size;        /* Valid payload bytes (有效载荷字节数) */
    int64_t submitted_us; /* Snapshot age before publishing (发布前的快照排队时间基准) */
    uint8_t state;        /* One of BRIDGE_BUFFER_* (BRIDGE_BUFFER_* 之一) */
} bridge_buffer_t;

typedef struct {
    int socket_fd;                  /* UDP socket towards the agent (指向 agent 的 UDP 套接字) */
    struct sockaddr_in agent_addr;  /* Resolved agent endpoint (已解析的 agent 端点) */
} bridge_transport_t;

static bridge_transport_t s_transport = { .socket_fd = -1 };

static bridge_buffer_t s_image_pool[BRIDGE_BUFFER_COUNT];
static bridge_buffer_t s_jpeg_pool[BRIDGE_BUFFER_COUNT];

static SemaphoreHandle_t s_pool_mutex;
static SemaphoreHandle_t s_frame_ready;
static uint32_t s_publish_fail_streak;  /* Consecutive publish failures (连续发布失败次数) */
static volatile bool s_reload_requested;  /* Set by the reload entry (由热重载接口置位) */
static volatile bool s_suspend_requested; /* Network layer is about to restart WiFi (网络层即将重启 WiFi) */
static volatile bool s_session_active;    /* A session is live, teardown included (存在活动会话，含销毁过程) */
static volatile int64_t s_last_publish_ok_us;  /* Last confirmed publish (最近一次成功发布) */
static volatile uint32_t s_rx_datagrams;       /* Datagrams received from the agent (收到 agent 的数据报数) */
static uint32_t s_image_width;    /* Published image width after decimation (抽点后的发布宽度) */
static uint32_t s_image_height;   /* Published image height after decimation (抽点后的发布高度) */
static int64_t s_last_accept_us;
/* Publish-task-owned timing counters (发布任务独占的耗时计数). */
static uint64_t s_jpeg_publish_sum_us;
static int64_t s_jpeg_publish_max_us;
static uint32_t s_jpeg_publish_count;
/* Capture updates replacements under the pool mutex; the publisher owns other counters.
 * 采集任务在池锁内更新替换计数，其余统计由发布任务独占。 */
static uint32_t s_replaced_frames;
static uint64_t s_queue_age_sum_us;
static int64_t s_queue_age_max_us;
static uint32_t s_queue_age_count;

/** @brief Aggregate socket costs without per-packet logging.
 * 汇总套接字耗时，避免逐包日志影响传输。 */
typedef struct {
    uint32_t tx_calls, tx_errors, rx_calls, rx_timeouts, rx_errors;
    uint64_t tx_us, rx_wait_us;
    int64_t tx_max_us, rx_wait_max_us;
    int last_errno;
} bridge_io_stats_t;
static bridge_io_stats_t s_io;

static sensor_msgs__msg__Image s_image_msg;
static sensor_msgs__msg__CompressedImage s_jpeg_msg;
static rcl_publisher_t s_image_publisher;
static rcl_publisher_t s_jpeg_publisher;
static bool s_messages_initialised;

/* Runtime topic names, rebuilt from the NVS namespace before each session
   (运行期话题名，每次建会话前按 NVS 命名空间重建) */
static char s_image_topic[BRIDGE_TOPIC_MAX_LEN];
static char s_jpeg_topic[BRIDGE_TOPIC_MAX_LEN];


/* Custom UDP transport towards the micro-ROS agent (面向 micro-ROS agent 的自定义 UDP 传输) */

/**
 * Open the agent socket.
 *
 * 打开与 agent 通信的 UDP 套接字。
 *
 * @param transport Unused transport handle (未使用的传输句柄)
 * @return true when the socket is ready (套接字可用时返回 true)
 */
static bool bridge_transport_open(uxrCustomTransport *transport)
{
    (void)transport;

    if (s_transport.socket_fd >= 0) {
        return true;
    }

    s_transport.socket_fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (s_transport.socket_fd < 0) {
        ESP_LOGE(TAG, "UDP socket create failed: errno=%d", errno);
        return false;
    }

    ESP_LOGI(TAG, "micro-ROS transport open: UDP %s:%u",
             inet_ntoa(s_transport.agent_addr.sin_addr),
             ntohs(s_transport.agent_addr.sin_port));
    return true;
}

/**
 * Close the agent socket.
 *
 * 关闭与 agent 通信的套接字。
 *
 * @param transport Unused transport handle (未使用的传输句柄)
 * @return Always true (始终返回 true)
 */
static bool bridge_transport_close(uxrCustomTransport *transport)
{
    (void)transport;

    if (s_transport.socket_fd >= 0) {
        close(s_transport.socket_fd);
        s_transport.socket_fd = -1;
    }
    return true;
}

/**
 * Send one XRCE datagram to the agent.
 *
 * 向 agent 发送一个 XRCE 数据报。
 *
 * @param transport Unused transport handle (未使用的传输句柄)
 * @param buffer    Bytes to send (待发送数据)
 * @param length    Byte count (字节数)
 * @param error     Unused error code output (未使用的错误码输出)
 * @return Bytes accepted, 0 on failure (成功写入的字节数，失败为 0)
 */
static size_t bridge_transport_write(uxrCustomTransport *transport,
                                     const uint8_t *buffer, size_t length,
                                     uint8_t *error)
{
    (void)transport;
    (void)error;

    if (s_transport.socket_fd < 0) {
        return 0;
    }

    const int64_t start_us = esp_timer_get_time();
    const int written = sendto(s_transport.socket_fd, buffer, length, 0,
                               (const struct sockaddr *)&s_transport.agent_addr,
                               sizeof(s_transport.agent_addr));
    const int saved_errno = written < 0 ? errno : 0;
    const int64_t elapsed_us = esp_timer_get_time() - start_us;
    ++s_io.tx_calls;
    s_io.tx_us += elapsed_us;
    if (elapsed_us > s_io.tx_max_us) s_io.tx_max_us = elapsed_us;
    if (written != (int)length) {
        ++s_io.tx_errors;
        s_io.last_errno = saved_errno;
    }
    return written > 0 ? (size_t)written : 0;
}

/**
 * Receive one XRCE datagram from the agent.
 *
 * 从 agent 接收一个 XRCE 数据报。
 *
 * @param transport Unused transport handle (未使用的传输句柄)
 * @param buffer    Destination buffer (接收缓冲)
 * @param length    Buffer capacity (缓冲容量)
 * @param timeout   Wait budget in milliseconds (等待上限，毫秒)
 * @param error     Unused error code output (未使用的错误码输出)
 * @return Bytes received, 0 on timeout (收到的字节数，超时为 0)
 */
static size_t bridge_transport_read(uxrCustomTransport *transport,
                                    uint8_t *buffer, size_t length,
                                    int timeout, uint8_t *error)
{
    (void)transport;
    (void)error;

    if (s_transport.socket_fd < 0) {
        return 0;
    }

    const int safe_timeout = timeout < 0 ? 0 : timeout;
    fd_set read_set;
    FD_ZERO(&read_set);
    FD_SET(s_transport.socket_fd, &read_set);

    struct timeval wait_time = {
        .tv_sec = safe_timeout / 1000,
        .tv_usec = (safe_timeout % 1000) * 1000,
    };
    const int64_t start_us = esp_timer_get_time();
    const int selected = select(s_transport.socket_fd + 1, &read_set, NULL, NULL, &wait_time);
    const int saved_errno = selected < 0 ? errno : 0;
    const int64_t elapsed_us = esp_timer_get_time() - start_us;
    ++s_io.rx_calls;
    s_io.rx_wait_us += elapsed_us;
    if (elapsed_us > s_io.rx_wait_max_us) s_io.rx_wait_max_us = elapsed_us;
    if (selected <= 0) {
        if (selected == 0) ++s_io.rx_timeouts;
        else {
            ++s_io.rx_errors;
            s_io.last_errno = saved_errno;
        }
        return 0;
    }

    struct sockaddr_in source_addr;
    socklen_t address_length = sizeof(source_addr);
    const int read_count = recvfrom(s_transport.socket_fd, buffer, length, 0,
                                    (struct sockaddr *)&source_addr, &address_length);
    if (read_count > 0) {
        ++s_rx_datagrams;
        return (size_t)read_count;
    }
    if (read_count < 0) {
        ++s_io.rx_errors;
        s_io.last_errno = errno;
    }
    return 0;
}

/**
 * Resolve the agent endpoint from NVS and register the custom transport.
 *
 * 从 NVS 取出 agent 端点并注册自定义传输；UDP 一个数据报即一条 XRCE 消息，无需流分帧。
 *
 * @return true when the transport is usable (传输可用时返回 true)
 */
static bool bridge_prepare_transport(void)
{
    char *agent_ip = NULL;
    uint32_t agent_port = 0;

    if (nvs_load_agentIP(&agent_ip) != ESP_OK || agent_ip == NULL || agent_ip[0] == '\0') {
        if (agent_ip != NULL) {
            free(agent_ip);
        }
        agent_ip = strdup(CONFIG_MICRO_ROS_AGENT_IP);
    }
    if (nvs_load_agentPort(&agent_port) != ESP_OK || agent_port == 0 ||
        agent_port == (uint32_t)-1 || agent_port > 65535u) {
        /* NVS stores 0xFFFFFFFF when the port was never set (NVS 用 0xFFFFFFFF 表示未设置) */
        agent_port = (uint32_t)strtoul(CONFIG_MICRO_ROS_AGENT_PORT, NULL, 10);
    }

    /* A session that failed to initialise can leave the previous socket open, because the
       transport close callback is only guaranteed on a clean teardown. Wiping the struct
       without closing it leaks one descriptor per retry; with LWIP_MAX_SOCKETS at 16 that
       ends in a permanent "socket create failed".
       初始化失败的会话可能留下未关闭的套接字（只有正常销毁才会回调 close），
       直接清零结构体等于每次重试泄漏一个 fd；lwIP 默认 16 个套接字，泄漏到上限后
       就再也建不出 socket。 */
    if (s_transport.socket_fd >= 0) {
        ESP_LOGW(TAG, "closing stale transport socket fd=%d before rebuild",
                 s_transport.socket_fd);
        close(s_transport.socket_fd);
    }
    memset(&s_transport, 0, sizeof(s_transport));
    s_transport.socket_fd = -1;
    s_transport.agent_addr.sin_family = AF_INET;
    s_transport.agent_addr.sin_port = htons((uint16_t)agent_port);

    const bool address_ok = (agent_ip != NULL) &&
                            inet_aton(agent_ip, &s_transport.agent_addr.sin_addr) != 0;
    if (!address_ok) {
        ESP_LOGE(TAG, "Invalid agent IPv4 address: %s", agent_ip == NULL ? "(null)" : agent_ip);
    }
    free(agent_ip);

    if (!address_ok) {
        return false;
    }

    return rmw_uros_set_custom_transport(false, &s_transport,
                                         bridge_transport_open, bridge_transport_close,
                                         bridge_transport_write, bridge_transport_read) == RMW_RET_OK;
}

/**
 * Read the ROS domain id chosen on the configuration page.
 *
 * 读取配置页保存的 ROS domain id，未设置时回落到 0。
 *
 * @return Domain id to use (要使用的 domain id)
 */
static size_t bridge_domain_id(void)
{
    uint32_t domain_id = 0;

    if (nvs_load_DomainID(&domain_id) != ESP_OK || domain_id == (uint32_t)-1 || domain_id > 232) {
        return 0;
    }
    return (size_t)domain_id;
}

/**
 * Normalize a ROS namespace for storage.
 *
 * 规范化命名空间：去首尾 `/`，仅接受 [0-9A-Za-z_/]，允许多级（如 "robot_1/sensors"）。
 * "robot_1"、"/robot_1"、"/robot_1/" 等价，统一存为 "robot_1"；全 `/` 或空串得到空串。
 *
 * @param input   Raw namespace string (原始命名空间)
 * @param out     Normalized output (规范化输出)
 * @param out_len Output capacity including NUL (输出容量，含 NUL)
 * @return true when normalized successfully (规范化成功返回 true)
 */
static bool bridge_namespace_normalize(const char *input, char *out, size_t out_len)
{
    const char *start = input;
    while (*start == '/') {
        ++start;
    }
    size_t len = strlen(start);
    while (len > 0 && start[len - 1] == '/') {
        --len;
    }

    if (len >= out_len) {
        return false;   /* 太长，无法放入 out（含 NUL） */
    }
    for (size_t i = 0; i < len; ++i) {
        const char c = start[i];
        if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z') ||
              (c >= 'a' && c <= 'z') || c == '_' || c == '/')) {
            return false;
        }
    }

    memcpy(out, start, len);
    out[len] = '\0';
    return true;
}

/**
 * Assemble a runtime topic name from a normalized namespace and a base topic.
 *
 * 把规范化命名空间与基础话题拼成运行期话题名：空命名空间保持原话题，
 * 非空则把基础话题前的 `/` 去掉后拼到 `/<namespace>/` 之后。
 */
static void bridge_make_topic(char *out, size_t out_len, const char *ns, const char *base)
{
    const char *base_no_slash = base;
    while (*base_no_slash == '/') {
        ++base_no_slash;
    }

    if (ns[0] == '\0') {
        snprintf(out, out_len, "/%s", base_no_slash);
    } else {
        snprintf(out, out_len, "/%s/%s", ns, base_no_slash);
    }
}

/**
 * Read the namespace from NVS and rebuild both runtime topic names.
 *
 * 每次建会话前调用：从 NVS 读取命名空间并重建 s_image_topic / s_jpeg_topic，
 * 使热重载后的命名空间在下次会话立即生效。
 */
static void bridge_load_namespace(void)
{
    char *ns = NULL;
    if (nvs_load_rosNamespace(&ns) != ESP_OK || ns == NULL || ns[0] == '\0') {
        free(ns);
        ns = strdup("");
    }

    bridge_make_topic(s_image_topic, sizeof(s_image_topic), ns, CONFIG_ESP_CAM_ROS_IMAGE_TOPIC);
    bridge_make_topic(s_jpeg_topic, sizeof(s_jpeg_topic), ns, CONFIG_ESP_CAM_ROS_COMPRESSED_TOPIC);
    ESP_LOGI(TAG, "ROS namespace '%s': image=%s compressed=%s", ns, s_image_topic, s_jpeg_topic);

    free(ns);
}

/* Snapshot pools (快照缓冲池) */

/**
 * Grow a snapshot buffer so it can hold the requested size.
 *
 * 按需扩容快照缓冲，优先放在 PSRAM。
 *
 * @param buffer Target buffer (目标缓冲)
 * @param size   Required capacity in bytes (需要的容量，字节)
 * @return true when the buffer is large enough (容量足够时返回 true)
 */
static bool bridge_buffer_reserve(bridge_buffer_t *buffer, uint32_t size)
{
    if (buffer->capacity >= size && buffer->data != NULL) {
        return true;
    }

    uint8_t *grown = (uint8_t *)heap_caps_malloc(size, MALLOC_CAP_SPIRAM);
    if (grown == NULL) {
        grown = (uint8_t *)malloc(size);
    }
    if (grown == NULL) {
        ESP_LOGE(TAG, "Snapshot buffer alloc failed: %u bytes", (unsigned)size);
        return false;
    }

    if (buffer->data != NULL) {
        free(buffer->data);
    }
    buffer->data = grown;
    buffer->capacity = size;
    return true;
}

/**
 * Claim the waiting slot before using an empty slot, preserving the newest frame.
 * 优先更新待发槽，再取空槽，使池内只保留最新待发帧。
 * @param pool Snapshot pool, protected by its mutex (由池锁保护的快照池).
 * @param size Required bytes (所需字节数).
 * @return Slot index, or -1 on exhaustion/allocation failure (槽下标，耗尽或分配失败返回 -1).
 * @note The caller holds the mutex through payload copying; READING is never touched.
 * 调用者持锁直到复制完成，绝不覆盖正在发布的 READING 缓冲。
 */
static int bridge_buffer_claim(bridge_buffer_t *pool, uint32_t size)
{
    int index = -1;
    for (int i = 0; i < BRIDGE_BUFFER_COUNT; ++i) {
        if (pool[i].state == BRIDGE_BUFFER_FILLED) {
            index = i;
            break;
        }
        if (pool[i].state == BRIDGE_BUFFER_FREE && index < 0) index = i;
    }
    if (index < 0 || !bridge_buffer_reserve(&pool[index], size)) return -1;
    if (pool[index].state == BRIDGE_BUFFER_FILLED) ++s_replaced_frames;
    pool[index].state = BRIDGE_BUFFER_FILLED;
    pool[index].size = size;
    pool[index].submitted_us = esp_timer_get_time();
    return index;
}

/**
 * Convert a big-endian RGB565 frame into packed rgb8, optionally decimated.
 *
 * 把大端 RGB565 帧转换为紧密排列的 rgb8，可按步长抽点缩小。
 *
 * @param source       RGB565 source bytes (RGB565 源数据)
 * @param source_width Source row length in pixels (源帧行宽，单位像素)
 * @param dest         rgb8 destination bytes (rgb8 目标数据)
 * @param out_width    Destination row length in pixels (目标行宽，单位像素)
 * @param out_height   Destination row count (目标行数)
 * @param step         Decimation step, 1 keeps every pixel (抽点步长，1 表示不抽点)
 */
static void bridge_rgb565_to_rgb8(const uint8_t *source, uint32_t source_width,
                                  uint8_t *dest, uint32_t out_width, uint32_t out_height,
                                  uint32_t step)
{
    for (uint32_t y = 0; y < out_height; ++y) {
        const uint8_t *source_row = source + (size_t)(y * step) * source_width * 2;
        uint8_t *dest_row = dest + (size_t)y * out_width * 3;

        for (uint32_t x = 0; x < out_width; ++x, source_row += step * 2) {
            /*esp32-camera 输出的 RGB565 为大端：高字节 RRRRRGGG、低字节 GGBBBBB*/
            const uint16_t pixel = (uint16_t)((source_row[0] << 8) | source_row[1]);
            //const uint16_t pixel = (uint16_t)(source_row[0] | (source_row[1] << 8)); //若输入为小端序改用本行
            const uint8_t r5 = (uint8_t)((pixel >> 11) & 0x1F);
            const uint8_t g6 = (uint8_t)((pixel >> 5) & 0x3F);
            const uint8_t b5 = (uint8_t)(pixel & 0x1F);
            dest_row[3 * x] = (uint8_t)((r5 << 3) | (r5 >> 2));
            dest_row[3 * x + 1] = (uint8_t)((g6 << 2) | (g6 >> 4));
            dest_row[3 * x + 2] = (uint8_t)((b5 << 3) | (b5 >> 2));
        }
    }
}

/**
 * Prepare the reusable ROS messages once.
 *
 * 只初始化一次可复用的 ROS 消息，把 encoding / format / frame_id 这类常量字段写好。
 */
static void bridge_init_messages(void)
{
    if (s_messages_initialised) {
        return;
    }

    sensor_msgs__msg__Image__init(&s_image_msg);
    sensor_msgs__msg__CompressedImage__init(&s_jpeg_msg);
    rosidl_runtime_c__String__assign(&s_image_msg.encoding, "rgb8");
    rosidl_runtime_c__String__assign(&s_image_msg.header.frame_id, CONFIG_ESP_CAM_ROS_FRAME_ID);
    rosidl_runtime_c__String__assign(&s_jpeg_msg.format, "jpeg");
    rosidl_runtime_c__String__assign(&s_jpeg_msg.header.frame_id, CONFIG_ESP_CAM_ROS_FRAME_ID);
    s_image_msg.is_bigendian = 0;
    s_jpeg_msg.header.stamp.sec = 0;
    s_jpeg_msg.header.stamp.nanosec = 0;
    s_messages_initialised = true;
}

/**
 * Publish one snapshot waiting in a pool.
 *
 * 发布某个缓冲池里的一份待发布快照，发完立刻把缓冲交还采集路径。
 * 每次最多发布一份，避免占用发布任务过久。
 *
 * @param pool      Buffer pool (缓冲池)
 * @param publisher Publisher to use (使用的发布者)
 * @param publish   Callback serialising and sending the buffer (负责序列化并发送的回调)
 * @return 1 when a frame was published (发布成功返回 1)
 */
static uint32_t bridge_drain_pool(bridge_buffer_t *pool, rcl_publisher_t *publisher,
                                  bool (*publish)(bridge_buffer_t *, rcl_publisher_t *))
{
    int index = -1;

    if (xSemaphoreTake(s_pool_mutex, portMAX_DELAY) != pdTRUE) {
        return 0;
    }
    for (int i = 0; i < BRIDGE_BUFFER_COUNT; ++i) {
        if (pool[i].state == BRIDGE_BUFFER_FILLED) {
            pool[i].state = BRIDGE_BUFFER_READING;
            index = i;
            break;
        }
    }
    xSemaphoreGive(s_pool_mutex);

    if (index < 0) {
        return 0;
    }

    const int64_t age_us = esp_timer_get_time() - pool[index].submitted_us;
    s_queue_age_sum_us += age_us;
    ++s_queue_age_count;
    if (age_us > s_queue_age_max_us) s_queue_age_max_us = age_us;
    const bool published = publish(&pool[index], publisher);

    if (published) {
        s_last_publish_ok_us = esp_timer_get_time();
    }

    if (xSemaphoreTake(s_pool_mutex, portMAX_DELAY) == pdTRUE) {
        pool[index].state = BRIDGE_BUFFER_FREE;
        xSemaphoreGive(s_pool_mutex);
    }
    return published ? 1 : 0;
}

/**
 * Record the outcome of one publish call.
 *
 * 记录一次发布的结果：成功清零连续失败计数，失败累加。
 * 只有发布任务会调用这里，因此不需要额外同步。
 *
 * @param ok true when rcl_publish returned RCL_RET_OK (发布成功时为 true)
 */
static void bridge_note_publish(bool ok)
{
    s_publish_fail_streak = ok ? 0u : (s_publish_fail_streak + 1u);
}

/**
 * Serialise and send one rgb8 snapshot as sensor_msgs/Image.
 *
 * 把一份 rgb8 快照按 sensor_msgs/Image 序列化并发送。
 *
 * @param buffer    Filled snapshot (已填好的快照)
 * @param publisher Image publisher (Image 发布者)
 * @return true when the frame reached the transport (帧送入传输层返回 true)
 */
static bool bridge_publish_image(bridge_buffer_t *buffer, rcl_publisher_t *publisher)
{
    s_image_msg.height = s_image_height;
    s_image_msg.width = s_image_width;
    s_image_msg.step = s_image_width * 3;
    s_image_msg.data.data = buffer->data;
    s_image_msg.data.size = buffer->size;
    s_image_msg.data.capacity = buffer->size;
    if (rmw_uros_epoch_synchronized()) {
        /* Agent-synchronised time makes the header usable by ROS 2 consumers
           (用与 agent 同步过的时间填充 header，方便主机侧直接使用). */
        const int64_t epoch_ns = rmw_uros_epoch_nanos();
        s_image_msg.header.stamp.sec = (int32_t)(epoch_ns / 1000000000);
        s_image_msg.header.stamp.nanosec = (uint32_t)(epoch_ns % 1000000000);
    }

    const rcl_ret_t rc = rcl_publish(publisher, &s_image_msg, NULL);
    bridge_note_publish(rc == RCL_RET_OK);
    if (rc != RCL_RET_OK) {
        ESP_LOGW(TAG, "image publish failed: %d streak=%u", (int)rc,
                 (unsigned)s_publish_fail_streak);
        return false;
    }
    return true;
}

/**
 * Serialise and send one JPEG snapshot as sensor_msgs/CompressedImage.
 *
 * 把一份硬件 JPEG 快照按 sensor_msgs/CompressedImage 序列化并发送。
 *
 * @param buffer    Filled snapshot (已填好的快照)
 * @param publisher Compressed image publisher (压缩图发布者)
 * @return true when the frame reached the transport (帧送入传输层返回 true)
 */
static bool bridge_publish_jpeg(bridge_buffer_t *buffer, rcl_publisher_t *publisher)
{
    s_jpeg_msg.data.data = buffer->data;
    s_jpeg_msg.data.size = buffer->size;
    s_jpeg_msg.data.capacity = buffer->size;
    if (rmw_uros_epoch_synchronized()) {
        /* Agent-synchronised time makes the header usable by ROS 2 consumers
           (用与 agent 同步过的时间填充 header，方便主机侧直接使用). */
        const int64_t epoch_ns = rmw_uros_epoch_nanos();
        s_jpeg_msg.header.stamp.sec = (int32_t)(epoch_ns / 1000000000);
        s_jpeg_msg.header.stamp.nanosec = (uint32_t)(epoch_ns % 1000000000);
    }

    const int64_t publish_start_us = esp_timer_get_time();
    const rcl_ret_t rc = rcl_publish(publisher, &s_jpeg_msg, NULL);
    const int64_t publish_us = esp_timer_get_time() - publish_start_us;
    bridge_note_publish(rc == RCL_RET_OK);
    s_jpeg_publish_sum_us += publish_us;
    ++s_jpeg_publish_count;
    if (publish_us > s_jpeg_publish_max_us) s_jpeg_publish_max_us = publish_us;
    if (rc != RCL_RET_OK) {
        ESP_LOGW(TAG, "compressed publish failed: %d bytes=%u elapsed=%.2f ms streak=%u",
                 (int)rc, (unsigned)buffer->size, (double)publish_us / 1000.0,
                 (unsigned)s_publish_fail_streak);
        return false;
    }
    return true;
}

/**
 * Wait before the next session attempt, doubling the delay on every failure.
 *
 * 会话重建前等待；每失败一次把等待时间翻倍，上限 BRIDGE_RETRY_DELAY_MAX_MS。
 * 固定 2 秒重试会在 agent 不可达时以 12 秒一次的节奏持续冲击它，
 * 退避后单次重建失败不再立刻重来。
 *
 * @param delay_ms In/out delay, starts at BRIDGE_RETRY_DELAY_MS (进出参，初值为基础退避)
 */
static void bridge_backoff_wait(uint32_t *delay_ms)
{
    vTaskDelay(pdMS_TO_TICKS(*delay_ms));
    const uint32_t next = *delay_ms * 2u;
    *delay_ms = (next > BRIDGE_RETRY_DELAY_MAX_MS) ? BRIDGE_RETRY_DELAY_MAX_MS : next;
}

/**
 * micro-ROS camera publishing task.
 *
 * micro-ROS 相机发布任务：连上 agent 后循环发布快照，agent 掉线则重建会话。
 *
 * @param argument Unused task argument (未使用的任务参数)
 */
static void bridge_task(void *argument)
{
    (void)argument;

    bridge_init_messages();
    const rcl_allocator_t allocator = rcl_get_default_allocator();
    uint32_t retry_delay_ms = BRIDGE_RETRY_DELAY_MS;

    for (;;) {
        ROS_Agent_connect_flag = false;
        /* 网络层要求让路时不要建会话：此时 WiFi 正在或即将整栈重启，任何会话都建不起来，
           建了也只会把"在断网瞬间销毁"的老问题重现一遍。 */
        if (s_suspend_requested) {
            vTaskDelay(pdMS_TO_TICKS(BRIDGE_FRAME_WAIT_MS));
            continue;
        }
        /* 每次建会话前重读命名空间并重建话题名，使热重载后的命名空间立即生效。 */
        bridge_load_namespace();
        if (!bridge_prepare_transport()) {
            bridge_backoff_wait(&retry_delay_ms);
            continue;
        }

        rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
        if (rcl_init_options_init(&init_options, allocator) != RCL_RET_OK) {
            ESP_LOGE(TAG, "Cannot initialize micro-ROS options");
            bridge_backoff_wait(&retry_delay_ms);
            continue;
        }
        const size_t domain_id = bridge_domain_id();
        rcl_init_options_set_domain_id(&init_options, domain_id);

        rclc_support_t support;
        if (rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator) != RCL_RET_OK) {
            ESP_LOGW(TAG, "micro-ROS agent unreachable (domain=%u); retrying",
                     (unsigned)domain_id);
            rcl_init_options_fini(&init_options);
            bridge_backoff_wait(&retry_delay_ms);
            continue;
        }

        rcl_node_t node = rcl_get_zero_initialized_node();
        if (rclc_node_init_default(&node, CONFIG_ESP_CAM_ROS_NODE_NAME, "",
                                   &support) != RCL_RET_OK) {
            ESP_LOGE(TAG, "Cannot create micro-ROS node");
            rclc_support_fini(&support);
            rcl_init_options_fini(&init_options);
            bridge_backoff_wait(&retry_delay_ms);
            continue;
        }

        bool image_ok = false;
        bool jpeg_ok = false;
        /* Messages larger than one MTU only travel on a reliable stream: the client
           refuses to fragment a best-effort stream. Both topics therefore use the
           default (reliable) QoS so images can be split into fragments.
           超过一个 MTU 的消息只能走可靠流：客户端拒绝对 best-effort 流分片，
           因此两个话题都用默认（reliable）QoS，图像才能拆分传输。 */
#if CONFIG_ESP_CAM_ROS_PUBLISH_IMAGE
        image_ok = rclc_publisher_init_default(
                       &s_image_publisher, &node,
                       ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Image),
                       s_image_topic) == RCL_RET_OK;
        if (!image_ok) {
            ESP_LOGW(TAG, "Cannot create image publisher on %s", s_image_topic);
        }
#endif
#if CONFIG_ESP_CAM_ROS_PUBLISH_COMPRESSED
        jpeg_ok = rclc_publisher_init_default(
                      &s_jpeg_publisher, &node,
                      ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, CompressedImage),
                      s_jpeg_topic) == RCL_RET_OK;
        if (!jpeg_ok) {
            ESP_LOGW(TAG, "Cannot create compressed publisher on %s",
                     s_jpeg_topic);
        }
#endif
        if (!image_ok && !jpeg_ok) {
            ESP_LOGE(TAG, "No micro-ROS publisher available; rebuilding session");
            rcl_node_fini(&node);
            rclc_support_fini(&support);
            rcl_init_options_fini(&init_options);
            bridge_backoff_wait(&retry_delay_ms);
            continue;
        }

        ESP_LOGI(TAG, "micro-ROS camera node ready: node=%s domain=%u image=%s compressed=%s",
                 CONFIG_ESP_CAM_ROS_NODE_NAME, (unsigned)domain_id,
                 image_ok ? s_image_topic : "off",
                 jpeg_ok ? s_jpeg_topic : "off");

        /* 会话已经建起来：退避回到基础值，连续失败计数清零。 */
        retry_delay_ms = BRIDGE_RETRY_DELAY_MS;
        s_publish_fail_streak = 0;
        s_session_active = true;

        int64_t last_report_us = esp_timer_get_time();
        int64_t last_probe_us = last_report_us;
        uint32_t last_rx_datagrams = s_rx_datagrams;
        uint32_t rx_at_report = last_rx_datagrams;
        int probe_failures = 0;
        s_last_publish_ok_us = last_report_us;
        uint32_t frames = 0;
        s_jpeg_publish_sum_us = 0;
        s_jpeg_publish_max_us = 0;
        s_jpeg_publish_count = 0;

        /* Synchronise the clock once so published headers carry agent time
           (会话建立后同步一次时间，使 header.stamp 使用 agent 时间). */
        if (rmw_uros_sync_session(BRIDGE_SESSION_PROBE_TIMEOUT_MS) != RMW_RET_OK) {
            ESP_LOGW(TAG, "micro-ROS time sync failed; image headers keep zero stamps");
        }
        ROS_Agent_connect_flag = true;

        s_io = (bridge_io_stats_t){0};
        s_queue_age_sum_us = 0;
        s_queue_age_max_us = 0;
        s_queue_age_count = 0;

        for (;;) {
            /* Notifications are wake-up hints; pool state remains authoritative.
             * 通知仅用于唤醒，以池状态为准，超时后也检查待发帧。 */
            (void)xSemaphoreTake(s_frame_ready, pdMS_TO_TICKS(BRIDGE_FRAME_WAIT_MS));
            if (s_suspend_requested) {
                /* 在链路还通的时候退出并销毁会话，DELETE 才能送达 agent。 */
                ESP_LOGI(TAG, "session suspended for network change");
                break;
            }
            if (s_reload_requested) {
                /* 外部请求热重载：重建会话，使 domain id / agent IP / agent 端口从 NVS 重新读取。
                 * 发布任务每次建会话都会重新读取这三项，因此一次重建即可全部热重载。 */
                s_reload_requested = false;
                ESP_LOGI(TAG, "micro-ROS reload requested; rebuilding session");
                break;
            }
            if (jpeg_ok) {
                frames += bridge_drain_pool(s_jpeg_pool, &s_jpeg_publisher, bridge_publish_jpeg);
            }
            if (image_ok) {
                frames += bridge_drain_pool(s_image_pool, &s_image_publisher, bridge_publish_image);
            }

            if (s_publish_fail_streak >= BRIDGE_PUBLISH_FAILURE_LIMIT) {
                /* A single reliable-stream timeout is usually a burst of packet loss that
                   the stream rides out: the next frame goes through and the counter resets.
                   Rebuilding costs ~15 s of teardown plus re-discovery and leaves a ghost
                   participant on the agent, so it must stay a last resort.
                   单次可靠流超时通常只是丢包突发，下一帧就能发出去并把计数清零；
                   重建要付出约 15 秒销毁 + 重新发现，还会在 agent 上留下幽灵节点，
                   因此只有连续失败才重建。 */
                ESP_LOGW(TAG, "publish failed %u times in a row; rebuilding session",
                         (unsigned)s_publish_fail_streak);
                break;
            }

            const int64_t now_us = esp_timer_get_time();
            if (now_us - last_report_us >= BRIDGE_REPORT_PERIOD_US) {
                ESP_LOGI(TAG, "published %u frame(s), %u reply packet(s) in %.2f s; JPEG publish avg/max=%.2f/%.2f ms",
                         (unsigned)frames, (unsigned)(s_rx_datagrams - rx_at_report),
                         (double)(now_us - last_report_us) / 1000000.0,
                         s_jpeg_publish_count ? (double)s_jpeg_publish_sum_us / s_jpeg_publish_count / 1000.0 : 0.0,
                         (double)s_jpeg_publish_max_us / 1000.0);
                uint32_t replaced_total = 0;
                if (xSemaphoreTake(s_pool_mutex, portMAX_DELAY) == pdTRUE) {
                    replaced_total = s_replaced_frames;
                    xSemaphoreGive(s_pool_mutex);
                }
                ESP_LOGI(TAG, "transport: tx=%u err=%u avg/max=%.2f/%.2f ms rx_wait=%.2f ms polls=%u timeout=%u err=%u last_errno=%d queue avg/max=%.2f/%.2f ms replaced_total=%u",
                         (unsigned)s_io.tx_calls, (unsigned)s_io.tx_errors,
                         s_io.tx_calls ? (double)s_io.tx_us / s_io.tx_calls / 1000.0 : 0.0,
                         (double)s_io.tx_max_us / 1000.0, (double)s_io.rx_wait_us / 1000.0,
                         (unsigned)s_io.rx_calls, (unsigned)s_io.rx_timeouts,
                         (unsigned)s_io.rx_errors, s_io.last_errno,
                         s_queue_age_count ? (double)s_queue_age_sum_us / s_queue_age_count / 1000.0 : 0.0,
                         (double)s_queue_age_max_us / 1000.0, (unsigned)replaced_total);
                s_io = (bridge_io_stats_t){0};
                s_queue_age_sum_us = 0;
                s_queue_age_max_us = 0;
                s_queue_age_count = 0;
                s_jpeg_publish_sum_us = 0;
                s_jpeg_publish_max_us = 0;
                s_jpeg_publish_count = 0;
                frames = 0;
                rx_at_report = s_rx_datagrams;
                last_report_us = now_us;
            }
            if (now_us - last_probe_us >= BRIDGE_PROBE_PERIOD_US) {
                const uint32_t rx_delta = s_rx_datagrams - last_rx_datagrams;
                const bool pushing = (now_us - s_last_publish_ok_us) < BRIDGE_PROBE_PERIOD_US * 2;
                last_rx_datagrams = s_rx_datagrams;
                last_probe_us = now_us;
                /* A ping or a time request is answered even for a session the agent no
                   longer knows, so neither can detect a restarted agent. A live session
                   always answers while we push frames: no reply at all means the session
                   is gone and has to be rebuilt.
                   agent 对"它已不认识的会话"也会应答 ping / 时间请求，所以两者都发现不了
                   agent 重启；而活着的会话在我们推帧时一定会回包，因此"推帧却零回包"即为失效。 */
                if (pushing && rx_delta == 0) {
                    if (++probe_failures >= BRIDGE_PROBE_FAILURE_LIMIT) {
                        ESP_LOGW(TAG, "agent stopped answering while publishing; rebuilding session");
                        break;
                    }
                } else {
                    probe_failures = 0;
                }
            }
        }

        if (image_ok) {
            rcl_publisher_fini(&s_image_publisher, &node);
        }
        if (jpeg_ok) {
            rcl_publisher_fini(&s_jpeg_publisher, &node);
        }
        rcl_node_fini(&node);
        rclc_support_fini(&support);
        rcl_init_options_fini(&init_options);
        /* 销毁完成之后才算"没有会话"：suspend() 要等到这里返回，网络层才能安全重启 WiFi。 */
        s_session_active = false;
        bridge_backoff_wait(&retry_delay_ms);
    }
}

/*---------------------------------------------向外部开放函数接口 begin--------------------------------------------------*/

/*供外部调用的micro热重载接口
  无需重置ip参数时--ip=NULL
  无需重置id参数时--id=-1
  无需重置port参数时--port=-1
*/
esp_err_t micro_ros_camera_bridge_reload(char * ip, int id, int port){
    esp_err_t ret;
    /*数据校验*/
    //agent_ip校验
    if(ip){
        int agent_ip_chunk[4];
        if(sscanf(ip, "%d.%d.%d.%d", &agent_ip_chunk[0], &agent_ip_chunk[1], 
                &agent_ip_chunk[2], &agent_ip_chunk[3]) != 4){   //无法按指定格式解析
            ESP_LOGE(TAG, "agent_ip format not valid");
            return ESP_ERR_INVALID_ARG;
        }    
        
        for(int i = 0; i < 4; i ++){
            if(! (0 <= agent_ip_chunk[i] && agent_ip_chunk[i] <= 255)){
                ESP_LOGE(TAG, "agent_ip not valid or not exist");
                return ESP_ERR_INVALID_ARG;
            }
        } 
        
        /*数据存储*/
        ret = nvs_save_agentIP(ip);
        if(ret != ESP_OK){
            ESP_LOGE(TAG, "save ROS_IP fail");
            return ret;
        }
    }

    //ros_domain_id校验
    if(id >= 0){
        if(!(0 <= id && id <= 232)){
            ESP_LOGE(TAG, "ros_domain_id not valid");
            return ESP_ERR_INVALID_ARG;
        }  

        /*数据存储*/
        ret = nvs_save_DomainID((uint32_t)id);
        if(ret != ESP_OK){
            ESP_LOGE(TAG, "save ROS_ID fail");
            return ret;
        }        

    }

    //ros_port校验
    if(port >= 0){
        if(!(1 <= port && port <= 65535)){
            ESP_LOGE(TAG, "agent_port not valid");
            return ESP_ERR_INVALID_ARG;
        }

        /*数据存储*/
        ret = nvs_save_agentPort((uint32_t)port);
        if(ret != ESP_OK){
            ESP_LOGE(TAG, "save ROS_PORT fail");
            return ret;
        }
    }


    /* 发布任务每次建会话都会从 NVS 重新读取 domain id / agent IP / agent 端口，
     * 因此一次重建即可热重载这三个值。 */
    s_reload_requested = true;
    if (s_frame_ready != NULL) {
        /* 提前唤醒发布任务；多余的信号通知只是无害的唤醒提示。 */
        xSemaphoreGive(s_frame_ready);
    }
    return ESP_OK;
}

/*读取 micro-ROS agent IP：底层调用 nvs_load_agentIP，结果拷贝到调用方缓冲
  ip_out--输出缓冲；ip_out_len--缓冲容量(字节)
  返回 ESP_OK 成功，ESP_ERR_INVALID_ARG 参数非法，ESP_ERR_INVALID_SIZE 缓冲过小*/
esp_err_t micro_ros_camera_bridge_get_agent_ip(char * ip_out, uint32_t ip_out_len){
    if(ip_out == NULL || ip_out_len == 0){
        return ESP_ERR_INVALID_ARG;
    }

    char * ip = NULL;
    esp_err_t ret = nvs_load_agentIP(&ip);
    if(ret != ESP_OK){
        return ret;
    }

    if(ip == NULL || strlen(ip) >= ip_out_len){
        free(ip);   /*free(NULL) 安全*/
        return ESP_ERR_INVALID_SIZE;
    }
    strcpy(ip_out, ip);
    free(ip);
    return ESP_OK;
}

/*读取 micro-ROS domain id：底层调用 nvs_load_DomainID
  未设置时 NVS 返回哨兵值 0xFFFFFFFF*/
esp_err_t micro_ros_camera_bridge_get_agent_id(uint32_t * id_out){
    if(id_out == NULL){
        return ESP_ERR_INVALID_ARG;
    }
    return nvs_load_DomainID(id_out);
}

/*读取 micro-ROS agent UDP 端口：底层调用 nvs_load_agentPort
  未设置时 NVS 返回哨兵值 0xFFFFFFFF*/
esp_err_t micro_ros_camera_bridge_get_agent_port(uint32_t * port_out){
    if(port_out == NULL){
        return ESP_ERR_INVALID_ARG;
    }
    return nvs_load_agentPort(port_out);
}

/*设置 ROS 话题命名空间：规范化后只落 NVS，再按需触发会话重建。
  话题名缓冲由发布任务独占，这里不直接改内存；发布任务每次建会话前
  都会调用 bridge_load_namespace() 重读 NVS 并重建话题名。
  未连接时 s_session_active 为 false，不能置 s_reload_requested（该标志只在
  已建好的会话内层循环里被消费，否则连上后第一轮会白拆一次刚建好的会话）。*/
esp_err_t micro_ros_camera_bridge_set_namespace(char * ns){
    if(ns == NULL){
        return ESP_ERR_INVALID_ARG;
    }

    char normalized[ROS_NAMESPACE_MAX_LEN + 1];
    if(!bridge_namespace_normalize(ns, normalized, sizeof(normalized))){
        ESP_LOGE(TAG, "ROS_NAMESPACE contains invalid characters or is too long");
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t ret = nvs_save_rosNamespace(normalized);
    if(ret != ESP_OK){
        ESP_LOGE(TAG, "save ROS_NAMESPACE fail");
        return ret;
    }

    /* 只有会话已建立时才有"拆掉重建"可言；未连接时下次建会话自然读到新值。 */
    if(s_session_active){
        s_reload_requested = true;
        if(s_frame_ready != NULL){
            /* 提前唤醒发布任务；多余的信号只是无害的唤醒提示。 */
            xSemaphoreGive(s_frame_ready);
        }
    }
    return ESP_OK;
}

/*读取 micro-ROS 话题命名空间：底层调用 nvs_load_rosNamespace，结果拷贝到调用方缓冲
  ns_out--输出缓冲；ns_out_len--缓冲容量(字节)
  返回 ESP_OK 成功，ESP_ERR_INVALID_ARG 参数非法，ESP_ERR_INVALID_SIZE 缓冲过小*/
esp_err_t micro_ros_camera_bridge_get_namespace(char * ns_out, uint32_t ns_out_len){
    if(ns_out == NULL || ns_out_len == 0){
        return ESP_ERR_INVALID_ARG;
    }

    char * ns = NULL;
    esp_err_t ret = nvs_load_rosNamespace(&ns);
    if(ret != ESP_OK){
        return ret;
    }

    if(ns == NULL || strlen(ns) >= ns_out_len){
        free(ns);   /*free(NULL) 安全*/
        return ESP_ERR_INVALID_SIZE;
    }
    strcpy(ns_out, ns);
    free(ns);
    return ESP_OK;
}

/*查询 agent 会话是否已建立：直接回传 ROS_Agent_connect_flag*/
bool micro_ros_camera_bridge_agent_connected(void){
    return ROS_Agent_connect_flag;
}

/*断网前挂起 micro-ROS 会话：请求发布任务退出会话，并等待销毁真正完成
  必须在 esp_wifi_stop() 之前调用，否则 DELETE 送不到 agent，旧会话会残留在 agent 侧*/
void micro_ros_camera_bridge_suspend(void){
    const int64_t deadline_us = esp_timer_get_time() + (int64_t)BRIDGE_SUSPEND_TIMEOUT_MS * 1000;

    s_suspend_requested = true;

    /*发布任务平时阻塞在 200 ms 的信号量等待上，这里给一次通知只为让它尽快看到标志；
      多余的信号只是无害的唤醒提示*/
    if (s_frame_ready != NULL) {
        (void)xSemaphoreGive(s_frame_ready);
    }

    while (s_session_active && esp_timer_get_time() < deadline_us) {
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    if (s_session_active) {
        ESP_LOGW(TAG, "suspend timed out after %d ms; session still active",
                 BRIDGE_SUSPEND_TIMEOUT_MS);
    } else {
        ESP_LOGI(TAG, "session suspended; network may restart");
    }
}

/*网络恢复后解除挂起，允许发布任务重新建会话*/
void micro_ros_camera_bridge_resume(void){
    if (s_suspend_requested) {
        ESP_LOGI(TAG, "session resume requested");
    }
    s_suspend_requested = false;
}

esp_err_t micro_ros_camera_bridge_start(void){
    if (s_pool_mutex != NULL) {
        return ESP_OK;
    }

    s_pool_mutex = xSemaphoreCreateMutex();
    s_frame_ready = xSemaphoreCreateBinary();
    if (s_pool_mutex == NULL || s_frame_ready == NULL) {
        ESP_LOGE(TAG, "Cannot create bridge synchronisation primitives");
        return ESP_ERR_NO_MEM;
    }

    if (xTaskCreate(bridge_task, "micro_ros_camera", CONFIG_ESP_CAM_ROS_TASK_STACK,
                    NULL, CONFIG_ESP_CAM_ROS_TASK_PRIO, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Cannot create micro-ROS camera task");
        return ESP_ERR_NO_MEM;
    }

    ops1.ROSConfig = micro_ros_camera_bridge_reload;    /*全局回调绑定*/
    ops1.Get_agent_IP = micro_ros_camera_bridge_get_agent_ip;
    ops1.Get_agent_ID = micro_ros_camera_bridge_get_agent_id;
    ops1.Get_agent_PORT = micro_ros_camera_bridge_get_agent_port;
    ops1.Agent_is_connected = micro_ros_camera_bridge_agent_connected;
    ops1.ROSConfig_Namespace = micro_ros_camera_bridge_set_namespace;
    ops1.Get_agent_Namespace = micro_ros_camera_bridge_get_namespace;

    return ESP_OK;
}

void micro_ros_camera_bridge_submit(uint32_t pixel_format,
                                    const uint8_t *raw, uint32_t raw_len,
                                    const uint8_t *jpeg, uint32_t jpeg_len,
                                    uint32_t width, uint32_t height)
{
    if (s_pool_mutex == NULL || width == 0 || height == 0) {
        return;
    }

    const int64_t now_us = esp_timer_get_time();
    if (now_us - s_last_accept_us < BRIDGE_MIN_FRAME_INTERVAL_US) {
        return;
    }

    /* Never block the capture path: a busy pool simply drops this frame
       (绝不阻塞采集路径：池子被占满就丢弃本帧) */
    if (xSemaphoreTake(s_pool_mutex, 0) != pdTRUE) {
        return;
    }

    bool accepted = false;

#if CONFIG_ESP_CAM_ROS_PUBLISH_IMAGE
    const uint32_t step = CONFIG_ESP_CAM_ROS_IMAGE_DECIMATION;
    const uint32_t out_width = width / step;
    const uint32_t out_height = height / step;
    const uint32_t rgb8_size = out_width * out_height * 3;
    if (raw != NULL && pixel_format == BRIDGE_PIXFMT_RGB565 && raw_len >= width * height * 2) {
        const int index = bridge_buffer_claim(s_image_pool, rgb8_size);
        if (index >= 0) {
            bridge_rgb565_to_rgb8(raw, width, s_image_pool[index].data,
                                  out_width, out_height, step);
            s_image_width = out_width;
            s_image_height = out_height;
            accepted = true;
        }
    }
#endif

#if CONFIG_ESP_CAM_ROS_PUBLISH_COMPRESSED
    if (jpeg != NULL && jpeg_len > 0) {
        const int index = bridge_buffer_claim(s_jpeg_pool, jpeg_len);
        if (index >= 0) {
            memcpy(s_jpeg_pool[index].data, jpeg, jpeg_len);
            accepted = true;
        }
    }
#endif

    if (accepted) {
        s_last_accept_us = now_us;
    }
    xSemaphoreGive(s_pool_mutex);

    if (accepted) {
        xSemaphoreGive(s_frame_ready);
    }
}

/*---------------------------------------------向外部开放函数接口 end--------------------------------------------------*/

#endif /* CONFIG_ESP_CAM_ROS_ENABLE */

