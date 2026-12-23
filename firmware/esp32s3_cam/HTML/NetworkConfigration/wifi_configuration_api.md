# `wifi_configuration.html` 配网页所需的全部后端接口

> 本文档描述 [wifi_configuration.html](wifi_configuration.html) 这个配网页**实际调用**的全部 HTTP 接口，
> 供 `station_example_main.c` 后端实现时对照使用。

## 0. 交互方式总览

页面是 **JSON + `fetch()` 的 REST 风格**，不是传统 HTML 表单提交：

- 所有 `<form>` 都写了 `method="post"`，但每个 `onsubmit` 都先 `event.preventDefault()`，再改用 `fetch()` 发送。
- 请求 `Content-Type` 为 `application/json`，body 用 `JSON.stringify()` 序列化。
- 响应一律是 JSON（少数只判断 `response.ok` 的接口，成功返回 HTTP 200 即可）。
- 后端实现需引入 **cJSON**（组件名 `json`），参考官方例程 `restful_server`。

> ⚠️ 注意：后端现有的 404 处理器会把所有未注册的 URI `303` 重定向到 `/`。
> 因此**下面每个路径都必须注册 handler**，否则 `fetch()` 会拿到 HTML 而非 JSON，页面直接失效。

> 📝 页面已移除「AP 直连模式视图」「micro-ROS 通信模式切换选项与保存按钮」「UART 波特率与日志输出开关」，
> 因此设备只需提供 STA 配网；通信模式与 UART 参数由固件侧固定，不再通过网页修改。

---

## 1. 接口总表

| # | 方法 | 路径 | 请求体 | 响应体 |
|---|------|------|--------|--------|
| 1 | GET | `/` | — | HTML（配网页本体） |
| 2 | GET | `/done.html` | — | HTML（保存成功落地页） |
| 3 | POST | `/submit` | JSON（见 §2.1） | JSON（见 §2.1） |
| 4 | GET | `/connect/status` | — | JSON（见 §2.2） |
| 5 | GET | `/scan` | — | JSON 数组（见 §2.3） |
| 6 | GET | `/saved/list` | — | JSON 字符串数组（见 §2.4） |
| 7 | GET | `/saved/delete?index=N` | — | HTTP 200 + 合法 JSON（见 §2.5） |
| 8 | GET | `/saved/set_default?index=N` | — | HTTP 200 + 合法 JSON（见 §2.6） |
| 9 | POST | `/advanced/submit` | JSON（见 §2.7） | 成功 HTTP 200；失败非 200 + `{"error":"..."}` |
| 10 | GET | `/advanced/config` | — | JSON（见 §2.8） |

---

## 2. 各接口详细约定

### 2.1 `POST /submit`

保存 Wi-Fi 配置并触发 STA 连接（页面已无 AP 模式，只有 STA）。

**请求体：**

```json
{
  "mode": "sta",
  "ssid": "目标WiFi名称",
  "password": "密码（无密码可为空串）",
  "ros_domain_id": 0,
  "agent_ip": "192.168.1.100",
  "Channel": 36
}
```

- `Channel`：目标热点信道（来自 `/scan` 返回的 `Channel`）。用户手动填写 SSID（未从扫描列表选择）时前端传 `-1`，表示未知信道，后端跳过信道预切换。

**响应（后端校验失败时仍返回 HTTP 200，用 `success` 字段区分）：**

- 成功：`{"success": true, "state": "connecting"}`（前端随后开始轮询 `/connect/status`）
- 失败：HTTP 200 + `{"success": false, "error": "错误提示"}`

**前端判定逻辑：**

必须 `data.success === true && data.state === 'connecting'` 才进入连接轮询，否则显示 `data.error`。

### 2.2 `GET /connect/status`

STA 连接结果轮询接口（前端在 25 秒内每 ~700ms 请求一次）。

**响应：**

```json
{
  "state": "connecting",
  "reason": 0
}
```

- `state` 取值：`"connecting"` | `"connected"` | `"failed"`
- `reason`：ESP-IDF 的 `WIFI_EVENT_STA_DISCONNECTED` 断开原因码（`wifi_event_sta_disconnected_t.reason`）。

前端对 `reason` 的映射（供参考）：

| reason | 含义 |
|--------|------|
| 2, 15, 23, 202, 204 | 认证失败（密码错误） |
| 201 | 未找到目标网络 |
| -3 | 连接超时 |
| -1 | 保存失败 |

### 2.3 `GET /scan`

附近 Wi-Fi 扫描结果（页面加载后每 5 秒轮询一次）。

**响应（JSON 数组）：**

```json
[
  { "ssid": "HomeWiFi", "rssi": -60, "authmode": 3, "Channel": 36 },
  { "ssid": "OpenAP",   "rssi": -75, "authmode": 0, "Channel": 1 }
]
```

- `authmode`：对应 `wifi_auth_mode_t`。`authmode !== 0` 判定为加密网络（显示锁图标）。
- `Channel`：AP 主信道号（`wifi_ap_record_t.primary`）。1~14 为 2.4G，36~177 为 5G。
- 无结果时返回 `[]`。

### 2.4 `GET /saved/list`

已保存的 Wi-Fi 列表。

**响应（JSON 字符串数组）：**

```json
["HomeWiFi", "OfficeWiFi"]
```

无保存网络时返回 `[]`。

### 2.5 `GET /saved/delete?index=N`

删除已保存 Wi-Fi 列表中的第 `N` 项（`N` 为 0 起始下标，与 `/saved/list` 返回顺序一致）。

**请求：** 无请求体，仅 query 参数 `index`。

**响应：** 成功返回 HTTP 200 + 合法 JSON（前端不校验具体字段，返回 `{"success":true}` 即可）；失败返回非 200。

**前端行为：** 成功后重新拉取 `/saved/list` 并弹「保存成功」toast。

### 2.6 `GET /saved/set_default?index=N`

将已保存 Wi-Fi 列表中的第 `N` 项提升为最高优先级（置顶 / 设为默认），`N` 为 0 起始下标，与 `/saved/list` 返回顺序一致。

**请求：** 无请求体，仅 query 参数 `index`。

**响应：** 成功返回 HTTP 200 + 合法 JSON（例如 `{"success":true}`）；失败返回非 200。

**前端行为：** 成功后重新拉取 `/saved/list` 并弹「保存成功」toast。

### 2.7 `POST /advanced/submit`

保存硬件射频与运行参数。

**请求体：**

```json
{
  "max_tx_power": 80,
  "agent_port": 8888
}
```

- `max_tx_power`：发射功率档位值（页面 option 的 value，见 §2.8 表）。
- `agent_port`：micro-ROS Agent UDP 端口（1~65535）。

**响应：** 成功返回 HTTP 200；失败返回非 200 + `{"error":"..."}`。

### 2.8 `GET /advanced/config`

页面加载时回填表单字段。

**响应：**

```json
{
  "max_tx_power": 80,
  "agent_port": 8888,
  "transport_mode": "WIFI",
  "agent_ip": "192.168.1.100",
  "ros_domain_id": 0,
  "ros_domain_id_set": false
}
```

字段说明：

| 字段 | 类型 | 说明 |
|------|------|------|
| `max_tx_power` | int | 发射功率档位值 |
| `agent_port` | int | Agent UDP 端口 |
| `transport_mode` | string | 当前通信模式 `"WIFI"`/`"UART"`（只读展示，不在网页修改） |
| `agent_ip` | string | Agent IP（可空） |
| `ros_domain_id` | int | ROS_DOMAIN_ID（0~232） |
| `ros_domain_id_set` | bool | 是否已设置过 domain id |

---

## 3. 页面加载时自动触发的请求

`DOMContentLoaded` 后会自动发起：

1. `GET /advanced/config` —— 回填配置
2. `GET /scan` —— 之后每 5 秒轮询
3. `GET /saved/list` —— 由 `changeLanguage()` 内部触发

这 3 个 GET 至少要返回合法 JSON，否则控制台报错、页面卡在"加载中"。

---

## 4. 实现优先级建议

| 优先级 | 接口 | 说明 |
|--------|------|------|
| **必须** | `/`、`/submit`、`/connect/status`、`/done.html`、`/scan` | 缺一个配网流程就跑不通 |
| 可先占位 | `/saved/list` 返回 `[]`；`/saved/delete`、`/saved/set_default` 返回 `{"success":true}` | 不做多网络管理先占位 |
| 可延后 | `/advanced/submit`、`/advanced/config` | 硬件参数保存，配网本身不依赖 |
