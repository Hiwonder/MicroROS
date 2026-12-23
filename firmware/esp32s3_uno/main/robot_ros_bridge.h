/**
 * @file robot_ros_bridge.h
 * @brief Bind real robot hardware to the required micro-ROS topics and services.
 *
 * 将真实机器人硬件绑定到所需的 micro-ROS 话题与服务。
 */
#pragma once

#include <stdint.h>

#include "rcl/rcl.h"
#include "rclc/rclc.h"
#include "rclc/executor.h"

/**
 * Create all robot publishers, subscriptions, services, messages, and executor handles.
 *
 * 创建机器人发布器、订阅器、服务、消息缓冲区和执行器句柄。
 *
 * @param node Initialized ROS node (已初始化的 ROS 节点)
 * @param support Initialized rclc support object (已初始化的 rclc support 对象)
 * @param allocator ROS allocator used by the executor (执行器使用的 ROS 分配器)
 * @return true when every entity and fixed-capacity message buffer is ready
 *         (全部实体与定长容量消息缓冲区就绪时返回 true)
 */
bool robot_ros_bridge_init(rcl_node_t *node, rclc_support_t *support,
                           rcl_allocator_t *allocator);

/** Run ready subscription and service callbacks (执行就绪的订阅与服务回调). */
rcl_ret_t robot_ros_bridge_spin_some(int64_t timeout_ns);

/** Publish due sensor data and advance safety schedulers (发布到期传感器数据并推进安全调度器). */
void robot_ros_bridge_poll();

/** Immediately stop motor and buzzer outputs (立即停止电机与蜂鸣器输出). */
void robot_ros_bridge_make_safe();

/**
 * Release all ROS entities and message storage created by robot_ros_bridge_init().
 *
 * 释放 robot_ros_bridge_init() 创建的全部 ROS 实体和消息存储。
 *
 * @param node Node that owns the entities (拥有这些实体的节点)
 */
void robot_ros_bridge_fini(rcl_node_t *node);
