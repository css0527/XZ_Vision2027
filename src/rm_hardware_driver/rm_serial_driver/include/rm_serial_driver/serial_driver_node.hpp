// Created by Chengfu Zou on 2023.7.1
// Copyright (C) FYT Vision Group. All rights reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef SERIAL_DRIVER_SERIAL_DRIVER_NODE_HPP_
#define SERIAL_DRIVER_SERIAL_DRIVER_NODE_HPP_

// std
#include <memory>
#include <thread>
// ros2
#include <tf2_ros/transform_broadcaster.h>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
// project
#include "rm_utils/heartbeat.hpp"
#include "rm_interfaces/msg/gimbal_cmd.hpp"
#include "rm_interfaces/msg/serial_receive_data.hpp"

#include "rm_interfaces/srv/set_mode.hpp"
#include "rm_serial_driver/fixed_packet_tool.hpp"
#include "rm_serial_driver/protocol.hpp"
#include "rm_serial_driver/protocol_factory.hpp"
#include "rm_serial_driver/transporter_interface.hpp"
#include "rm_serial_driver/protocol/sentry_protocol.hpp"
namespace fyt::serial_driver {

// Node wrapper for SerialDriver
// Implementing secondary development through the Protocol class
class SerialDriverNode : public rclcpp::Node {
public:
  explicit SerialDriverNode(const rclcpp::NodeOptions &options);

  ~SerialDriverNode();

  void listenLoop();

  void init();

  // Param client to set detect_color
  struct SetModeClient {
    SetModeClient(rclcpp::Client<rm_interfaces::srv::SetMode>::SharedPtr p) : ptr(p) {}
    std::atomic<bool> on_waiting = false;
    std::atomic<int> mode = 0;
    rclcpp::Client<rm_interfaces::srv::SetMode>::SharedPtr ptr;
  };
  std::unordered_map<std::string, SetModeClient> set_mode_clients_;
  void setMode(SetModeClient &client, const uint8_t mode);

  /**
   * @brief 将配置中的敌方颜色字符串转换为自瞄视觉模式。
   * @param enemy_color 敌方颜色，取值 "red" 或 "blue"；其它值按 "red" 处理并告警。
   * @return 对应的 VisionMode 数值（AUTO_AIM_RED / AUTO_AIM_BLUE）。
   */
  static uint8_t enemyColorToMode(const std::string &enemy_color);

  /**
   * @brief 判断一帧电控上行姿态是否可信，并在可信时更新跳变检测基准。
   * @param pitch_deg 上行 pitch，单位 °，抬头为正。
   * @param yaw_deg 上行 yaw，单位 °，回绕到 [-180, 180]。
   * @return true 表示该帧可用于发布 TF；false 表示判定为坏帧应丢弃。
   * @note 仅在串口接收线程中调用，内部状态非线程安全。
   */
  bool isAttitudeValid(float pitch_deg, float yaw_deg);

private:
  // Heartbeat
  qd::HeartBeatPublisher::SharedPtr heartbeat_;

  std::unique_ptr<std::thread> listen_thread_;
  // Protocol
  std::unique_ptr<protocol::Protocol> protocol_;

  std::string target_frame_;

  // 上行姿态坏帧过滤状态（仅接收线程访问）
  static constexpr int MAX_CONSECUTIVE_REJECTS = 10;
  double max_angle_jump_deg_ = 10.0;
  bool has_last_attitude_ = false;
  float last_pitch_deg_ = 0.0F;
  float last_yaw_deg_ = 0.0F;
  int consecutive_rejects_ = 0;
  int rejected_frame_count_ = 0;
  int accepted_since_report_ = 0;

  // Subscriptions
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  // Publisher
  rclcpp::Publisher<rm_interfaces::msg::SerialReceiveData>::SharedPtr serial_receive_data_pub_;
 
  // Broadcast tf from odom to gimbal_link
  double timestamp_offset_ = 0;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

}  // namespace fyt::serial_driver

#endif  // SERIAL_DRIVER_SERIAL_DRIVER_NODE_HPP_
