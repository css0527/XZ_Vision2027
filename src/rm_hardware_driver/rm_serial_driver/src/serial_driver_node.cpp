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

#include "rm_serial_driver/serial_driver_node.hpp"

#include <tf2/LinearMath/Matrix3x3.h>
// std
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
// ros2
#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
// project
#include "rm_serial_driver/uart_transporter.hpp"
#include "rm_utils/common.hpp"
#include "rm_utils/logger/log.hpp"
#include "rm_utils/math/utils.hpp"

namespace fyt::serial_driver {
SerialDriverNode::SerialDriverNode(const rclcpp::NodeOptions &options)
: Node("serial_driver", options) {
  FYT_REGISTER_LOGGER("serial_driver", "~/fyt2024-log", INFO);

  // Task thread
  listen_thread_ = std::make_unique<std::thread>(&SerialDriverNode::listenLoop, this);
}

void SerialDriverNode::init() {
  FYT_INFO("serial_driver", "Initializing SerialDriverNode!");
  // Init
  target_frame_ = this->declare_parameter("target_frame", "gimbal");
  std::string port_name = this->declare_parameter("port_name", "/dev/ttyUSB0");
  std::string protocol_type = this->declare_parameter("protocol", "sentry");
  bool enable_data_print = this->declare_parameter("enable_data_print", false);
  // 敌方颜色由配置文件指定，覆盖电控上行的颜色字段
  this->declare_parameter("enemy_color", "red");
  // 上行姿态坏帧过滤：相邻有效帧允许的最大角度跳变（°）
  max_angle_jump_deg_ = this->declare_parameter("max_angle_jump_deg", 10.0);
  // Create Protocol
  protocol_ = ProtocolFactory::createProtocol(protocol_type, port_name, enable_data_print);
  if (protocol_ == nullptr) {
    FYT_FATAL("serial_driver", "Failed to create protocol with type: {}", protocol_type);
    rclcpp::shutdown();
    return;
  }
  FYT_INFO(
    "serial_driver", "Protocol has been created with type: {}, port: {}", protocol_type, port_name);

  // Subscriptions
  subscriptions_ = protocol_->getSubscriptions(this->shared_from_this());
  for (auto sub : subscriptions_) {
    FYT_INFO("serial_driver", "Subscribe to topic: {}", sub->get_topic_name());
  }
  // Publisher
  serial_receive_data_pub_ = this->create_publisher<rm_interfaces::msg::SerialReceiveData>(
    "serial/receive", rclcpp::SensorDataQoS());
  // TF broadcaster
  timestamp_offset_ = this->declare_parameter("timestamp_offset", 0.0);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  // Param client
  for (auto client : protocol_->getClients(this->shared_from_this())) {
    std::string name = client->get_service_name();
    set_mode_clients_.emplace(name, client);
    FYT_INFO("serial_driver", "Create client for service: {}", name);
  }

  // Heartbeat
  heartbeat_ = xz::HeartBeatPublisher::create(this);

  FYT_INFO("serial_driver", "SerialDriverNode has been initialized!");
}

SerialDriverNode::~SerialDriverNode() {
  FYT_INFO("serial_driver", "Destroy SerialDriverNode!");
  rclcpp::shutdown();
  if (listen_thread_ != nullptr) {
    listen_thread_->join();
  }
}

void SerialDriverNode::listenLoop() {
  if (protocol_ == nullptr) {
    // Lazy init because shared_from_this() is not available in constructor
    init();
  }
  rm_interfaces::msg::SerialReceiveData receive_data;
  while (rclcpp::ok()) {
    if (protocol_->receive(receive_data)) {
      // 协议无校验，丢弃姿态明显异常的坏帧，避免污染 TF
      if (!isAttitudeValid(receive_data.pitch, receive_data.yaw)) {
        continue;
      }
      receive_data.header.stamp = this->now() + rclcpp::Duration::from_seconds(timestamp_offset_);
      receive_data.header.frame_id = target_frame_;
      receive_data.mode = enemyColorToMode(this->get_parameter("enemy_color").as_string());
      serial_receive_data_pub_->publish(receive_data);
      for (auto &[service_name, client] : set_mode_clients_) {
        if (client.mode.load() != receive_data.mode && !client.on_waiting.load()) {
          setMode(client, receive_data.mode);
        }
      }

      geometry_msgs::msg::TransformStamped t;
      timestamp_offset_ = this->get_parameter("timestamp_offset").as_double();
      t.header.stamp = this->now() + rclcpp::Duration::from_seconds(timestamp_offset_);
      t.header.frame_id = target_frame_;
      t.child_frame_id = "gimbal_link";
      auto roll = receive_data.roll * M_PI / 180.0;
      auto pitch = -receive_data.pitch * M_PI / 180.0;
      auto yaw = receive_data.yaw * M_PI / 180.0;
      tf2::Quaternion q;
      q.setRPY(roll, pitch, yaw);
      t.transform.rotation = tf2::toMsg(q);
      tf_broadcaster_->sendTransform(t);

      // odom_rectify: 转了roll角后的坐标系
      Eigen::Quaterniond q_eigen(q.w(), q.x(), q.y(), q.z());
      Eigen::Vector3d rpy = xz::utils::getRPY(q_eigen.toRotationMatrix());
      q.setRPY(rpy[0], 0, 0);
      t.header.frame_id = target_frame_;
      t.child_frame_id = target_frame_ + "_rectify";
      tf_broadcaster_->sendTransform(t);
    } 
    else {
      auto error_message = protocol_->getErrorMessage();
      error_message = error_message.empty() ? "unknown" : error_message;
      // FYT_WARN("serial_driver", "Failed to reveive packet! error message :{}", error_message);
    }

    // if (protocol_->receiveSys(receive_system_data))
    // {
    //  serial_receive_system_data_pub_->publish(receive_system_data);
    // }
    // else {
    //   auto error_message = protocol_->getErrorMessage();
    //   error_message = error_message.empty() ? "unknown" : error_message;
    //   FYT_WARN("serial_driver", "Failed to reveive sentry_sys packet! error message :{}", error_message);
    //   std::this_thread::sleep_for(std::chrono::milliseconds(50));
    // }
  }
}

bool SerialDriverNode::isAttitudeValid(const float pitch_deg, const float yaw_deg) {
  // 绝对范围检查：NaN/Inf、超出物理范围直接丢弃
  if (!std::isfinite(pitch_deg) || !std::isfinite(yaw_deg) || std::abs(pitch_deg) > 90.0F ||
      std::abs(yaw_deg) > 180.0F) {
    ++rejected_frame_count_;
    return false;
  }
  if (has_last_attitude_) {
    const double pitch_jump = std::abs(pitch_deg - last_pitch_deg_);
    // yaw 在 ±180° 回绕，取最短角距离
    double yaw_jump = std::fmod(std::abs(yaw_deg - last_yaw_deg_), 360.0);
    yaw_jump = std::min(yaw_jump, 360.0 - yaw_jump);
    const bool jumped = pitch_jump > max_angle_jump_deg_ || yaw_jump > max_angle_jump_deg_;
    // 连续拒绝过多说明基准本身是坏帧或云台确实快速转动，此时接受新值重新建立基准
    if (jumped && consecutive_rejects_ < MAX_CONSECUTIVE_REJECTS) {
      ++consecutive_rejects_;
      ++rejected_frame_count_;
      return false;
    }
  }
  has_last_attitude_ = true;
  last_pitch_deg_ = pitch_deg;
  last_yaw_deg_ = yaw_deg;
  consecutive_rejects_ = 0;
  if (rejected_frame_count_ > 0 && ++accepted_since_report_ >= 1000) {
    FYT_WARN("serial_driver", "Rejected {} bad attitude frames in last 1000 frames",
             rejected_frame_count_);
    rejected_frame_count_ = 0;
    accepted_since_report_ = 0;
  }
  return true;
}

uint8_t SerialDriverNode::enemyColorToMode(const std::string &enemy_color) {
  if (enemy_color == "blue") {
    return static_cast<uint8_t>(xz::VisionMode::AUTO_AIM_BLUE);
  }
  if (enemy_color != "red") {
    FYT_WARN("serial_driver", "Unknown enemy_color: {}, fallback to red", enemy_color);
  }
  return static_cast<uint8_t>(xz::VisionMode::AUTO_AIM_RED);
}

void SerialDriverNode::setMode(SetModeClient &client, const uint8_t mode) {
  using namespace std::chrono_literals;

  std::string service_name = client.ptr->get_service_name();
  // Wait for service
  while (!client.ptr->wait_for_service(1s)) {
    if (!rclcpp::ok()) {
      FYT_ERROR(
        "serial_driver", "Interrupted while waiting for the service {}. Exiting.", service_name);
      return;
    }
    FYT_INFO("serial_driver", "Service {} not available, waiting again...", service_name);
  }
  if (!client.ptr->service_is_ready()) {
    FYT_WARN("serial_driver", "Service: {} is not available!", service_name);
    return;
  }
  // Send request
  auto req = std::make_shared<rm_interfaces::srv::SetMode::Request>();
  req->mode = mode;

  client.on_waiting.store(true);
  auto result = client.ptr->async_send_request(
    req, [mode, &client](rclcpp::Client<rm_interfaces::srv::SetMode>::SharedFuture result) {
      client.on_waiting.store(false);
      if (result.get()->success) {
        client.mode.store(mode);
      }
    });
}

}  // namespace fyt::serial_driver

#include "rclcpp_components/register_node_macro.hpp"
// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(fyt::serial_driver::SerialDriverNode)
