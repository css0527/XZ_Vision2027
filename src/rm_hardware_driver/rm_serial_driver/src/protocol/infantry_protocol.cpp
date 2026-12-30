// Created by Chengfu Zou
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

#include "rm_serial_driver/protocol/infantry_protocol.hpp"

#include <cmath>

namespace fyt::serial_driver::protocol {
ProtocolInfantry::ProtocolInfantry(std::string_view port_name, bool enable_data_print) {
  auto uart_transporter = std::make_shared<UartTransporter>(std::string(port_name));
  packet_tool_ = std::make_shared<FixedPacketTool<16>>(uart_transporter);
  packet_tool_->enbaleDataPrint(enable_data_print);
}

/******************************/
/*************send*************/
/******************************/
//自瞄发送   //帧头：0xff 帧尾：0x0d 数据长度：16字节
void ProtocolInfantry::send(const rm_interfaces::msg::GimbalCmd &data) {
  // 下行兜底：数值异常或 distance<=0 时按无目标发送（distance=-1）并强制 fire=0，
  // 避免把 NaN 或“distance=0 却建议开火”的载荷发给电控
  const float pitch = static_cast<float>(data.pitch);
  const float yaw = static_cast<float>(data.yaw);
  const float distance = static_cast<float>(data.distance);
  const bool target_valid = std::isfinite(pitch) && std::isfinite(yaw)
    && std::isfinite(distance) && distance > 0.0F;
  const bool fire_advice = target_valid && data.fire_advice;

  packet_.loadData<unsigned char>(0xec, 1); //1
  // std::cout <<"pitch:  "  << data.pitch << "\n";
  // std::cout <<"yaw:    "  << data.yaw << "\n";
  packet_.loadData<unsigned char>(fire_advice ? FireState::Fire : FireState::NotFire, 2);//2
  packet_.loadData<float>(target_valid ? pitch : 0.0F, 3); //3-6
  packet_.loadData<float>(target_valid ? yaw : 0.0F, 7);//7-10
  packet_.loadData<float>(target_valid ? distance : -1.0F, 11);//11-14
  // // chassis control
  // // linear x
  // packet_.loadData<float>(0, 16);
  // // linear y
  // packet_.loadData<float>(0, 20);
  // // angular z
  // packet_.loadData<float>(0, 24);
  // // useless data
  // packet_.loadData<float>(0, 28);
  packet_tool_->sendPacket(packet_);
}

//导航发送
void ProtocolInfantry::send(const rm_interfaces::msg::ChassisCmd &data) {
  packet_.loadData<unsigned char>(0xed, 1);
  // chassis control
  // ChassisCmd 无 type 字段，以 is_navigating 作为指令有效标志
  packet_.loadData<unsigned char>(data.is_navigating ? 1 : 0, 2);
  // linear x
  packet_.loadData<float>(data.twist.linear.x, 3);
  // linear y
  packet_.loadData<float>(data.twist.linear.y, 7);
  // angular z
  packet_.loadData<float>(data.twist.angular.z, 11);
  // useless data
  // packet_.loadData<float>(0, 28);
  packet_tool_->sendPacket(packet_);
}


/******************************/
/************receive***********/
/******************************/
//帧头：0x78 帧尾：0x88 数据长度：16字节
bool ProtocolInfantry::receive(rm_interfaces::msg::SerialReceiveData &data) {
  FixedPacket<16> packet;
  if (packet_tool_->recvPacket(packet)) {
     // game status
    uint8_t enemy_color;   //电控发送的是我方的颜色，所以下面要反过来
    packet.unloadData(enemy_color, 1); //1
    data.mode = (enemy_color == ENEMY_BLUE ? 1 : 0);
  
    packet.unloadData(data.pitch, 2);//2-5
    packet.unloadData(data.yaw, 6);//6-9
    // 实际上是底盘角度
    // packet.unloadData(data.chassis_yaw, 10);
    // blood
    // packet.unloadData(data.judge_system_data.blood, 14);
    // // remaining time
    // packet.unloadData(data.judge_system_data.remaining_time, 16);
    // // outpost hp
    // packet.unloadData(data.judge_system_data.outpost_hp, 20);
    // // operator control message
    // packet.unloadData(data.judge_system_data.operator_command.is_outpost_attacking, 22);
    // packet.unloadData(data.judge_system_data.operator_command.is_retreating, 23);
    // packet.unloadData(data.judge_system_data.operator_command.is_drone_avoiding, 24);

    // packet.unloadData(data.judge_system_data.game_status, 25);

    data.bullet_speed = 25;
    return true;
  } else {
    return false;
  }
}


std::vector<rclcpp::SubscriptionBase::SharedPtr> ProtocolInfantry::getSubscriptions(
  rclcpp::Node::SharedPtr node) {
  auto sub1 = node->create_subscription<rm_interfaces::msg::GimbalCmd>(
    "armor_solver/cmd_gimbal",
    rclcpp::SensorDataQoS(),
    [this](const rm_interfaces::msg::GimbalCmd::SharedPtr msg) { this->send(*msg); });
  auto sub2 = node->create_subscription<rm_interfaces::msg::GimbalCmd>(
    "rune_solver/cmd_gimbal",
    rclcpp::SensorDataQoS(),
    [this](const rm_interfaces::msg::GimbalCmd::SharedPtr msg) { this->send(*msg); });
  auto sub3 = node->create_subscription<rm_interfaces::msg::ChassisCmd>(
    "/chassis_cmd",
    rclcpp::SensorDataQoS(),
    [this](const rm_interfaces::msg::ChassisCmd::SharedPtr msg) { this->send(*msg); });
  // auto sub4 = node->create_subscription<std_msgs::msg::Int8>(
  //  "/robot_mode",
  //  rclcpp::SensorDataQoS(),
  // [this](const std_msgs::msg::Int8::SharedPtr msg) {
  //   // 处理整数消息
  //   this->send(*msg);  // 注意：send 也需要接受 std_msgs::msg::Int8
  // });
  return {sub1,sub3};
  // return {sub3, sub4};
}

std::vector<rclcpp::Client<rm_interfaces::srv::SetMode>::SharedPtr> ProtocolInfantry::getClients(
  rclcpp::Node::SharedPtr node) const {
  auto client1 = node->create_client<rm_interfaces::srv::SetMode>("armor_detector/set_mode",
                                                                  rmw_qos_profile_services_default);
  auto client2 = node->create_client<rm_interfaces::srv::SetMode>("armor_solver/set_mode",
                                                                  rmw_qos_profile_services_default);
  return {client1, client2};
}

}  // namespace fyt::serial_driver::protocol
