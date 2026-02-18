// Copyright 2016 Open Source Robotics Foundation, Inc.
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

#include <functional>
#include <memory>
#include <algorithm>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "dynamixel_sdk/dynamixel_sdk.h"
//#include "dynamixel_sdk_custom_interfaces/msg/set_position.hpp"
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>

using std::placeholders::_1;

//rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_vel;

// Control table address for X series (except XL-320)
#define ADDR_OPERATING_MODE 11
#define ADDR_VELOCITY_LIMIT 44
#define ADDR_TORQUE_ENABLE 64
#define ADDR_VELOCITY_I_GAIN 76
#define ADDR_VELOCITY_P_GAIN 78
#define ADDR_GOAL_VELOCITY 104
#define ADDR_GOAL_POSITION 116
#define ADDR_PRESENT_VELOCITY 128
#define ADDR_PRESENT_POSITION 132

// Protocol version
#define PROTOCOL_VERSION 2.0  // Default Protocol version of DYNAMIXEL X series.

// Default setting
#define BAUDRATE 1000000//57600  // Default Baudrate of DYNAMIXEL X series
#define DEVICE_NAME "/dev/ttyUSB0"  // [Linux]: "/dev/ttyUSB*", [Windows]: "COM*"

dynamixel::PortHandler * portHandler;
dynamixel::PacketHandler * packetHandler;

uint8_t dxl_error = 0;
uint32_t goal_position = 0;
// uint32_t velocity_limit = 400;
// uint32_t velocity_limit = 230;
uint32_t velocity_limit = 200;
uint8_t id_Right = 1;
uint8_t id_Left = 2;
uint32_t goal_velocity_Right = 0;
uint32_t goal_velocity_Left = 0;
int dxl_comm_result = COMM_TX_FAIL;
int dxl_comm_result2 = COMM_TX_FAIL;
int change_direction = -1;//change

void setupDynamixel()
{
  // Use Position Control Mode
  dxl_comm_result = packetHandler->write1ByteTxRx(
    portHandler,
    id_Right,
    ADDR_OPERATING_MODE,
    1,
    &dxl_error
  );

  dxl_comm_result2 = packetHandler->write1ByteTxRx(
    portHandler,
    id_Left,
    ADDR_OPERATING_MODE,
    1,
    &dxl_error
  );

  if (dxl_comm_result != COMM_SUCCESS || dxl_comm_result2 != COMM_SUCCESS) {
    RCLCPP_ERROR(rclcpp::get_logger("read_write_node"), "Failed to set Velocity Control Mode.");
  } else {
    RCLCPP_INFO(rclcpp::get_logger("read_write_node"), "Succeeded to set Velocity Control Mode.");
  }

  // Enable Torque of DYNAMIXEL
  dxl_comm_result = packetHandler->write1ByteTxRx(
    portHandler,
    id_Right,
    ADDR_TORQUE_ENABLE,
    1,
    &dxl_error
  );
  dxl_comm_result2 = packetHandler->write1ByteTxRx(
    portHandler,
    id_Left,
    ADDR_TORQUE_ENABLE,
    1,
    &dxl_error
  );

  if (dxl_comm_result != COMM_SUCCESS) {
    RCLCPP_ERROR(rclcpp::get_logger("read_write_node"), "Failed to enable torque.");
  } else {
    RCLCPP_INFO(rclcpp::get_logger("read_write_node"), "Succeeded to enable torque.");
  }
}

class MinimalSubscriber : public rclcpp::Node
{
public:
  MinimalSubscriber()
  : Node("dynamixel_subscriber")
  {
    // パラメータの宣言と初期値設定
    this->declare_parameter("wheel_base", 0.3);  // デフォルト30cm
    this->declare_parameter("max_linear_vel", 1.0);  // 最大前進速度 [m/s]
    this->declare_parameter("max_angular_vel", 2.0); // 最大角速度 [rad/s]
    
    subscription_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
      "cmd_vel_joy", 10, std::bind(&MinimalSubscriber::topic_callback, this, _1));
      
    RCLCPP_INFO(this->get_logger(), "Dynamixel subscriber started");
  }

private:
  void topic_callback(const geometry_msgs::msg::TwistStamped::SharedPtr Twist) const
  {
    // パラメータを取得
    double wheel_base = this->get_parameter("wheel_base").as_double();
    double max_linear_vel = this->get_parameter("max_linear_vel").as_double();
    double max_angular_vel = this->get_parameter("max_angular_vel").as_double();
    
    // 差動駆動ロボット用の速度計算
    // linear.x: 前進/後退速度, angular.z: 回転速度
    double linear_vel = Twist->twist.linear.x;    // 前進/後退速度
    double angular_vel = Twist->twist.angular.z;  // 回転速度
    
    // 速度制限を適用
    linear_vel = std::max(-max_linear_vel, std::min(max_linear_vel, linear_vel));
    angular_vel = std::max(-max_angular_vel, std::min(max_angular_vel, angular_vel));
    
    // 差動駆動の運動学計算
    // 右輪速度 = 前進速度 + (角速度 * ホイールベース / 2)
    // 左輪速度 = 前進速度 - (角速度 * ホイールベース / 2)
    double right_wheel_vel = linear_vel + (angular_vel * wheel_base / 2.0);
    double left_wheel_vel = linear_vel - (angular_vel * wheel_base / 2.0);
    
    // Dynamixel用の速度値に変換
    int32_t right_vel = static_cast<int32_t>(right_wheel_vel * velocity_limit);
    int32_t left_vel = static_cast<int32_t>(left_wheel_vel * velocity_limit);
    
    // 速度制限を適用（安全のため）
    const int32_t max_vel = static_cast<int32_t>(velocity_limit);
    right_vel = std::max(-max_vel, std::min(max_vel, right_vel));
    left_vel = std::max(-max_vel, std::min(max_vel, left_vel));
    
    RCLCPP_DEBUG(this->get_logger(), 
                "Linear: %.3f, Angular: %.3f -> L: %d, R: %d", 
                linear_vel, angular_vel, left_vel, right_vel);
    
    // Dynamixelに速度指令を送信
    int result1 = packetHandler->write4ByteTxRx(
      portHandler,
      id_Right,
      ADDR_GOAL_VELOCITY,
      right_vel * change_direction,
      &dxl_error
    );
    
    int result2 = packetHandler->write4ByteTxRx(
      portHandler,
      id_Left,
      ADDR_GOAL_VELOCITY,
      -left_vel * change_direction,
      &dxl_error
    );
    
    // エラーチェック
    // if (result1 != COMM_SUCCESS || result2 != COMM_SUCCESS) {
    //   RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
    //                       "Failed to write velocity commands to Dynamixel");
    // }
  }
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr subscription_;

};



int main(int argc, char * argv[])
{

  portHandler = dynamixel::PortHandler::getPortHandler(DEVICE_NAME);
  packetHandler = dynamixel::PacketHandler::getPacketHandler(PROTOCOL_VERSION);

  // Open Serial Port
  dxl_comm_result = portHandler->openPort();
  if (dxl_comm_result == false) {
    RCLCPP_ERROR(rclcpp::get_logger("read_write_node"), "Failed to open the port!");
    return -1;
  } else {
    RCLCPP_INFO(rclcpp::get_logger("read_write_node"), "Succeeded to open the port.");
  }

  // Set the baudrate of the serial port (use DYNAMIXEL Baudrate)
  dxl_comm_result = portHandler->setBaudRate(BAUDRATE);
  if (dxl_comm_result == false) {
    RCLCPP_ERROR(rclcpp::get_logger("read_write_node"), "Failed to set the baudrate!");
    return -1;
  } else {
    RCLCPP_INFO(rclcpp::get_logger("read_write_node"), "Succeeded to set the baudrate.");
  }

  setupDynamixel();

  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MinimalSubscriber>());
  rclcpp::shutdown();

  // Disable Torque of DYNAMIXEL
  packetHandler->write1ByteTxRx(
    portHandler,
    id_Right,
    ADDR_TORQUE_ENABLE,
    0,
    &dxl_error
  );
  // Disable Torque of DYNAMIXEL
  packetHandler->write1ByteTxRx(
    portHandler,
    id_Left,
    ADDR_TORQUE_ENABLE,
    0,
    &dxl_error
  );
  return 0;
}
