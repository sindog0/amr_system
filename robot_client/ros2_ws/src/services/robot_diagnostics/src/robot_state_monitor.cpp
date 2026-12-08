#include <cstdio>
#include <chrono>
#include <memory>
#include <cmath>
#include <string>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"




class RobotStatusMonitor : public rclcpp::Node{
  public:
  RobotStatusMonitor()
  : Node("robot_status_monitor")
  {
    battery_subscription_ = create_subscription<sensor_msgs::msg::BatteryState>(
      "/battery_state", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::BatteryState::ConstSharedPtr message){
        lastest_battery_ = message;
      });

    odometry_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odometry/filtered", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr message){
        latest_odometry_ = message;
      });

    status_timer_ = create_wall_timer(
      std::chrono::seconds(1),
      [this](){print_status();});
  }

  private:

  void print_status()
  {
    std::string battery_text = "等待数据";
    std::string charging_text = "等待数据";

    if(lastest_battery_){
      const float percentage = lastest_battery_->percentage;
      battery_text = "未知";
      if(std::isfinite(percentage) && percentage >= 0.0F && percentage<=1.0F){
        battery_text = std::to_string(std::lround(percentage*100.0F)) + "%";
      }
    }

    using Battery = sensor_msgs::msg::BatteryState;
    switch (lastest_battery_->power_supply_status)
    {
    case Battery::POWER_SUPPLY_STATUS_CHARGING:
      charging_text = "充电中";
      break;
    case Battery::POWER_SUPPLY_STATUS_DISCHARGING:
      charging_text = "放电中";
      break;
    case Battery::POWER_SUPPLY_STATUS_NOT_CHARGING:
      charging_text = "未充电";
      break;
    case Battery::POWER_SUPPLY_STATUS_FULL:
      charging_text = "已充满";
      break;
    default:
      charging_text = "未知";
      break;
    }
  

  if (latest_odometry_) {
      const auto & velocity = latest_odometry_->twist.twist;
      RCLCPP_INFO(
        get_logger(), "电量 %s | %s | 前后速度 %.2f m/s | 转向速度 %.2f rad/s",
        battery_text.c_str(), charging_text.c_str(),
        velocity.linear.x, velocity.angular.z);
    } else {
      RCLCPP_INFO(
        get_logger(), "电量 %s | %s | 里程计等待数据",
        battery_text.c_str(), charging_text.c_str());
    }
  }

  
  

  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_subscription_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  sensor_msgs::msg::BatteryState::ConstSharedPtr lastest_battery_;
  nav_msgs::msg::Odometry::ConstSharedPtr latest_odometry_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RobotStatusMonitor>());
  rclcpp::shutdown();
  return 0;
}
