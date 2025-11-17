#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/bool.hpp>
#include <mavros_msgs/msg/manual_control.hpp>
#include <algorithm>
#include <chrono>

using namespace std::chrono_literals;

class ManualControlBridge : public rclcpp::Node {
public:
  ManualControlBridge() : Node("manual_control_bridge") {
    // Parameters
    rate_hz_      = this->declare_parameter<double>("rate_hz", 20.0);
    timeout_sec_  = this->declare_parameter<double>("timeout_sec", 0.5);
    scale_lin_    = this->declare_parameter<double>("scale_linear", 1000.0);  // m/s → [-1000,1000]
    scale_ang_    = this->declare_parameter<double>("scale_angular", 1000.0); // rad/s → [-1000,1000]
    enable_start_ = this->declare_parameter<bool>("enable_on_start", true);

    enabled_ = enable_start_;

    pub_ = this->create_publisher<mavros_msgs::msg::ManualControl>(
      "/mavros/manual_control/send", rclcpp::QoS(10));
	
		last_cmd_time_ = this->get_clock()->now();		

    sub_twist_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", rclcpp::QoS(10),
      [this](const geometry_msgs::msg::Twist::SharedPtr msg){
        last_cmd_time_ = this->get_clock()->now();;
        last_x_ = clamp_i(static_cast<int>(std::round(msg->linear.x  * scale_lin_)));
        last_y_ = clamp_i(static_cast<int>(std::round(msg->linear.y  * scale_lin_)));
        last_z_ = clamp_i(static_cast<int>(std::round(msg->linear.z  * scale_lin_)));
        last_r_ = clamp_i(static_cast<int>(std::round(msg->angular.z * scale_ang_)));
      });

    sub_enable_ = this->create_subscription<std_msgs::msg::Bool>(
      "/manual_bridge/enable", rclcpp::QoS(10),
      [this](const std_msgs::msg::Bool::SharedPtr msg){
        enabled_ = msg->data;
        RCLCPP_INFO(get_logger(), "Manual bridge %s", enabled_ ? "ENABLED" : "DISABLED");
      });

    timer_ = this->create_wall_timer(
      std::chrono::duration<double>(1.0 / std::max(1.0, rate_hz_)),
      std::bind(&ManualControlBridge::tick, this));

    RCLCPP_INFO(get_logger(), "manual_control_bridge started (%.1f Hz, timeout=%.2fs)",
                rate_hz_, timeout_sec_);
  }

private:
  static int16_t clamp_i(int v) {
    if (v >  1000) return 1000;
    if (v < -1000) return -1000;
    return static_cast<int16_t>(v);
  }

  void tick() {
    // デッドマン：一定時間 cmd が来なければニュートラル
    const bool timed_out = (this->get_clock()->now() - last_cmd_time_).seconds() > timeout_sec_;
    mavros_msgs::msg::ManualControl m;

    if (!enabled_ || timed_out) {
      m.x = 0; m.y = 0; m.z = 0; m.r = 0; m.buttons = 0;
    } else {
      m.x = last_x_;
      m.y = last_y_;
      m.z = last_z_;
      m.r = last_r_;
      m.buttons = 0;
    }
    pub_->publish(m);
  }

  rclcpp::Publisher<mavros_msgs::msg::ManualControl>::SharedPtr pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_twist_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_enable_;
  rclcpp::TimerBase::SharedPtr timer_;

  double rate_hz_, timeout_sec_, scale_lin_, scale_ang_;
  bool enable_start_{true}, enabled_{true};

//  rclcpp::Time last_cmd_time_{rclcpp::Time(0,0,RCL_SYSTEM_TIME)};
	rclcpp::Time last_cmd_time_;
  int16_t last_x_{0}, last_y_{0}, last_z_{0}, last_r_{0};
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ManualControlBridge>());
  rclcpp::shutdown();
  return 0;
}

