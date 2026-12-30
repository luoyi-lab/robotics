#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <chrono>
#include <cmath>
#include <vector>
#include <algorithm>
#include <mutex>

class PidNode : public rclcpp::Node
{
public:
  PidNode() : Node("pid_node")
  {
    // 参数声明
    kp_ = this->declare_parameter("kp", 20.0);
    kd_ = this->declare_parameter("kd", 0.6);
    ki_ = this->declare_parameter("ki", 0.0);
    tau_max_ = this->declare_parameter("tau_max", 5.0);
    J_ = this->declare_parameter("J", 0.01);
    b_ = this->declare_parameter("b", 0.05);
    seg_time_ = this->declare_parameter("seg_time", 1.0);

    // 发布/订阅
    pub_cmd_ = this->create_publisher<std_msgs::msg::Float64>("/joint_cmd", 10);
    pub_state_ = this->create_publisher<std_msgs::msg::Float64>("/joint_state", 10);

    sub_ref_ = this->create_subscription<std_msgs::msg::Float64>(
      "/joint_ref", 10,
      std::bind(&PidNode::on_ref, this, std::placeholders::_1));

    sub_wp_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
      "/waypoints", 10,
      std::bind(&PidNode::on_waypoints, this, std::placeholders::_1));

    // 500 Hz 定时器
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(2),
      std::bind(&PidNode::tick, this));

    dt_ = 0.002;
    q_ = 0.0;
    qd_ = 0.0;
    e_prev_ = 0.0;
    I_ = 0.0;
    first_ = true;

    err_sq_sum_ = 0.0;
    err_abs_max_ = 0.0;
    tick_count_ = 0;

    wp_active_ = false;
    wp_hold_ = false;
    hold_val_ = 0.0;
    ref_topic_ = 0.0;
  }

private:
  void on_ref(const std_msgs::msg::Float64::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mtx_);
    ref_topic_ = msg->data;
    // 新 joint_ref 到达时，如果之前 waypoints 在保持，可退出保持
    wp_hold_ = false;
  }

  void on_waypoints(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mtx_);
    if (msg->data.size() < 2) {
      RCLCPP_WARN(this->get_logger(), "waypoints size < 2, ignored");
      return;
    }
    wp_ = msg->data;
    wp_t0_ = this->now();
    wp_active_ = true;
    wp_hold_ = false;
    RCLCPP_INFO(this->get_logger(),
                "got %zu waypoints, start interpolation", wp_.size());
  }

  double current_q_ref(const rclcpp::Time & now)
  {
    std::lock_guard<std::mutex> lock(mtx_);
    if (wp_active_) {
      double t = (now - wp_t0_).seconds();
      double total = (wp_.size() - 1) * seg_time_;
      if (t >= total) {
        wp_active_ = false;
        wp_hold_ = true;
        hold_val_ = wp_.back();
        return hold_val_;
      }
      int i = static_cast<int>(std::floor(t / seg_time_));
      i = std::min(i, static_cast<int>(wp_.size()) - 2);
      double s = (t / seg_time_) - i;
      return wp_[i] + (wp_[i + 1] - wp_[i]) * s;
    }
    if (wp_hold_) {
      return hold_val_;
    }
    return ref_topic_;
  }

  void tick()
  {
    // 1. 取 q_ref
    double q_ref = current_q_ref(this->now());

    // 2. 误差
    double e = q_ref - q_;

    double de;
    if (first_) {
      de = 0.0;
      first_ = false;
    } else {
      de = (e - e_prev_) / dt_;
    }
    I_ += e * dt_;
    e_prev_ = e;

    // 3. PID + clamp
    double tau = kp_ * e + kd_ * de + ki_ * I_;
    tau = std::max(-tau_max_, std::min(tau_max_, tau));

    // 4. 发 /joint_cmd
    std_msgs::msg::Float64 cmd_msg;
    cmd_msg.data = tau;
    pub_cmd_->publish(cmd_msg);

    // 5. 内置假被控对象：J*qdd = tau - b*qd
    double qdd = (tau - b_ * qd_) / J_;
    qd_ += qdd * dt_;
    q_ += qd_ * dt_;

    // 6. 发 /joint_state
    std_msgs::msg::Float64 state_msg;
    state_msg.data = q_;
    pub_state_->publish(state_msg);

    // 7. 误差统计，每 500 拍（1s）打印
    err_sq_sum_ += e * e;
    err_abs_max_ = std::max(err_abs_max_, std::abs(e));
    ++tick_count_;

    if (tick_count_ % 500 == 0) {
      double e_rms = std::sqrt(err_sq_sum_ / 500.0);
      RCLCPP_INFO(this->get_logger(),
                  "e_rms = %.3e rad, e_max = %.3e rad",
                  e_rms, err_abs_max_);
      err_sq_sum_ = 0.0;
      err_abs_max_ = 0.0;
    }
  }

  double kp_, kd_, ki_, tau_max_, J_, b_, seg_time_, dt_;
  double q_, qd_, e_prev_, I_;
  bool first_;

  double err_sq_sum_, err_abs_max_;
  int tick_count_;

  std::mutex mtx_;
  double ref_topic_;
  std::vector<double> wp_;
  rclcpp::Time wp_t0_;
  bool wp_active_;
  bool wp_hold_;
  double hold_val_;

  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_cmd_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_state_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_ref_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_wp_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PidNode>());
  rclcpp::shutdown();
  return 0;
}