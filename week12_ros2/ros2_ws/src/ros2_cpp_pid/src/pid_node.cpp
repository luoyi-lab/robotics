// W12 Day 4 · C++ PID 节点（2 关节，真反馈）
//
// Day 3：单关节 + 内置「假被控对象」 J·qdd = tau − b·qd
// Day 4：2 关节（FL_hip / FL_knee），反馈来自 sim_node 的 /joint_state
//
// 订阅：/joint_ref   (std_msgs/Float64MultiArray, 2 个参考角)
//       /joint_state (sensor_msgs/JointState, position)
// 500 Hz timer → PID → 发 /joint_cmd (std_msgs/Float64MultiArray, [tau1, tau2])

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <mutex>

class PidNode : public rclcpp::Node
{
public:
  PidNode() : Node("pid_node")
  {
    // 参数（换 2 关节 + 有通信延迟 → 不要用昨天的 20/0.6）
    kp_ = this->declare_parameter("kp", 10.0);
    kd_ = this->declare_parameter("kd", 0.5);
    ki_ = this->declare_parameter("ki", 10.0);
    tau_max_ = this->declare_parameter("tau_max", 20.0);

    pub_cmd_ =
      this->create_publisher<std_msgs::msg::Float64MultiArray>("/joint_cmd", 10);

    sub_ref_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
      "/joint_ref", 10,
      std::bind(&PidNode::on_ref, this, std::placeholders::_1));
    sub_state_ = this->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_state", 10,
      std::bind(&PidNode::on_state, this, std::placeholders::_1));

    // 500 Hz 定时器
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(2),
      std::bind(&PidNode::tick, this));

    dt_ = 0.002;
    q_ref_ = {0.0, 0.0};
    q_ = {0.0, 0.0};
    e_prev_ = {0.0, 0.0};
    I_ = {0.0, 0.0};
    first_ = true;
    err_sq_sum_ = {0.0, 0.0};
    err_abs_max_ = {0.0, 0.0};
    tick_count_ = 0;
  }

private:
  void on_ref(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mtx_);
    if (msg->data.size() >= 2) {
      q_ref_[0] = msg->data[0];
      q_ref_[1] = msg->data[1];
    }
  }

  void on_state(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mtx_);
    if (msg->position.size() >= 2) {
      q_[0] = msg->position[0];
      q_[1] = msg->position[1];
    }
  }

  void tick()
  {
    std::array<double, 2> q_ref, q;
    {
      std::lock_guard<std::mutex> lock(mtx_);
      q_ref = q_ref_;
      q = q_;
    }

    std_msgs::msg::Float64MultiArray cmd;
    cmd.data.resize(2);

    for (int i = 0; i < 2; ++i) {
      double e = q_ref[i] - q[i];
      double de = first_ ? 0.0 : (e - e_prev_[i]) / dt_;
      I_[i] += e * dt_;
      e_prev_[i] = e;

      double tau = kp_ * e + kd_ * de + ki_ * I_[i];
      tau = std::max(-tau_max_, std::min(tau_max_, tau));
      cmd.data[i] = tau;

      err_sq_sum_[i] += e * e;
      err_abs_max_[i] = std::max(err_abs_max_[i], std::abs(e));
    }
    first_ = false;

    pub_cmd_->publish(cmd);

    ++tick_count_;
    if (tick_count_ % 500 == 0) {
      RCLCPP_INFO(this->get_logger(),
                  "e_rms = [%.3e, %.3e]  e_max = [%.3e, %.3e] rad  tau = [%+.2f, %+.2f]",
                  std::sqrt(err_sq_sum_[0] / 500.0),
                  std::sqrt(err_sq_sum_[1] / 500.0),
                  err_abs_max_[0], err_abs_max_[1],
                  cmd.data[0], cmd.data[1]);
      err_sq_sum_ = {0.0, 0.0};
      err_abs_max_ = {0.0, 0.0};
    }
  }

  double kp_, kd_, ki_, tau_max_, dt_;
  std::array<double, 2> q_ref_, q_, e_prev_, I_, err_sq_sum_, err_abs_max_;
  bool first_;
  int tick_count_;

  std::mutex mtx_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_cmd_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_ref_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_state_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PidNode>());
  rclcpp::shutdown();
  return 0;
}
