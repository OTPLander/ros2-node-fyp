#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "pi_serial_bridge/serial_link.hpp"
#include "pi_serial_bridge/ekf.hpp"
#include <chrono>
#include <memory>
#include <cmath>
#include <vector>
#include <fstream>
#include <string>

using namespace std::chrono_literals;

const double ACCEL_SENSITIVITY_2G = (0.061 / 1000.0) * 9.80665;
const double GYRO_SENSITIVITY_2000DPS = (70.0 / 1000.0) * (3.1415926535 / 180.0);
const double WHEEL_BASE_METERS = 0.35;
const size_t CALIBRATION_SAMPLES = 1000;

class PiSensorSerialBridge : public rclcpp::Node {
public:
  PiSensorSerialBridge() : Node("pi_sensor_publisher"), is_calibrated_(false), sample_count_(0), timing_capture_done_(false) {
    predict_us_samples_.reserve(TIMING_SAMPLE_COUNT);
    this->declare_parameter<std::string>("timing_output_path", "/tmp/predict_timing.csv");
    timing_output_path_ = this->get_parameter("timing_output_path").as_string();

    odom_publisher_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    joint_subscriber_ = this->create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", 10, std::bind(&PiSensorSerialBridge::joint_states_callback, this, std::placeholders::_1));
    
    if (!serial_.initialize("/dev/ttyACM0", B921600)) { 
        RCLCPP_ERROR(this->get_logger(), "Serial offline. Standing by for hardware connection..."); 
    }
    
    for (int i = 0; i < 3; i++) { 
        sum_a_[i] = 0.0; sum_sq_a_[i] = 0.0; sum_g_[i] = 0.0; sum_sq_g_[i] = 0.0; 
    }
    
    last_prediction_time_ = this->get_clock()->now();
    timer_ = this->create_wall_timer(1ms, [this]() { this->execution_loop(); });
  }

private:
  void execution_loop() {
    TelemetryPacket packet;
    if (serial_.read_packet(packet)) {
      if (!is_calibrated_) process_calibration(packet); else process_ekf(packet);
    }
  }

  void process_calibration(const TelemetryPacket& packet) {
    double val;
    for (int i = 0; i < 3; i++) {
      val = static_cast<double>(packet.acc_raw[i]) * ACCEL_SENSITIVITY_2G; sum_a_[i] += val; sum_sq_a_[i] += val * val;
      val = static_cast<double>(packet.gyr_raw[i]) * GYRO_SENSITIVITY_2000DPS; sum_g_[i] += val; sum_sq_g_[i] += val * val;
    }
    sample_count_++;
    if (sample_count_ >= CALIBRATION_SAMPLES) {
      double N = static_cast<double>(CALIBRATION_SAMPLES);
      bias_ax_ = sum_a_[0] / N; bias_ay_ = sum_a_[1] / N; bias_gz_ = sum_g_[2] / N;
      double var_ax = (sum_sq_a_[0] - (sum_a_[0] * sum_a_[0]) / N) / (N - 1);
      double var_ay = (sum_sq_a_[1] - (sum_a_[1] * sum_a_[1]) / N) / (N - 1);
      double var_gz = (sum_sq_g_[2] - (sum_g_[2] * sum_g_[2]) / N) / (N - 1);
      ekf_.init(var_ax, var_ay, var_gz); is_calibrated_ = true;
      RCLCPP_INFO(this->get_logger(), ">> EKF INITIALIZED & CALIBRATED <<");
    }
  }

  void process_ekf(const TelemetryPacket& packet) {
    rclcpp::Time current_time = this->get_clock()->now();
    double dt = (current_time - last_prediction_time_).seconds();
    last_prediction_time_ = current_time;
    if (dt <= 0.0 || dt > 0.1) return;
    
    double ax = (static_cast<double>(packet.acc_raw[0]) * ACCEL_SENSITIVITY_2G) - bias_ax_;
    double ay = (static_cast<double>(packet.acc_raw[1]) * ACCEL_SENSITIVITY_2G) - bias_ay_;
    double wz = (static_cast<double>(packet.gyr_raw[2]) * GYRO_SENSITIVITY_2000DPS) - bias_gz_;
    
    if (!timing_capture_done_) {
        auto t0 = std::chrono::steady_clock::now();
        ekf_.predict(ax, ay, wz, dt);
        auto t1 = std::chrono::steady_clock::now();
        
        predict_us_samples_.push_back(
            std::chrono::duration<double, std::micro>(t1 - t0).count());
            
        if (predict_us_samples_.size() >= TIMING_SAMPLE_COUNT) {
            dump_timing_csv();
            timing_capture_done_ = true;
        }
    } else {
        ekf_.predict(ax, ay, wz, dt);
    }
    
    publish_odometry(current_time);
  }

  void joint_states_callback(const sensor_msgs::msg::JointState::SharedPtr msg) {
    if (!is_calibrated_) return;
    double v_left = 0.0, v_right = 0.0; bool l_ok = false, r_ok = false;
    for (size_t i = 0; i < msg->name.size(); i++) {
      if (msg->name[i] == "left_wheel_joint") { v_left = msg->velocity[i]; l_ok = true; }
      else if (msg->name[i] == "right_wheel_joint") { v_right = msg->velocity[i]; r_ok = true; }
    }
    if (l_ok && r_ok) ekf_.correct(v_left, v_right, WHEEL_BASE_METERS);
  }

  void publish_odometry(const rclcpp::Time& stamp) {
    auto msg = nav_msgs::msg::Odometry();
    msg.header.stamp = stamp; msg.header.frame_id = "odom"; msg.child_frame_id = "base_link";
    msg.pose.pose.position.x = ekf_.get_px(); msg.pose.pose.position.y = ekf_.get_py();
    double half_yaw = ekf_.get_theta() * 0.5;
    msg.pose.pose.orientation.z = std::sin(half_yaw); msg.pose.pose.orientation.w = std::cos(half_yaw);
    msg.twist.twist.linear.x = ekf_.get_vx(); msg.twist.twist.linear.y = ekf_.get_vy(); msg.twist.twist.angular.z = ekf_.get_wz();
    Eigen::MatrixXd P = ekf_.get_covariance();
    msg.pose.covariance[0] = P(0, 0); msg.pose.covariance[7] = P(1, 1); msg.pose.covariance[35] = P(2, 2);
    odom_publisher_->publish(msg);
  }

  void dump_timing_csv() {
    std::ofstream f(timing_output_path_);
    f << "predict_us\n";
    for (double v : predict_us_samples_) {
        f << v << "\n";
    }
    f.close();
    RCLCPP_INFO(this->get_logger(), 
                ">> Timing capture complete: %zu samples written to %s <<", 
                predict_us_samples_.size(), timing_output_path_.c_str());
  }

  SerialLink serial_; 
  ExtendedKalmanFilter ekf_;
  bool is_calibrated_; 
  size_t sample_count_;
  double sum_a_[3], sum_sq_a_[3], sum_g_[3], sum_sq_g_[3]; double bias_ax_, bias_ay_, bias_gz_;
  rclcpp::Time last_prediction_time_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_subscriber_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::vector<double> predict_us_samples_;
  static constexpr size_t TIMING_SAMPLE_COUNT = 10000;
  bool timing_capture_done_;
  std::string timing_output_path_;
};

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PiSensorSerialBridge>());
  rclcpp::shutdown();
  return 0;
}