/**
 * @file pi_sensors_publisher.cpp
 * @author Lander Nieto
 * @brief High-performance ROS 2 C++ node with lambda-bound processing loops,
 * real-time calibration arithmetic, and dynamic covariance matrix injection.
 */

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

#include <chrono>
#include <memory>
#include <string>
#include <cmath>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cstring>

using namespace std::chrono_literals;

// Physical Sensitivity Scales
const double ACCEL_SENSITIVITY_2G = (0.061 / 1000.0) * 9.80665; 
const double GYRO_SENSITIVITY_2000DPS = (70.0 / 1000.0) * (3.1415926535 / 180.0); 

#pragma pack(push, 1)
struct FullTelemetryPacket {
    uint8_t startMarker;      
    uint32_t timestamp_us;    
    int16_t acc_sv[3];        
    int16_t gyr_sv[3];        
    int16_t mag[3];           
    uint8_t endMarker;        
};
#pragma pack(pop)

const size_t PACKET_SIZE = sizeof(FullTelemetryPacket);
const size_t CALIBRATION_SAMPLES = 1000; 

class PiSensorSerialBridge : public rclcpp::Node {
public:
    PiSensorSerialBridge() : Node("pi_sensor_publisher"), serial_fd_(-1), in_packet_(false), buffer_index_(0), is_calibrated_(false), sample_count_(0) {
        imu_publisher_ = this->create_publisher<sensor_msgs::msg::Imu>("/pi_sensor_data", 10);

        const std::string serial_port = "/dev/ttyACM0"; 
        if (!setup_serial(serial_port, B921600)) {
            RCLCPP_ERROR(this->get_logger(), "Fatal: Could not open port %s", serial_port.c_str());
            throw std::runtime_error("Serial setup failure");
        }

        RCLCPP_INFO(this->get_logger(), "Hardware Link synced. KEEP ROBOT STILL: Calibrating sensor noise profile...");

        // Initialize accumulators to 0
        for (int i = 0; i < 3; i++) {
            sum_a_[i] = 0.0; sum_sq_a_[i] = 0.0;
            sum_g_[i] = 0.0; sum_sq_g_[i] = 0.0;
        }

        // Bypassing std::bind using a C++17 capturing lambda closure to satisfy rclcpp allocators
        timer_ = this->create_wall_timer(1ms, [this]() { this->serial_polling_loop(); });
    }

    ~PiSensorSerialBridge() {
        if (serial_fd_ != -1) close(serial_fd_);
    }

private:
    bool setup_serial(const std::string& port, speed_t baud) {
        serial_fd_ = open(port.c_str(), O_RDONLY | O_NOCTTY | O_NDELAY);
        if (serial_fd_ == -1) return false;

        struct termios tty;
        if (tcgetattr(serial_fd_, &tty) != 0) return false;

        cfsetospeed(&tty, baud);
        cfsetispeed(&tty, baud);

        tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
        tty.c_cflag |= (CLOCAL | CREAD);
        tty.c_cflag &= ~(PARENB | PARODD);
        tty.c_cflag &= ~CSTOPB;
        tty.c_cflag &= ~CRTSCTS;

        tty.c_lflag &= ~(ECHO | ECHOE | ECHONL | ICANON | ISIG | IEXTEN);
        tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON | IXOFF | IXANY);
        tty.c_oflag &= ~OPOST;

        tcflush(serial_fd_, TCIFLUSH);
        return (tcsetattr(serial_fd_, TCSANOW, &tty) == 0);
    }

    void serial_polling_loop() {
        uint8_t incoming_byte;
        while (read(serial_fd_, &incoming_byte, 1) > 0) {
            if (!in_packet_) {
                if (incoming_byte == 0x02) { 
                    in_packet_ = true; 
                    buffer_[0] = incoming_byte;
                    buffer_index_ = 1;
                }
            } else {
                buffer_[buffer_index_] = incoming_byte;
                buffer_index_++;

                if (buffer_index_ == PACKET_SIZE) {
                    if (buffer_[PACKET_SIZE - 1] == 0x03) { 
                        FullTelemetryPacket packet;
                        std::memcpy(&packet, buffer_, PACKET_SIZE);
                        
                        if (!is_calibrated_) {
                            process_calibration_sample(packet);
                        } else {
                            publish_imu_data(packet);
                        }
                    }
                    in_packet_ = false;
                    buffer_index_ = 0;
                }
            }
        }
    }

    void process_calibration_sample(const FullTelemetryPacket& packet) {
        double val;
        for (int i = 0; i < 3; i++) {
            val = static_cast<double>(packet.acc_sv[i]) * ACCEL_SENSITIVITY_2G;
            sum_a_[i] += val;
            sum_sq_a_[i] += val * val;
        }
        for (int i = 0; i < 3; i++) {
            val = static_cast<double>(packet.gyr_sv[i]) * GYRO_SENSITIVITY_2000DPS;
            sum_g_[i] += val;
            sum_sq_g_[i] += val * val;
        }

        sample_count_++;
        if (sample_count_ >= CALIBRATION_SAMPLES) {
            compute_calibration_metrics();
        }
    }

    void compute_calibration_metrics() {
        double N = static_cast<double>(CALIBRATION_SAMPLES);

        bias_ax_ = sum_a_[0] / N;
        bias_ay_ = sum_a_[1] / N;
        bias_az_ = (sum_a_[2] / N) - 9.80665; 

        bias_gx_ = sum_g_[0] / N;
        bias_gy_ = sum_g_[1] / N;
        bias_gz_ = sum_g_[2] / N;

        var_ax_ = (sum_sq_a_[0] - (sum_a_[0] * sum_a_[0]) / N) / (N - 1);
        var_ay_ = (sum_sq_a_[1] - (sum_a_[1] * sum_a_[1]) / N) / (N - 1);
        var_az_ = (sum_sq_a_[2] - (sum_a_[2] * sum_a_[2]) / N) / (N - 1);

        var_gx_ = (sum_sq_g_[0] - (sum_g_[0] * sum_g_[0]) / N) / (N - 1);
        var_gy_ = (sum_sq_g_[1] - (sum_g_[1] * sum_g_[1]) / N) / (N - 1);
        var_gz_ = (sum_sq_g_[2] - (sum_g_[2] * sum_g_[2]) / N) / (N - 1);

        is_calibrated_ = true;
        RCLCPP_INFO(this->get_logger(), ">> CALIBRATION COMPLETE <<");
        RCLCPP_INFO(this->get_logger(), "Acc Noise Variances -> X: %e | Y: %e | Z: %e", var_ax_, var_ay_, var_az_);
        RCLCPP_INFO(this->get_logger(), "Gyro Noise Variances -> X: %e | Y: %e | Z: %e", var_gx_, var_gy_, var_gz_);
    }

    void publish_imu_data(const FullTelemetryPacket& packet) {
        auto msg = sensor_msgs::msg::Imu();
        msg.header.stamp = this->get_clock()->now();
        msg.header.frame_id = "pi_imu_link";

        msg.linear_acceleration.x = (static_cast<double>(packet.acc_sv[0]) * ACCEL_SENSITIVITY_2G) - bias_ax_;
        msg.linear_acceleration.y = (static_cast<double>(packet.acc_sv[1]) * ACCEL_SENSITIVITY_2G) - bias_ay_;
        msg.linear_acceleration.z = (static_cast<double>(packet.acc_sv[2]) * ACCEL_SENSITIVITY_2G) - bias_az_;

        msg.angular_velocity.x = (static_cast<double>(packet.gyr_sv[0]) * GYRO_SENSITIVITY_2000DPS) - bias_gx_;
        msg.angular_velocity.y = (static_cast<double>(packet.gyr_sv[1]) * GYRO_SENSITIVITY_2000DPS) - bias_gy_;
        msg.angular_velocity.z = (static_cast<double>(packet.gyr_sv[2]) * GYRO_SENSITIVITY_2000DPS) - bias_gz_;

        msg.linear_acceleration_covariance[0] = var_ax_;
        msg.linear_acceleration_covariance[4] = var_ay_;
        msg.linear_acceleration_covariance[8] = var_az_;

        msg.angular_velocity_covariance[0] = var_gx_;
        msg.angular_velocity_covariance[4] = var_gy_;
        msg.angular_velocity_covariance[8] = var_gz_;

        imu_publisher_->publish(msg);
    }

    int serial_fd_;
    bool in_packet_;
    size_t buffer_index_;
    uint8_t buffer_[PACKET_SIZE];
    
    bool is_calibrated_;
    size_t sample_count_;
    
    double sum_a_[3], sum_sq_a_[3];
    double sum_g_[3], sum_sq_g_[3];
    
    double bias_ax_, bias_ay_, bias_az_;
    double bias_gx_, bias_gy_, bias_gz_;
    double var_ax_, var_ay_, var_az_;
    double var_gx_, var_gy_, var_gz_;

    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PiSensorSerialBridge>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
