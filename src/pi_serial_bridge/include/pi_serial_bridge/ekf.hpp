/**
 * @file ekf.hpp
 * @brief Pure mathematical class for the Unified Extended Kalman Filter using Eigen.
 */

#ifndef PI_SERIAL_BRIDGE__EKF_HPP_
#define PI_SERIAL_BRIDGE__EKF_HPP_

#include <Eigen/Dense>

class ExtendedKalmanFilter {
public:
    ExtendedKalmanFilter();
    ~ExtendedKalmanFilter();

    void init(double var_ax, double var_ay, double var_gz);
    void predict(double ax, double ay, double wz, double dt);
    void correct(double v_left, double v_right, double wheelbase);

    // Getters for state variables
    double get_px() const { return x_(0); }
    double get_py() const { return x_(1); }
    double get_theta() const { return x_(2); }
    double get_vx() const { return x_(3); }
    double get_vy() const { return x_(4); }
    double get_wz() const { return x_(5); }

    Eigen::MatrixXd get_covariance() const { return P_; }

private:
    void normalize_theta();

    Eigen::VectorXd x_; // State vector: [px, py, theta, vx, vy, wz]
    Eigen::MatrixXd P_; // State covariance
    Eigen::MatrixXd Q_; // Process noise covariance
    Eigen::MatrixXd R_; // Measurement noise covariance
};

#endif // PI_SERIAL_BRIDGE__EKF_HPP_
