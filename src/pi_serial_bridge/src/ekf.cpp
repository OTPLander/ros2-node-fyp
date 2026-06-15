#include "pi_serial_bridge/ekf.hpp"
#include <cmath>
ExtendedKalmanFilter::ExtendedKalmanFilter() {
  x_ = Eigen::VectorXd::Zero(6); P_ = Eigen::MatrixXd::Identity(6, 6) * 0.1;
  Q_ = Eigen::MatrixXd::Zero(6, 6); R_ = Eigen::MatrixXd::Zero(2, 2);
  R_(0, 0) = 0.01; R_(1, 1) = 0.01;
}
ExtendedKalmanFilter::~ExtendedKalmanFilter() {}
void ExtendedKalmanFilter::init(double var_ax, double var_ay, double var_gz) {
  Q_(0, 0) = 1e-4; Q_(1, 1) = 1e-4; Q_(2, 2) = var_gz; Q_(3, 3) = var_ax; Q_(4, 4) = var_ay; Q_(5, 5) = var_gz;
}
void ExtendedKalmanFilter::predict(double ax, double ay, double wz, double dt) {
  double theta = x_(2); double vx = x_(3); double vy = x_(4);
  double cos_t = std::cos(theta); double sin_t = std::sin(theta);
  x_(0) += (vx * cos_t - vy * sin_t) * dt + 0.5 * ax * cos_t * dt * dt;
  x_(1) += (vx * sin_t + vy * cos_t) * dt + 0.5 * ax * sin_t * dt * dt;
  x_(2) += wz * dt; x_(3) += ax * dt; x_(4) += ay * dt; x_(5) = wz;
  normalize_theta();
  Eigen::MatrixXd F = Eigen::MatrixXd::Identity(6, 6);
  F(0, 2) = -(vx * sin_t + vy * cos_t) * dt; F(0, 3) = cos_t * dt; F(0, 4) = -sin_t * dt;
  F(1, 2) = (vx * cos_t - vy * sin_t) * dt; F(1, 3) = sin_t * dt; F(1, 4) = cos_t * dt;
  F(2, 5) = dt; F(5, 5) = 0.0;
  P_ = F * P_ * F.transpose() + Q_ * dt;
}
void ExtendedKalmanFilter::correct(double v_left, double v_right, double wheelbase) {
  Eigen::VectorXd z(2); z(0) = v_left; z(1) = v_right;
  double vx = x_(3); double wz = x_(5);
  Eigen::VectorXd h_x(2);
  h_x(0) = vx - (wheelbase / 2.0) * wz; h_x(1) = vx + (wheelbase / 2.0) * wz;
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(2, 6);
  H(0, 3) = 1.0; H(0, 5) = -wheelbase / 2.0; H(1, 3) = 1.0; H(1, 5) = wheelbase / 2.0;
  Eigen::MatrixXd S = H * P_ * H.transpose() + R_;
  Eigen::MatrixXd K = P_ * H.transpose() * S.inverse();
  Eigen::VectorXd innovation = z - h_x; x_ += K * innovation;
  P_ = (Eigen::MatrixXd::Identity(6, 6) - K * H) * P_;
  normalize_theta();
}
void ExtendedKalmanFilter::normalize_theta() { x_(2) = std::atan2(std::sin(x_(2)), std::cos(x_(2))); }
