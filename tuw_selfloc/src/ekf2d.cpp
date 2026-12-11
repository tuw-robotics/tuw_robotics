#include "tuw_selfloc/ekf2d.hpp"

#include <cmath>

using namespace tuw_selfloc;

double EKF2D::normalize_angle(double a)
{
  a = std::fmod(a + M_PI, 2.0 * M_PI);
  if (a < 0.0) {
    a += 2.0 * M_PI;
  }
  return a - M_PI;
}

void EKF2D::draw()
{
}

void EKF2D::update()
{
}

void EKF2D::init(const Vec3 & mu, const Mat3 & sigma)
{
  mu_ = mu;
  mu_[2] = normalize_angle(mu_[2]);
  sigma_ = 0.5 * (sigma + sigma.transpose());
}

void EKF2D::add_uncertainty(const Mat3 & q)
{
  sigma_ += 0.5 * (q + q.transpose());
}

void EKF2D::predict(const Vec3 & u, const MotionNoise & noise)
{
  const double c = std::cos(mu_[2]);
  const double s = std::sin(mu_[2]);

  // motion model: rotate the increment from the robot into the map frame
  //   x'     = x + c * ux - s * uy
  //   y'     = y + s * ux + c * uy
  //   theta' = theta + utheta
  Vec3 mu = mu_;
  mu[0] += c * u[0] - s * u[1];
  mu[1] += s * u[0] + c * u[1];
  mu[2] = normalize_angle(mu[2] + u[2]);

  // Jacobian of the motion model with respect to the state
  Mat3 G = Mat3::Identity();
  G(0, 2) = -s * u[0] - c * u[1];
  G(1, 2) = c * u[0] - s * u[1];

  // Jacobian of the motion model with respect to the control input
  Mat3 V;
  V << c, -s, 0.0,
       s, c, 0.0,
       0.0, 0.0, 1.0;

  // control noise in the robot frame
  const double d = std::hypot(u[0], u[1]);
  const double r = std::fabs(u[2]);
  const double sigma_trans = noise.alpha3 * d + noise.alpha4 * r;
  const double sigma_rot = noise.alpha1 * r + noise.alpha2 * d;
  const Vec3 m(sigma_trans * sigma_trans, sigma_trans * sigma_trans, sigma_rot * sigma_rot);

  mu_ = mu;
  sigma_ = G * sigma_ * G.transpose() + V * m.asDiagonal() * V.transpose();
  sigma_ = 0.5 * (sigma_ + sigma_.transpose());
}

EKF2D::Measurement EKF2D::expected(const Landmark & landmark) const
{
  const double dx = landmark.pose[0] - mu_[0];
  const double dy = landmark.pose[1] - mu_[1];
  Measurement z;
  z.range = std::hypot(dx, dy);
  z.bearing = normalize_angle(std::atan2(dy, dx) - mu_[2]);
  z.orientation = normalize_angle(landmark.pose[2] - mu_[2]);
  return z;
}

EKF2D::Result EKF2D::correct(const Measurement & z, const Landmark & landmark, const MeasurementNoise & noise, double * mahalanobis2)
{
  const double dx = landmark.pose[0] - mu_[0];
  const double dy = landmark.pose[1] - mu_[1];
  const double q = dx * dx + dy * dy;
  if (q < 1e-6 || !std::isfinite(z.range) || !std::isfinite(z.bearing) || !std::isfinite(z.orientation)) {
    return Result::rejected_invalid;
  }
  const double r = std::sqrt(q);
  const Measurement zhat = expected(landmark);

  // the orientation row is only used if enabled
  const int k = noise.use_orientation ? 3 : 2;

  // innovation
  Eigen::VectorXd nu(k);
  nu[0] = z.range - zhat.range;
  nu[1] = normalize_angle(z.bearing - zhat.bearing);
  if (k == 3) {
    nu[2] = normalize_angle(z.orientation - zhat.orientation);
  }

  // Jacobian of the measurement model with respect to the robot state
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(k, 3);
  H(0, 0) = -dx / r;
  H(0, 1) = -dy / r;
  H(1, 0) = dy / q;
  H(1, 1) = -dx / q;
  H(1, 2) = -1.0;
  if (k == 3) {
    H(2, 2) = -1.0;
  }

  // Jacobian of the measurement model with respect to the landmark pose (uncertain map)
  Eigen::MatrixXd Hm = Eigen::MatrixXd::Zero(k, 3);
  Hm(0, 0) = dx / r;
  Hm(0, 1) = dy / r;
  Hm(1, 0) = -dy / q;
  Hm(1, 1) = dx / q;
  if (k == 3) {
    Hm(2, 2) = 1.0;
  }

  // measurement noise, range noise grows with the measured distance
  const double sigma_range = noise.sigma_range + noise.sigma_range_rel * z.range;
  Eigen::VectorXd qdiag(k);
  qdiag[0] = sigma_range * sigma_range;
  qdiag[1] = noise.sigma_bearing * noise.sigma_bearing;
  if (k == 3) {
    qdiag[2] = noise.sigma_orientation * noise.sigma_orientation;
  }
  const Eigen::MatrixXd R = Eigen::MatrixXd(qdiag.asDiagonal()) + Hm * landmark.cov * Hm.transpose();

  // innovation covariance
  const Eigen::MatrixXd S = H * sigma_ * H.transpose() + R;
  const Eigen::LDLT<Eigen::MatrixXd> S_ldlt(S);
  if (S_ldlt.info() != Eigen::Success || !S_ldlt.isPositive()) {
    return Result::rejected_invalid;
  }

  // gating
  const double d2 = nu.dot(S_ldlt.solve(nu));
  if (mahalanobis2) {
    *mahalanobis2 = d2;
  }
  if (noise.gate > 0.0 && d2 > noise.gate) {
    return Result::rejected_gate;
  }

  // Kalman gain K = Sigma * H^T * S^-1
  const Eigen::MatrixXd K = S_ldlt.solve(H * sigma_).transpose();

  mu_ += K * nu;
  mu_[2] = normalize_angle(mu_[2]);

  // Joseph form keeps the covariance symmetric and positive definite
  const Mat3 I_KH = Mat3::Identity() - K * H;
  sigma_ = I_KH * sigma_ * I_KH.transpose() + K * R * K.transpose();
  sigma_ = 0.5 * (sigma_ + sigma_.transpose());
  return Result::applied;
}
