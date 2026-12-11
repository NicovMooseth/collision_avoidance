#include "clustering/kf.hpp"

#include <Eigen/Cholesky>

namespace clustering {

KalmanFilter::KalmanFilter(const Eigen::MatrixXd& C, const Eigen::MatrixXd& R, double sigma_a,
                           const Eigen::VectorXd& x0, const Eigen::MatrixXd& P0)
    : C_(C), R_(R), sigma_a_(sigma_a), x_(x0), P_(P0) {}

void KalmanFilter::predict(double dt) {
    const Eigen::MatrixXd A = transitionMatrix(dt);
    x_ = A * x_;
    P_ = A * P_ * A.transpose() + processNoise(dt);
}

void KalmanFilter::update(const Eigen::VectorXd& y) {
    const Eigen::VectorXd innovation = y - C_ * x_;
    const Eigen::MatrixXd S = C_ * P_ * C_.transpose() + R_;  // innovation covariance
    // K = P C^T S^-1, computed as K^T = S^-1 (C P) since S and P are symmetric
    const Eigen::MatrixXd K = S.ldlt().solve(C_ * P_).transpose();

    x_ += K * innovation;
    // Joseph form: keeps P symmetric and positive semi-definite
    const Eigen::MatrixXd I_KC = Eigen::MatrixXd::Identity(P_.rows(), P_.cols()) - K * C_;
    P_ = I_KC * P_ * I_KC.transpose() + K * R_ * K.transpose();
}

double KalmanFilter::innovationDistance(const Eigen::VectorXd& y) const {
    const Eigen::VectorXd innovation = y - C_ * x_;
    const Eigen::MatrixXd S = C_ * P_ * C_.transpose() + R_;
    return innovation.dot(S.ldlt().solve(innovation));
}

Eigen::MatrixXd KalmanFilter::transitionMatrix(double dt) {
    Eigen::MatrixXd A = Eigen::MatrixXd::Identity(6, 6);
    A.topRightCorner(3, 3) = dt * Eigen::MatrixXd::Identity(3, 3);
    return A;
}

Eigen::MatrixXd KalmanFilter::processNoise(double dt) const {
    Eigen::MatrixXd G(6, 3);
    G.topRows(3) = 0.5 * dt * dt * Eigen::MatrixXd::Identity(3, 3);
    G.bottomRows(3) = dt * Eigen::MatrixXd::Identity(3, 3);
    return sigma_a_ * sigma_a_ * G * G.transpose();
}

}  // namespace clustering
