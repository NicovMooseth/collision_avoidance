#pragma once

#include <Eigen/Core>

namespace clustering {

/// State x = [px, py, pz, vx, vy, vz], world frame.
///
/// Process model:      x_{k+1} = A(dt) x_k + G(dt) v_k,   v_k ~ N(0, sigma_a^2 I)  (acceleration noise)
///   A = [I  dt*I]      G = [0.5*dt^2*I]      Q = sigma_a^2 G G^T
///       [0     I]          [     dt*I ]
/// Measurement model:  y_k = C x_k + w_k,               w_k ~ N(0, R)
class KalmanFilter {
    public:
    /// @param C       measurement matrix ([I 0] for a position measurement)
    /// @param R       measurement noise covariance
    /// @param sigma_a standard deviation of the acceleration process noise [m/s^2]
    /// @param x0      initial state (6)
    /// @param P0      initial state covariance (6x6)
    KalmanFilter(const Eigen::MatrixXd& C, const Eigen::MatrixXd& R, double sigma_a,
                 const Eigen::VectorXd& x0, const Eigen::MatrixXd& P0);

    // prediction step (S1)
    void predict(double dt);

    // measurement step (S2)
    void update(const Eigen::VectorXd& y);

    /// Squared Mahalanobis distance of measurement y to the predicted measurement: innovation^T S^-1 innovation.
    /// Chi-squared distributed with dim(y) degrees of freedom if y fits the model (gate against outliers).
    double innovationDistance(const Eigen::VectorXd& y) const;

    // current estimate
    const Eigen::VectorXd& state() const { return x_; }
    const Eigen::MatrixXd& covariance() const { return P_; }

    private:
        static Eigen::MatrixXd transitionMatrix(double dt);
        Eigen::MatrixXd processNoise(double dt) const;

        Eigen::MatrixXd C_, R_;
        double sigma_a_;
        Eigen::VectorXd x_;
        Eigen::MatrixXd P_;
};

}  // namespace clustering
