// Kalman filter of a tracked box: estimates the velocity of an obstacle from its measured boxes.
#pragma once

#include <Eigen/Core>

namespace clustering {

/// Bounding box: upright, rotated about z by yaw, world frame.
struct Box {
    Eigen::Vector3d center;
    Eigen::Vector3d size;  ///< side lengths along the box axes u, w, z
    double yaw;            ///< direction of u in the x-y plane [rad]
};

/// @brief Box from its horizontal axis u and the min / max along its axes u, w, z.
Box toBox(const Eigen::Vector2d& u, const Eigen::Vector3d& lo, const Eigen::Vector3d& hi);

// Tracking of the planes of boxes (constraints)
// x(k) = (6 offsets, 6 offset velocities), faces +u, -u, +v, -v, +w, -w, offsets in the world frame (n.dot(p) + offset = 0)
// A new box axis (yaw) does not restart the filter: the velocity is rotated into the new axes (changeAxis).

class BoxKalmanFilter {
    public:

    BoxKalmanFilter(const Box& box, const double& sigma_a, const double& sigma_m, const double& sigma_v0);
    
    void predict(const double& dt);

    void update(const Box& box);

    void changeAxis(const Box& box);

    const Eigen::VectorXd getState();

    // box from the 6 offsets (opposite of boxToMeas)
    Box getBox();
    // velocity of the box in the world frame
    Eigen::Vector3d getVelocity();

    Eigen::MatrixXd processMatrix(const double& dt);
    Eigen::MatrixXd processNoise(const double& dt);

    Eigen::VectorXd boxToMeas (const Box& box);
    Eigen::MatrixXd kalmanGain();
    double boxVelocity(const double& vel_pos, const double& vel_neg);

    private:
    Eigen::VectorXd x_;
    Eigen::MatrixXd H_;
    Eigen::MatrixXd R_;
    Eigen::MatrixXd P_;
    double sigma_a_;
    double yaw_;
};

}  // namespace clustering
