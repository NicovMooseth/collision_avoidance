#include "clustering/box_kalman_filter.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>

namespace clustering {

Box toBox(const Eigen::Vector2d& u, const Eigen::Vector3d& lo, const Eigen::Vector3d& hi) {
    const Eigen::Vector3d middle = 0.5 * (lo + hi);
    Box box;
    box.center << u * middle(0) + Eigen::Vector2d(-u.y(), u.x()) * middle(1), middle(2);
    box.size = hi - lo;
    box.yaw = std::atan2(u.y(), u.x());
    return box;
}

BoxKalmanFilter::BoxKalmanFilter(const Box& box, const double& sigma_a, const double& sigma_m, const double& sigma_v0) {
    x_ = Eigen::VectorXd::Zero(12);
    x_.head(6) = boxToMeas(box);
    H_ = Eigen::MatrixXd::Zero(6, 12);
    H_.leftCols(6).setIdentity();
    R_ = Eigen::MatrixXd::Identity(6, 6) * sigma_m * sigma_m;
    P_ = Eigen::MatrixXd::Zero(12, 12);
    P_.topLeftCorner(6, 6) = R_;
    P_.bottomRightCorner(6, 6) = Eigen::MatrixXd::Identity(6, 6) * sigma_v0 * sigma_v0;
    sigma_a_ = sigma_a;
    yaw_ = box.yaw;
}

void BoxKalmanFilter::predict(const double& dt) {
    const Eigen::MatrixXd A = processMatrix(dt);
    x_ = A * x_;
    P_ = A * P_ * A.transpose() + processNoise(dt);
}

void BoxKalmanFilter::update(const Box& box){
    // the box has new axes: the old offsets can not be compared with the new ones
    if (std::abs(box.yaw - yaw_) > 1e-6) {
        changeAxis(box);
        return;
    }

    // get the offsets of the box in the world frame
    const Eigen::VectorXd meas = boxToMeas(box);

    const Eigen::MatrixXd K = kalmanGain();

    x_ = x_ + K * (meas - H_ * x_);
    P_ = (Eigen::MatrixXd::Identity(12, 12) - K * H_) * P_;
}

void BoxKalmanFilter::changeAxis(const Box& box) {
    // velocity of the box along the old axes u, v, w
    // the offset of a +face gets smaller when the box moves in +direction: minus sign
    Eigen::Vector3d vel_old;
    vel_old(0) = boxVelocity(-x_(6), x_(7));
    vel_old(1) = boxVelocity(-x_(8), x_(9));
    vel_old(2) = boxVelocity(-x_(10), x_(11));

    // old axes -> world frame -> new axes
    const Eigen::Matrix3d rot_old = Eigen::AngleAxisd(yaw_, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Matrix3d rot_new = Eigen::AngleAxisd(box.yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Vector3d vel_world = rot_old * vel_old;
    const Eigen::Vector3d vel_new = rot_new.transpose() * vel_world;

    // offsets from the new box, velocities from the old state
    x_.head(6) = boxToMeas(box);
    x_(6) = -vel_new(0);
    x_(7) = vel_new(0);
    x_(8) = -vel_new(1);
    x_(9) = vel_new(1);
    x_(10) = -vel_new(2);
    x_(11) = vel_new(2);

    // offsets: uncertainty of one measurement, velocities: keep their uncertainty
    P_.topLeftCorner(6, 6) = R_;
    P_.topRightCorner(6, 6) = Eigen::MatrixXd::Zero(6, 6);
    P_.bottomLeftCorner(6, 6) = Eigen::MatrixXd::Zero(6, 6);

    yaw_ = box.yaw;
}

double BoxKalmanFilter::boxVelocity(const double& vel_pos, const double& vel_neg) {
    // both faces move in + direction: take the slower one
    if (vel_pos > 0.0 && vel_neg > 0.0) {
        return std::min(vel_pos, vel_neg);
    }
    // both faces move in - direction: take the slower one (closer to 0)
    if (vel_pos < 0.0 && vel_neg < 0.0) {
        return std::max(vel_pos, vel_neg);
    }
    // the faces move apart or together: the box changes its size, it does not move
    return 0.0;
}

const Eigen::VectorXd BoxKalmanFilter::getState() {
    return x_;
}

Box BoxKalmanFilter::getBox() {
    const Eigen::Matrix3d rot = Eigen::AngleAxisd(yaw_, Eigen::Vector3d::UnitZ()).toRotationMatrix();

    // position of the faces along u, v, w: offset = -position for the + faces
    const Eigen::Vector3d face_pos(-x_(0), -x_(2), -x_(4));
    const Eigen::Vector3d face_neg(x_(1), x_(3), x_(5));

    Box box;
    box.center = rot * (0.5 * (face_pos + face_neg));
    box.size = face_pos - face_neg;
    box.yaw = yaw_;
    return box;
}

Eigen::Vector3d BoxKalmanFilter::getVelocity() {
    const Eigen::Matrix3d rot = Eigen::AngleAxisd(yaw_, Eigen::Vector3d::UnitZ()).toRotationMatrix();

    Eigen::Vector3d vel_uvw;
    vel_uvw(0) = boxVelocity(-x_(6), x_(7));
    vel_uvw(1) = boxVelocity(-x_(8), x_(9));
    vel_uvw(2) = boxVelocity(-x_(10), x_(11));
    return rot * vel_uvw;
}

Eigen::MatrixXd BoxKalmanFilter::kalmanGain() {
    const Eigen::MatrixXd K = P_ * H_.transpose() * (H_ * P_ * H_.transpose() + R_).inverse();
    return K;
}

Eigen::VectorXd BoxKalmanFilter::boxToMeas (const Box& box) {
    const Eigen::Matrix3d rot = Eigen::AngleAxisd(box.yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();

    // center of the box along u, v, w (origin of uvw is world origin), measured from the world origin: (u.dot(center), v.dot(center), w.dot(center))
    const Eigen::Vector3d center_uvw = rot.transpose() * box.center;

    // offsets of the planes in the world frame: n.dot(p) + offset = 0, > 0 outside the box
    const double u_offset = -(center_uvw.x() + 0.5 * box.size.x());
    const double v_offset = -(center_uvw.y() + 0.5 * box.size.y());
    const double w_offset = -(center_uvw.z() + 0.5 * box.size.z());
    // opposite faces, normals -u, -v, -w
    const double u_offset_neg = center_uvw.x() - 0.5 * box.size.x();
    const double v_offset_neg = center_uvw.y() - 0.5 * box.size.y();
    const double w_offset_neg = center_uvw.z() - 0.5 * box.size.z();

    // one offset per row
    Eigen::Vector<double, 6> meas;
    meas(0) = u_offset;
    meas(1) = u_offset_neg;
    meas(2) = v_offset;
    meas(3) = v_offset_neg;
    meas(4) = w_offset;
    meas(5) = w_offset_neg;

    return meas;
}

Eigen::MatrixXd BoxKalmanFilter::processMatrix(const double& dt) {
    Eigen::MatrixXd A = Eigen::MatrixXd::Identity(12, 12);
    A.topRightCorner(6, 6) = Eigen::MatrixXd::Identity(6, 6) * dt;
    return A;
}

Eigen::MatrixXd BoxKalmanFilter::processNoise(const double& dt) {
    Eigen::MatrixXd G = Eigen::MatrixXd::Zero(12, 6);
    G.topRows(6) = 0.5 * dt * dt * Eigen::MatrixXd::Identity(6, 6);
    G.bottomRows(6) = dt * Eigen::MatrixXd::Identity(6, 6);
    Eigen::MatrixXd Q = G * G.transpose() * sigma_a_ * sigma_a_;
    return Q;
}

}  // namespace clustering
