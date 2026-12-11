#include "clustering/clustering.hpp"

#include <Eigen/Core>
#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace clustering {

// Is point p inside the convex region of the half-planes?
// The region is the intersection of the obstacle sides of its half-planes (HalfPlane convention, half_plane.hpp):
// normals point out of the obstacle towards free space, free side normal.dot(x) + offset >= 0.
// eps [m] inflates the region: points up to eps outside it count as inside.
bool insideObstacle(const std::vector<HalfPlane>& planes, const Eigen::Vector3d& p, const double eps) {
    for (const auto& hp : planes)
        if (hp.normal.dot(p) + hp.offset > eps) // on the free side of one plane -> outside the obstacle
            return false;
    return true;
}

bool insideObstacle(const MapObstacle& obstacle, const Eigen::Vector3d& p, const double eps) {
    return insideObstacle(obstacle.planes, p, eps);
}

bool insideObstacle(const LidarObstacle& obstacle, const Eigen::Vector3d& p, const double eps) {
    return insideObstacle(obstacle.planes, p, eps);
}

namespace {

// the same loop for both obstacle vectors (std::vector<MapObstacle>, std::vector<LidarObstacle>)
template <typename ObstacleT>
bool insideAny(const std::vector<ObstacleT>& obstacles, const Eigen::Vector3d& p, const double eps) {
    for (const ObstacleT& obstacle : obstacles) {
        if (insideObstacle(obstacle, p, eps)) {
            return true;
        }
    }
    return false;
}

}  // namespace

bool insideAnyObstacle(const MapObstacles& obstacles, const Eigen::Vector3d& p, const double eps) {
    return insideAny(obstacles.map_obstacle, p, eps);
}

bool insideAnyObstacle(const LidarObstacles& obstacles, const Eigen::Vector3d& p, const double eps) {
    return insideAny(obstacles.lidar_obstacles, p, eps);
}

std::vector<bool> knownPointMask(const MapObstacles& obstacles, const std::vector<Eigen::Vector3d>& points,
                                 const double margin) {
    std::vector<bool> known(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
        known[i] = insideAnyObstacle(obstacles, points[i], margin);
    }
    return known;
}

// BOX FIT

Eigen::Vector2d horizontalMainAxis(const std::vector<Eigen::Vector3d>& points) {
    Eigen::Vector2d mean = Eigen::Vector2d::Zero();
    for (const auto& p : points) {
        mean += p.head<2>();
    }
    mean /= static_cast<double>(points.size());
    Eigen::Matrix2d cov = Eigen::Matrix2d::Zero();
    for (const auto& p : points) {
        const Eigen::Vector2d d = p.head<2>() - mean;
        cov += d * d.transpose();
    }
    Eigen::Vector2d u = Eigen::Vector2d::UnitX();  // a single point or all points above each other: any direction
    if (cov.trace() > 1e-12) {
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(cov);
        u = solver.eigenvectors().col(1).normalized();  // eigenvalues ascending: col(1) = largest
    }
    return u;
}

std::vector<HalfPlane> fitAlignedBox(const std::vector<Eigen::Vector3d>& points, const ClusteringParams& params) {
    if (points.empty()) {
        throw std::invalid_argument("fitAlignedBox: no points");
    }
    // horizontal orientation: PCA of the x, y coordinates, u = direction of the largest spread
    return fitAlignedBox(points, horizontalMainAxis(points), params);
}

std::vector<HalfPlane> fitAlignedBox(const std::vector<Eigen::Vector3d>& points, const Eigen::Vector2d& u,
                                     const ClusteringParams& params) {
    if (points.empty()) {
        throw std::invalid_argument("fitAlignedBox: no points");
    }
    const double inf = std::numeric_limits<double>::infinity();
    const Eigen::Vector2d w(-u.y(), u.x());  // u rotated by +90 deg

    // extent along u, w and z
    double u_min = inf, u_max = -inf, w_min = inf, w_max = -inf, z_min = inf, z_max = -inf;
    for (const auto& p : points) {
        const Eigen::Vector2d q = p.head<2>();
        u_min = std::min(u_min, u.dot(q));  u_max = std::max(u_max, u.dot(q));
        w_min = std::min(w_min, w.dot(q));  w_max = std::max(w_max, w.dot(q));
        z_min = std::min(z_min, p.z());
        z_max = std::max(z_max, p.z());
    }

    // flat clusters (a wall, a table top) and single points get at least min_size per side
    auto widen = [&params](double& lo, double& hi) {
        const double grow = std::max(0.0, params.min_size - (hi - lo)) / 2.0;
        lo -= grow;
        hi += grow;
    };
    widen(u_min, u_max);
    widen(w_min, w_max);
    widen(z_min, z_max);

    // free side n·p + offset >= 0: the face at s = s_max has n = +axis, offset = -s_max,
    // the face at s = s_min has n = -axis, offset = +s_min
    const Eigen::Vector3d U(u.x(), u.y(), 0.0);
    const Eigen::Vector3d W(w.x(), w.y(), 0.0);
    const Eigen::Vector3d Z = Eigen::Vector3d::UnitZ();
    std::vector<HalfPlane> box;
    box.reserve(6);
    box.push_back(HalfPlane{U, -u_max});   // side at u_max
    box.push_back(HalfPlane{-U, u_min});   // side at u_min
    box.push_back(HalfPlane{W, -w_max});   // side at w_max
    box.push_back(HalfPlane{-W, w_min});   // side at w_min
    box.push_back(HalfPlane{Z, -z_max});        // top
    box.push_back(HalfPlane{-Z, z_min});        // bottom
    return box;
}


// UPDATE LIDAR OBSTACLES

Eigen::Vector3d avgPoint(const std::vector<Eigen::Vector3d>& points) {
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    for (const auto& p : points) {
        sum += p;
    }
    return sum / static_cast<double>(points.size());
}

void updateHistory(LidarObstacle& obstacle, const Measurement& measurement, const ClusteringParams& params) {
    const std::size_t max_measurements = std::max<std::size_t>(1, params.num_measurements);
    obstacle.history.push_back(measurement);
    while (obstacle.history.size() > max_measurements) {
        obstacle.history.pop_front();
    }
}

void updateTime(LidarObstacle& obstacle, const double stamp) {
    if (obstacle.num_matches == 0) {
        obstacle.first_seen = stamp;  // first measurement of a new track
    }
    obstacle.last_seen = stamp;
    obstacle.lifetime = obstacle.last_seen - obstacle.first_seen;
    ++obstacle.num_matches;
}

void updatePlanes(LidarObstacle& obstacle, const std::vector<Eigen::Vector3d>& cluster_points,
                  const ClusteringParams& params) {
    // footprint of a box from fitAlignedBox: side lengths along u (planes 0, 1) and w (planes 2, 3)
    auto footprint = [](const std::vector<HalfPlane>& box) {
        return (-box[0].offset - box[1].offset) * (-box[2].offset - box[3].offset);
    };
    const Eigen::Vector2d pca_axis = horizontalMainAxis(cluster_points);
    std::vector<HalfPlane> pca_box = fitAlignedBox(cluster_points, pca_axis, params);
    if (obstacle.axis.squaredNorm() > 0.0) {
        std::vector<HalfPlane> kept_box = fitAlignedBox(cluster_points, obstacle.axis, params);
        if (footprint(kept_box) <= (1.0 + params.reorient_ratio) * footprint(pca_box)) {
            obstacle.planes = std::move(kept_box);
            return;
        }
    }
    obstacle.axis = pca_axis;
    obstacle.planes = std::move(pca_box);
}

namespace {

/// Slope of the least-squares line x(t) through the values (per component); false if all stamps are (nearly) equal.
bool lsSlope(const std::vector<double>& t, const std::vector<Eigen::Vector3d>& x, Eigen::Vector3d& slope) {
    double mean_t = 0.0;
    Eigen::Vector3d mean_x = Eigen::Vector3d::Zero();
    for (std::size_t k = 0; k < t.size(); ++k) {
        mean_t += t[k];
        mean_x += x[k];
    }
    mean_t /= static_cast<double>(t.size());
    mean_x /= static_cast<double>(t.size());
    double var = 0.0;
    Eigen::Vector3d cov = Eigen::Vector3d::Zero();
    for (std::size_t k = 0; k < t.size(); ++k) {
        var += (t[k] - mean_t) * (t[k] - mean_t);
        cov += (t[k] - mean_t) * (x[k] - mean_x);
    }
    if (var < 1e-9) {
        return false;
    }
    slope = cov / var;
    return true;
}

/// Velocity of the box (world frame) from the velocities of its min and max faces along the box axes u, w, z. A rigid
/// object moves both faces of an axis the same way: the smaller velocity if both have the same sign, else 0.
Eigen::Vector3d agreedFaceVelocity(const Eigen::Vector3d& v_lo, const Eigen::Vector3d& v_hi,
                                   const Eigen::Vector2d& axis) {
    Eigen::Vector3d v_box;  // along u, w, z
    for (int k = 0; k < 3; ++k) {
        v_box(k) = v_lo(k) * v_hi(k) > 0.0
                       ? std::copysign(std::min(std::abs(v_lo(k)), std::abs(v_hi(k))), v_lo(k))
                       : 0.0;
    }
    return Eigen::Vector3d(axis.x(), axis.y(), 0.0) * v_box(0) + Eigen::Vector3d(-axis.y(), axis.x(), 0.0) * v_box(1) +
           Eigen::Vector3d::UnitZ() * v_box(2);
}

/// A new Kalman filter at the measured position (noise sigma_meas [m]): v = 0 with standard deviation
/// params.kf_sigma_v0.
TrackFilter startFilter(const Eigen::Vector3d& position, const double stamp, const double sigma_meas,
                        const ClusteringParams& params) {
    Eigen::MatrixXd C = Eigen::MatrixXd::Zero(3, 6);  // measured: the position
    C.leftCols(3) = Eigen::MatrixXd::Identity(3, 3);
    const Eigen::MatrixXd R = sigma_meas * sigma_meas * Eigen::MatrixXd::Identity(3, 3);
    Eigen::VectorXd x0 = Eigen::VectorXd::Zero(6);
    x0.head(3) = position;
    Eigen::VectorXd p0_diag(6);
    p0_diag << Eigen::Vector3d::Constant(sigma_meas * sigma_meas),
        Eigen::Vector3d::Constant(params.kf_sigma_v0 * params.kf_sigma_v0);
    return TrackFilter{KalmanFilter(C, R, params.kf_sigma_a, x0, p0_diag.asDiagonal()), stamp};
}

/// Feed a measured position into the filter: predict to its stamp, then update. If gate > 0 and the squared Mahalanobis
/// distance to the prediction is above it, the filter is not updated; returns false.
bool updateFilter(TrackFilter& kf, const Eigen::Vector3d& position, const double stamp, const double gate) {
    kf.filter.predict(stamp - kf.stamp);
    kf.stamp = stamp;
    if (gate > 0.0 && kf.filter.innovationDistance(position) > gate) {
        return false;
    }
    kf.filter.update(position);
    ++kf.num_updates;
    return true;
}

}  // namespace

// Least-squares lines over time use every (usable) measurement of the history, so they are less noisy than
// (newest - oldest) / dt and handle irregular time steps (skipped scans, occlusions).
void updateMotion(LidarObstacle& obstacle, const ClusteringParams& params) {
    const bool was_dynamic = obstacle.motion == 1;
    const std::size_t num_fast_before = obstacle.num_fast;
    // default: not enough information for a velocity -> static
    obstacle.v = Eigen::Vector3d::Zero();
    obstacle.motion = 0;
    obstacle.num_fast = 0;
    const std::size_t min_measurements = std::max<std::size_t>(2, params.min_measurements);
    if (obstacle.history.empty()) {
        return;
    }

    Eigen::Vector3d v = Eigen::Vector3d::Zero();
    std::vector<double> t;
    if (params.velocity_method == VelocityMethod::Centroid) {
        std::vector<Eigen::Vector3d> centers;
        for (const Measurement& m : obstacle.history) {
            t.push_back(m.stamp);
            centers.push_back(m.center);
        }
        if (t.size() < min_measurements || !lsSlope(t, centers, v)) {
            return;
        }
    } 
    if (params.velocity_method == VelocityMethod::Faces) {
        // latest measurements with the current box axis (faces of another frame are not comparable)
        const Eigen::Vector2d axis = obstacle.history.back().axis;
        std::vector<Eigen::Vector3d> lo, hi;
        for (auto it = obstacle.history.rbegin(); it != obstacle.history.rend() && it->axis == axis; ++it) {
            t.push_back(it->stamp);
            lo.push_back(it->lo);
            hi.push_back(it->hi);
        }
        Eigen::Vector3d v_lo, v_hi;
        if (t.size() < min_measurements || !lsSlope(t, lo, v_lo) || !lsSlope(t, hi, v_hi)) {
            return;
        }
        v = agreedFaceVelocity(v_lo, v_hi, axis);
    }
    if (params.velocity_method == VelocityMethod::KF) {
        const Measurement& m = obstacle.history.back();
        if (!obstacle.kf || !updateFilter(*obstacle.kf, m.center, m.stamp, params.kf_gate)) {
            obstacle.kf = startFilter(m.center, m.stamp, params.kf_sigma_meas, params);
        }
        if (obstacle.kf->num_updates < min_measurements) {
            return;
        }
        v = obstacle.kf->filter.state().tail(3);
    }
    if (params.velocity_method == VelocityMethod::KFFaces) {
        const Measurement& m = obstacle.history.back();
        if (obstacle.kf_faces && obstacle.kf_faces->axis == m.axis) {
            // no gate: a jump of one face is already rejected by agreedFaceVelocity, and restarting the filter would
            // set v = 0 until it has enough measurements again (missed moving obstacles)
            updateFilter(obstacle.kf_faces->lo, m.lo, m.stamp, 0.0);
            updateFilter(obstacle.kf_faces->hi, m.hi, m.stamp, 0.0);
        } else {  // first measurement, or a new box axis: faces of another frame are not comparable
            obstacle.kf_faces = FaceFilters{m.axis, startFilter(m.lo, m.stamp, params.kf_faces_sigma_meas, params),
                                            startFilter(m.hi, m.stamp, params.kf_faces_sigma_meas, params)};
        }
        const FaceFilters& faces = *obstacle.kf_faces;
        if (faces.lo.num_updates < min_measurements) {  // lo and hi are always updated together
            return;
        }
        v = agreedFaceVelocity(faces.lo.filter.state().tail(3), faces.hi.filter.state().tail(3), m.axis);
    }

    if (params.velocity_method == VelocityMethod::BoxKalmanFilter) {
        const Measurement& m = obstacle.history.back();
        const Box box = toBox(m.axis, m.lo, m.hi);
        if (obstacle.box_kalman_filter) {
            TrackBoxKalmanFilter& track = *obstacle.box_kalman_filter;
            track.filter.predict(m.stamp - track.stamp);
            track.filter.update(box);  // also handles a new box axis
            track.stamp = m.stamp;
            ++track.num_updates;
        } else {
            obstacle.box_kalman_filter = TrackBoxKalmanFilter{
                BoxKalmanFilter(box, params.kf_sigma_a, params.kf_faces_sigma_meas, params.kf_sigma_v0), m.stamp};
        }
        if (obstacle.box_kalman_filter->num_updates < min_measurements) {
            return;
        }
        v = obstacle.box_kalman_filter->filter.getVelocity();
    }

    // slow tracks are static: their velocity is mostly measurement noise. Becoming dynamic takes several fast
    // measurements in a row (single jumps), becoming static again a clearly lower speed (no switching back and forth)
    const double speed = v.norm();
    if (speed > params.max_static_speed) {
        obstacle.num_fast = num_fast_before + 1;
    }
    const double static_again_speed = params.static_again_speed > 0.0
                                          ? std::min(params.static_again_speed, params.max_static_speed)
                                          : params.max_static_speed;
    const bool dynamic = was_dynamic ? speed > static_again_speed
                                     : obstacle.num_fast >= std::max<std::size_t>(1, params.dynamic_scans);
    if (dynamic) {
        obstacle.v = v;
        obstacle.motion = 1;
    }
}

void limitShrinking(LidarObstacle& obstacle, const std::vector<HalfPlane>& previous_planes,
                    const Eigen::Vector2d& previous_axis, const double dt, const ClusteringParams& params) {
    if (params.shrink_speed <= 0.0 || previous_planes.size() != obstacle.planes.size() ||
        previous_axis != obstacle.axis) {
        return;
    }
    // offset of a face = -(its position along the outward normal): a larger offset is further inwards
    const double max_shrink = params.shrink_speed * std::max(0.0, dt);
    const Eigen::Vector3d displacement = obstacle.v * dt;  // 0 for static tracks
    for (std::size_t i = 0; i < obstacle.planes.size(); ++i) {
        HalfPlane& face = obstacle.planes[i];
        const double moved_offset = previous_planes[i].offset - face.normal.dot(displacement);
        face.offset = std::min(face.offset, moved_offset + max_shrink);
    }
}

void updateLidarObs(LidarObstacle& obstacle, const std::vector<Eigen::Vector3d>& cluster_points, const double stamp,
                    const ClusteringParams& params) {
    if (cluster_points.empty()) {
        throw std::invalid_argument("updateLidarObs: no cluster points");
    }
    const std::vector<HalfPlane> previous_planes = obstacle.planes;
    const Eigen::Vector2d previous_axis = obstacle.axis;
    const double dt = stamp - obstacle.last_seen;  // only used if there is a previous box
    updatePlanes(obstacle, cluster_points, params);
    // measured faces of the box along its axes u, w, z (fitAlignedBox order +u, -u, +w, -w, +z, -z; face at s_max has
    // offset -s_max, face at s_min has offset +s_min)
    const auto& box = obstacle.planes;
    Measurement measurement{stamp, avgPoint(cluster_points)};
    measurement.axis = obstacle.axis;
    measurement.lo = Eigen::Vector3d(box[1].offset, box[3].offset, box[5].offset);
    measurement.hi = -Eigen::Vector3d(box[0].offset, box[2].offset, box[4].offset);
    updateHistory(obstacle, measurement, params);
    updateTime(obstacle, stamp);
    updateMotion(obstacle, params);
    limitShrinking(obstacle, previous_planes, previous_axis, dt, params);
    if (static_cast<std::size_t>(obstacle.num_matches) >= std::max<std::size_t>(1, params.min_matches)) {
        obstacle.confirmed = true;
    }
}

// ASSOCIATION

constexpr int NOISE = 0;  // label of points in no cluster

std::vector<std::vector<Eigen::Vector3d>> splitClusters(const std::vector<Eigen::Vector3d>& points,
                                                        const std::vector<int>& labels) {
    if (labels.size() != points.size()) {
        throw std::invalid_argument("splitClusters: one label per point needed");
    }
    const int num_clusters = labels.empty() ? 0 : *std::max_element(labels.begin(), labels.end());
    std::vector<std::vector<Eigen::Vector3d>> clusters(static_cast<std::size_t>(std::max(0, num_clusters)));
    for (std::size_t i = 0; i < points.size(); ++i) {
        if (labels[i] > NOISE) {
            clusters[static_cast<std::size_t>(labels[i] - 1)].push_back(points[i]);
        }
    }
    return clusters;
}

Eigen::Vector3d predictCenter(const LidarObstacle& obstacle, const double stamp) {
    const Measurement& last = obstacle.history.back();
    return last.center + obstacle.v * (stamp - last.stamp);
}

std::vector<int> associateClusters(LidarObstacles& tracks, const std::vector<std::vector<Eigen::Vector3d>>& clusters,
                                   const double stamp, const ClusteringParams& params, int& next_track_id) {
    auto& track_list = tracks.lidar_obstacles;
    const std::size_t num_tracks = track_list.size();  // tracks of earlier scans; new ones are appended below

    std::vector<Eigen::Vector3d> cluster_centers;
    cluster_centers.reserve(clusters.size());
    for (const auto& cluster : clusters) {
        cluster_centers.push_back(avgPoint(cluster));
    }

    // candidate pairs within the threshold
    struct Candidate {
        double distance;
        std::size_t track;
        std::size_t cluster;
    };
    std::vector<Candidate> candidates;
    for (std::size_t t = 0; t < num_tracks; ++t) {
        if (track_list[t].history.empty()) {
            continue;  // no position to compare with
        }
        const Eigen::Vector3d predicted_center = predictCenter(track_list[t], stamp);
        for (std::size_t c = 0; c < clusters.size(); ++c) {
            const double distance = (cluster_centers[c] - predicted_center).norm();
            if (distance <= params.max_association_distance) {
                candidates.push_back({distance, t, c});
            }
        }
    }

    // closest pairs first; each track and each cluster at most once
    std::sort(candidates.begin(), candidates.end(),
              [](const Candidate& a, const Candidate& b) { return a.distance < b.distance; });
    std::vector<bool> track_matched(num_tracks, false);
    std::vector<bool> cluster_matched(clusters.size(), false);
    std::vector<int> cluster_track_ids(clusters.size(), -1);
    for (const Candidate& candidate : candidates) {
        if (track_matched[candidate.track] || cluster_matched[candidate.cluster]) {
            continue;
        }
        track_matched[candidate.track] = true;
        cluster_matched[candidate.cluster] = true;
        updateLidarObs(track_list[candidate.track], clusters[candidate.cluster], stamp, params);
        cluster_track_ids[candidate.cluster] = track_list[candidate.track].ID;
    }

    // clusters without a track close enough: new tracks
    for (std::size_t c = 0; c < clusters.size(); ++c) {
        if (cluster_matched[c]) {
            continue;
        }
        LidarObstacle track{};
        track.ID = next_track_id++;
        updateLidarObs(track, clusters[c], stamp, params);
        cluster_track_ids[c] = track.ID;
        track_list.push_back(std::move(track));
    }
    return cluster_track_ids;
}

}  // namespace clustering
