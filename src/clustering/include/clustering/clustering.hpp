// Obstacles of the LiDAR scans (tracks), point-in-obstacle tests (offline map and tracks), box fit and tracking.
// The offline map itself (MapObstacle, loadMapObstacles) is in the map_obstacles package.
// Plain C++ / Eigen only.
#pragma once

#include "map_obstacles/map_obstacles.hpp"
#include "map_obstacles/half_plane.hpp"
#include "clustering/box_kalman_filter.hpp"
#include "clustering/kf.hpp"

#include <Eigen/Core>

#include <cstddef>
#include <deque>
#include <optional>
#include <vector>

namespace clustering {

/// The half-plane type of the workspace (map_obstacles/half_plane.hpp), not a copy of it.
using HalfPlane = map_obstacles::HalfPlane;

/// Obstacles of the offline map (map_obstacles package), not copies of them.
using map_obstacles::MapObstacle;
using map_obstacles::MapObstacles;

/// One measurement of a tracked obstacle.
struct Measurement {
    double stamp;            ///< scan stamp [s]; time steps vary when scans are skipped or the obstacle was hidden
    Eigen::Vector3d center;  ///< center of the cluster, world frame [m]
    Eigen::Vector2d axis = Eigen::Vector2d::Zero();  ///< horizontal box axis u of the track at this measurement
    Eigen::Vector3d lo = Eigen::Vector3d::Zero();    ///< box faces along u, w, z: min ... [m]
    Eigen::Vector3d hi = Eigen::Vector3d::Zero();    ///< ... and max (world frame coordinates along the box axes) [m]
};

/// How the velocity of a track is estimated (updateMotion).
enum class VelocityMethod {
    Centroid,  ///< least-squares line through the cluster centers
    Faces,     ///< least-squares lines through the two box faces per axis; they must agree (see updateMotion)
    KF,        ///< Kalman filter (constant velocity) on the cluster centers (see updateMotion)
    KFFaces,   ///< Kalman filters on the min and max box faces; they must agree like with Faces (see updateMotion)
    BoxKalmanFilter,  ///< Kalman filter on the 6 box faces that keeps the velocity when the box axis changes (see updateMotion)
};

/// Kalman filter of one tracked position (the cluster center, or three box faces).
struct TrackFilter {
    KalmanFilter filter;          ///< state [p, v] of the position
    double stamp;                 ///< stamp the filter state refers to (last predict) [s]
    std::size_t num_updates = 1;  ///< measurements in the filter since its (re)start, including the first [-]
};

/// Kalman filters of the box faces of one track (VelocityMethod::KFFaces). Positions and velocities are coordinates
/// along the box axes u, w, z, so the filters are only valid for one box axis.
struct FaceFilters {
    Eigen::Vector2d axis;  ///< horizontal box axis u the filters were started with
    TrackFilter lo;        ///< min faces along u, w, z (Measurement::lo)
    TrackFilter hi;        ///< max faces along u, w, z (Measurement::hi)
};

/// Kalman filter of the box of one track (VelocityMethod::BoxKalmanFilter).
struct TrackBoxKalmanFilter {
    clustering::BoxKalmanFilter filter;
    double stamp;                 ///< stamp of the last update [s]
    std::size_t num_updates = 1;  ///< measurements in the filter, including the first [-]
};

/// One tracked obstacle (track): its own measurement history and current estimate.
struct LidarObstacle {
    int ID;
    double first_seen = 0.0;         ///< stamp of the first measurement, when the track was created [s]
    double last_seen = 0.0;          ///< stamp of the last matched measurement [s]
    double lifetime = 0.0;           ///< last_seen - first_seen: how long the track has been followed [s]
    int num_matches = 0;             ///< measurements matched so far (all, not only those kept in history) [-]
    bool confirmed = false;          ///< matched in at least ClusteringParams::min_matches scans; only confirmed
                                     ///< tracks are published, unconfirmed ones are deleted after one missed scan
    int motion;                      ///< 0: static, 1: linear
    std::size_t num_fast = 0;        ///< measurements in a row with an estimated speed above max_static_speed [-]
    std::vector<HalfPlane> planes;   ///< shape, world frame: box of the latest measurement, or larger while it shrinks
                                     ///< slowly (limitShrinking); the measured box is in history.back()
    std::deque<Measurement> history; ///< last measurements, oldest first (at most history.num_measurements)
    Eigen::Vector3d v = Eigen::Vector3d::Zero();  ///< velocity estimate, world frame [m/s]
    std::optional<TrackFilter> kf;   ///< Kalman filter of the center, only with VelocityMethod::KF
    std::optional<FaceFilters> kf_faces;  ///< Kalman filters of the box faces, only with VelocityMethod::KFFaces
    std::optional<TrackBoxKalmanFilter> box_kalman_filter;  ///< Kalman filter of the box, only with VelocityMethod::BoxKalmanFilter
    Eigen::Vector2d axis = Eigen::Vector2d::Zero();  ///< horizontal box axis u kept over the scans (updatePlanes);
                                                     ///< zero until the first box
};

/// All tracked LiDAR obstacles.
struct LidarObstacles {
    std::vector<LidarObstacle> lidar_obstacles;
};

/// Parameters of the clustering library. No defaults here: the node fills every field from the ROS parameters
/// (history.* in src/clustering_params.yaml, which holds the defaults).
struct ClusteringParams {
    double min_size;             ///< fitAlignedBox: minimum side length of a box [m]
    std::size_t num_measurements;  ///< measurements kept per track [-]
    std::size_t min_measurements;  ///< measurements a track needs before its velocity is estimated [-]
    double max_static_speed;     ///< a static track needs a speed above this to become dynamic [m/s]
    std::size_t dynamic_scans;   ///< ... in this many measurements in a row [-]
    double static_again_speed;   ///< a dynamic track becomes static at this speed or below; <= 0 or above
                                 ///< max_static_speed: max_static_speed [m/s]
    double max_association_distance;  ///< a cluster further than this from every predicted track center
                                            ///< starts a new track [m]
    std::size_t min_matches;       ///< a track is confirmed once it was matched in this many scans [-]
    double reorient_ratio;       ///< updatePlanes: a track takes a new box orientation only if the footprint
                                       ///< with its kept axis is larger by more than this fraction [-]
    double shrink_speed;         ///< limitShrinking: the faces of a box move inwards at most this fast [m/s];
                                 ///< <= 0: off, the box is always the one of the latest measurement
    VelocityMethod velocity_method;  ///< updateMotion
    // VelocityMethod::KF, KFFaces and BoxKalmanFilter
    double kf_sigma_a;           ///< standard deviation of the acceleration process noise [m/s^2]
    double kf_sigma_meas;        ///< KF: standard deviation of the measured cluster center, per axis [m]
    double kf_faces_sigma_meas;  ///< KFFaces, BoxKalmanFilter: standard deviation of a measured box face [m]
    double kf_sigma_v0;          ///< standard deviation of the velocity when a filter (re)starts (v = 0) [m/s]
    double kf_gate;              ///< KF: a measurement with innovationDistance above this restarts the filter
                                 ///< (cluster center jumped); <= 0: no gate [-]
};

/// @brief Is p inside the convex region of these half-planes (intersection of their obstacle sides)?
///        eps [m] inflates the region: points up to eps outside it count as inside.
bool insideObstacle(const std::vector<HalfPlane>& planes, const Eigen::Vector3d& p, double eps);

/// @brief Is p inside the obstacle (insideObstacle of its planes)?
///        For a moving LidarObstacle the planes are tested as stored, i.e. where it was when they were computed.
bool insideObstacle(const MapObstacle& obstacle, const Eigen::Vector3d& p, double eps);
bool insideObstacle(const LidarObstacle& obstacle, const Eigen::Vector3d& p, double eps);

/// @brief Is p inside any of the obstacles (insideObstacle)?
bool insideAnyObstacle(const MapObstacles& obstacles, const Eigen::Vector3d& p, double eps);
bool insideAnyObstacle(const LidarObstacles& obstacles, const Eigen::Vector3d& p, double eps);

/// @brief Direction of the largest horizontal spread of the points: PCA of their x, y coordinates (unit vector in the
///        x-y plane). A single point or points only stacked vertically give the map x axis.
/// @param points at least one point
Eigen::Vector2d horizontalMainAxis(const std::vector<Eigen::Vector3d>& points);

/// @brief Like fitAlignedBox, but with a given horizontal axis u (unit vector in the x-y plane) instead of the PCA.
std::vector<HalfPlane> fitAlignedBox(const std::vector<Eigen::Vector3d>& points, const Eigen::Vector2d& u,
                                     const ClusteringParams& params);

/// @brief Box around the points with vertical sides and horizontal top / bottom (z axis = map z).
///        The horizontal orientation comes from a PCA of the x, y coordinates (u = direction of the largest spread,
///        w perpendicular); the extents are the min / max of the points along u, w and z. Not the smallest-area
///        box, but linear in the number of points. Sides shorter than min_size [m] (flat clusters, a single point)
///        are widened to min_size around their middle.
/// @param points at least one point, world frame
/// @return 6 half-planes, normals out of the box: +u, -u, +w, -w (sides, u = largest spread), +z, -z
/// @throws std::invalid_argument if points is empty
std::vector<HalfPlane> fitAlignedBox(const std::vector<Eigen::Vector3d>& points, const ClusteringParams& params);

/// @brief Mean of the points (center of a cluster).
/// @param points at least one point
Eigen::Vector3d avgPoint(const std::vector<Eigen::Vector3d>& points);

/// @brief Update the track with the cluster matched to it in the current scan (or a new track with its first
///        cluster): measured box (updatePlanes), history (updateHistory: center and measured box faces), last_seen
///        (updateTime), velocity and motion type from the updated history (updateMotion), then the final shape
///        (limitShrinking). Confirms the track once num_matches reaches
///        params.min_matches (stays confirmed afterwards).
/// @param obstacle the track
/// @param cluster_points points of the matched cluster, world frame, at least one
/// @param stamp scan stamp [s]
void updateLidarObs(LidarObstacle& obstacle, const std::vector<Eigen::Vector3d>& cluster_points, double stamp,
                    const ClusteringParams& params);

/// @brief Append the measurement and drop the oldest ones beyond params.num_measurements (at least 1 is kept).
void updateHistory(LidarObstacle& obstacle, const Measurement& measurement, const ClusteringParams& params);

/// @brief last_seen = stamp [s], lifetime = last_seen - first_seen, num_matches + 1.
///        A new track (num_matches == 0) gets first_seen = stamp.
void updateTime(LidarObstacle& obstacle, double stamp);

/// @brief planes = box around the cluster (fitAlignedBox): the shape of the latest measurement. The horizontal
///        orientation is kept from scan to scan (obstacle.axis), only the extents are refit, so the box does not
///        rotate with the PCA of every scan. The track takes the PCA axis of this cluster instead (first box, or a
///        kept axis that fits badly) if the footprint with the kept axis is larger than (1 + params.reorient_ratio)
///        x the footprint with the PCA axis.
void updatePlanes(LidarObstacle& obstacle, const std::vector<Eigen::Vector3d>& cluster_points,
                  const ClusteringParams& params);

/// @brief Grow immediately, shrink slowly: the planes of the track (box of the latest measurement, updatePlanes) are
///        compared face by face with its box after the previous measurement. A face that moved outwards is kept as
///        measured; a face that moved inwards may move at most params.shrink_speed x dt. The previous box is first
///        moved along with the track (obstacle.v x dt), so a moving obstacle does not leave a tail behind. The result
///        always contains the measured box. Points that are hidden for a few scans thus do not make the box jump.
///        Nothing is done if shrink_speed <= 0, for a new track, or if the box axis changed (the faces are not
///        comparable: the measured box is taken as it is).
///        Call after updateMotion: the velocity has to come from the measured faces, a slowly shrinking face would
///        look like motion.
/// @param previous_planes planes of the track after the previous measurement (empty for a new track)
/// @param previous_axis box axis (LidarObstacle::axis) of previous_planes
/// @param dt time since the previous measurement [s]
void limitShrinking(LidarObstacle& obstacle, const std::vector<HalfPlane>& previous_planes,
                    const Eigen::Vector2d& previous_axis, double dt, const ClusteringParams& params);

/// @brief Velocity of the track from its history, and its motion type: 1 (linear) or 0 (static, v = 0). A static track
///        becomes linear after params.dynamic_scans measurements in a row with |v| > params.max_static_speed; a linear
///        one becomes static again at |v| <= params.static_again_speed. The lower second threshold avoids that tracks
///        close to one threshold switch back and forth.
///          Centroid: v = slope of the least-squares line through the cluster centers over time.
///          Faces:    only the latest measurements with the track's current box axis are used. Per box axis (u, w, z)
///                    the slopes of the min face and the max face are fitted; a rigid object that moves shifts both
///                    the same way, while points appearing / disappearing on one side (occlusion, viewpoint, clusters
///                    splitting or merging) shift only one. The axis velocity is the smaller slope if both have the
///                    same sign, else 0.
///          KF:       Kalman filter with a constant-velocity model on the cluster centers (obstacle.kf), one predict
///                    (time since the last measurement) and update per measurement. Started at the first center with
///                    v = 0. A center with innovationDistance above params.kf_gate (jump: clusters splitting or
///                    merging, occlusion) restarts the filter there instead of updating it.
///          KFFaces:  two filters like KF, one on the min faces and one on the max faces along the box axes u, w, z
///                    (obstacle.kf_faces), without a gate. Their velocities are combined per axis like with Faces, which
///                    also rejects jumps of one side. A new box axis restarts both filters (faces of another frame
///                    are not comparable).
///          BoxKalmanFilter: one filter on the 6 box faces (obstacle.box_kalman_filter, box_kalman_filter.hpp). Same model and combination of
///                    the two faces per axis as KFFaces, but a new box axis does not restart it: the velocity is
///                    rotated into the new axes.
///        With fewer than params.min_measurements (at least 2) usable measurements (filters: measurements since
///        the (last) filter's start), or all at the same time: v = 0, motion = 0.
void updateMotion(LidarObstacle& obstacle, const ClusteringParams& params);

/// @brief Which points lie inside a known obstacle, or up to margin outside it, without removing them: keeps the point
///        indices (needed by FLIC, whose range image refers to the points by index). The margin moves every plane of an
///        obstacle outwards (insideObstacle eps), so it covers surface points that scatter to its free side (LiDAR
///        noise, odometry drift).
/// @param margin [m], >= 0
/// @return true = known, one entry per point
std::vector<bool> knownPointMask(const MapObstacles& obstacles, const std::vector<Eigen::Vector3d>& points,
                                 double margin);


/// @brief The points of each cluster: result[k] holds the points with label k + 1. Noise (label 0) is dropped.
std::vector<std::vector<Eigen::Vector3d>> splitClusters(const std::vector<Eigen::Vector3d>& points,
                                                        const std::vector<int>& labels);

/// @brief Center of the track at stamp [s]: last measured center + v * (stamp - last measurement stamp).
///        v is zero for static tracks, so they stay where they were measured last.
/// @param obstacle a track with at least one measurement
Eigen::Vector3d predictCenter(const LidarObstacle& obstacle, double stamp);

/// @brief Match the clusters of one scan to the tracks and update them (updateLidarObs).
///        Greedy nearest neighbour: all track-cluster pairs with the distance between the predicted track
///        center (predictCenter) and the cluster center below params.max_association_distance, shortest first;
///        each track and each cluster is used at most once. Unmatched clusters start new tracks (ID
///        next_track_id++). Unmatched tracks are not changed (deleted later by the timeout).
/// @param tracks updated in place
/// @param clusters points of each cluster of the scan (splitClusters), world frame, none empty
/// @param stamp scan stamp [s]
/// @return the track ID of each cluster (same order as clusters)
std::vector<int> associateClusters(LidarObstacles& tracks, const std::vector<std::vector<Eigen::Vector3d>>& clusters,
                                   double stamp, const ClusteringParams& params, int& next_track_id);

}  // namespace clustering