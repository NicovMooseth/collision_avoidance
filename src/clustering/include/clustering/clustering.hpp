// Obstacles of the LiDAR scans (tracks), point-in-obstacle tests (offline map and tracks), box fit and tracking.
// The offline map itself (MapObstacle, loadMapObstacles) is in the map_obstacles package.
// Plain C++ / Eigen only.
#pragma once

#include "map_obstacles/map_obstacles.hpp"
#include "map_obstacles/half_plane.hpp"

#include <Eigen/Core>

#include <cstddef>
#include <deque>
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
    std::vector<HalfPlane> planes;   ///< shape of the latest measurement, world frame
    std::deque<Measurement> history; ///< last measurements, oldest first (at most history.num_measurements)
    Eigen::Vector3d v = Eigen::Vector3d::Zero();  ///< velocity estimate, world frame [m/s]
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
    double max_static_speed;     ///< tracks slower than this count as static [m/s]
    double max_association_distance;  ///< a cluster further than this from every predicted track center
                                            ///< starts a new track [m]
    std::size_t min_matches;       ///< a track is confirmed once it was matched in this many scans [-]
    double reorient_ratio;       ///< updatePlanes: a track takes a new box orientation only if the footprint
                                       ///< with its kept axis is larger by more than this fraction [-]
    VelocityMethod velocity_method;  ///< updateMotion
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
///        cluster): shape (updatePlanes), history (updateHistory: center and box faces), last_seen (updateTime), then
///        velocity and
///        motion type from the updated history (updateMotion). Confirms the track once num_matches reaches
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

/// @brief Velocity of the track from its history; motion = 1 (linear) if |v| > params.max_static_speed, else 0
///        (static, v = 0).
///          Centroid: v = slope of the least-squares line through the cluster centers over time.
///          Faces:    only the latest measurements with the track's current box axis are used. Per box axis (u, w, z)
///                    the slopes of the min face and the max face are fitted; a rigid object that moves shifts both
///                    the same way, while points appearing / disappearing on one side (occlusion, viewpoint, clusters
///                    splitting or merging) shift only one. The axis velocity is the smaller slope if both have the
///                    same sign, else 0.
///        With fewer than params.min_measurements (at least 2) usable measurements, or all at the same time: v = 0,
///        motion = 0.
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
