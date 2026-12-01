// Shared by clustering_node (DBSCAN) and flic_clustering_node (FLIC): cloud and message conversions, the pose buffer
// and the tracking step (track timeout, association, statistics). ROS types are allowed here, unlike in the
// clustering library (include/clustering/).
#pragma once

#include <rclcpp/rclcpp.hpp>

#include <builtin_interfaces/msg/time.hpp>
#include <collision_avoidance_msgs/msg/lidar_obstacle_array.hpp>
#include <collision_avoidance_msgs/msg/tracking_stats.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/header.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>

#include <chrono>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "clustering/clustering.hpp"
#include "clustering/clustering_parameters.hpp"
#include "clustering/static_regions.hpp"

#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace clustering_nodes {

/// @brief map.path -> absolute path: a relative path is relative to the share directory of map_obstacles
///        (its maps/ folder is installed there), an absolute path is returned unchanged.
std::string resolveMapPath(const std::string& path);

/// @brief The finite points of the cloud with a range in [min_range, max_range], in the frame of the cloud
///        (sensor frame, so the range is the distance to the LiDAR). The minimum range drops the returns without
///        echo, which the driver sends as (0, 0, 0), and hits on the drone itself.
std::vector<Eigen::Vector3d> cloudToPoints(const sensor_msgs::msg::PointCloud2& cloud, double min_range,
                                          double max_range);

/// @brief As cloudToPoints, and the ring of each point (field "ring", uint16, e.g. Hesai JT128).
/// @return false (points and rings empty) if the cloud has no field "ring"
bool cloudToPointsAndRings(const sensor_msgs::msg::PointCloud2& cloud, double min_range, double max_range,
                           std::vector<Eigen::Vector3d>& points, std::vector<std::uint16_t>& rings);

/// @brief QoS of the point cloud subscription.
///        reliable: KeepLast(2), reliable. A scan is ~1.5 MB (JT128) and is sent as many UDP fragments; with best
///        effort one lost fragment drops the whole scan (in the office bag replay about half of them). Depth 2 keeps
///        the node on recent scans if it falls behind. Does not connect to a best-effort publisher.
///        not reliable: SensorDataQoS (best effort), for a driver that publishes best effort.
rclcpp::QoS pointCloudQoS(bool reliable);

/// @brief Surface removal parameters of the library from a node parameter group (ground_removal or ceiling_removal:
///        the same fields).
template <typename Group>
clustering::SurfaceRemovalParams surfaceRemovalParams(const Group& group) {
    clustering::SurfaceRemovalParams surface;
    surface.bin_size = group.bin_size;
    surface.search_height = group.search_height;
    surface.margin = group.margin;
    surface.min_points = static_cast<std::size_t>(group.min_points);  // validation: > 0
    return surface;
}

/// @brief Stamp in seconds (as used by the clustering library) -> ROS time.
builtin_interfaces::msg::Time toTimeMsg(double seconds);

/// @brief Points as a cloud with fields x, y, z (float32).
sensor_msgs::msg::PointCloud2 toCloud(const std_msgs::msg::Header& header, const std::vector<Eigen::Vector3d>& points);

/// @brief All cluster points in one cloud with fields x, y, z, track_id (float32), so RViz can color them by
///        track ID (PointCloud2 display, color transformer "Intensity", channel "track_id").
sensor_msgs::msg::PointCloud2 toClusterCloud(const std_msgs::msg::Header& header,
                                             const std::vector<std::vector<Eigen::Vector3d>>& clusters,
                                             const std::vector<int>& cluster_track_ids);

/// @brief The confirmed tracks as message (unconfirmed tracks are not published).
collision_avoidance_msgs::msg::LidarObstacleArray toTrackedObstacleArray(const std_msgs::msg::Header& header,
                                                                   const clustering::LidarObstacles& tracks);

/// @brief Per confirmed track: box (static blue, moving red; faded if not matched in this scan), velocity arrow
///        (1 s ahead, moving tracks only) and ID text. Starts with DELETEALL, so markers of deleted tracks disappear.
visualization_msgs::msg::MarkerArray toMarkers(const std_msgs::msg::Header& header,
                                               const clustering::LidarObstacles& tracks, double scan_time);

/// @brief Patch boxes of the static regions as obstacles (motion STATIC, not tracked: IDs are only the index in this
///        scan, last_seen = scan time, no velocity).
collision_avoidance_msgs::msg::LidarObstacleArray toPatchObstacleArray(
    const std_msgs::msg::Header& header, const std::vector<clustering::OrientedBox>& boxes, double scan_time);

/// @brief Patch boxes for RViz: namespace "patch_boxes" (oriented, semi-transparent) and "patch_normals" (arrow from
///        the front face along its normal). Starts with DELETEALL.
visualization_msgs::msg::MarkerArray toPatchMarkers(const std_msgs::msg::Header& header,
                                                     const std::vector<clustering::OrientedBox>& boxes);

/// @brief The offline map for RViz: namespace "map_faces" (all faces as one TRIANGLE_LIST, grey, semi-transparent)
///        and "map_edges" (all edges as one LINE_LIST). Geometry from map_obstacles::polytopeMesh. Frame and stamp
///        are set by the caller (stamp 0: RViz uses the latest transform).
/// @param hide_ceiling leave out the ceiling (for a view from above): every obstacle whose lowest corner is within
///        ceiling_band [m] of the highest corner of the whole map (ceiling slabs, lamps); walls reach down to the
///        floor and stay. Only the drawing, the map itself is unchanged.
visualization_msgs::msg::MarkerArray toMapMarkers(const map_obstacles::MapObstacles& obstacles, bool hide_ceiling,
                                                  double ceiling_band);

/// Publishes the offline map for RViz: latched (transient_local) and repeated every 2 s, so RViz shows it also when
/// started later, without changing its QoS settings. Publishes once the world frame is known (setFrame).
class MapMarkerPublisher {
public:
    MapMarkerPublisher(rclcpp::Node& node, const std::string& topic, const map_obstacles::MapObstacles& obstacles,
                       bool hide_ceiling, double ceiling_band);

    /// @brief Frame of the map (the world frame of the state estimate); the first call publishes right away.
    void setFrame(const std::string& frame);

private:
    void publish();

    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    visualization_msgs::msg::MarkerArray markers_;
    std::string frame_;
};

/// Wall-clock time of the processing steps of one scan, for the timing topic (debug.publish_timing).
class StepTimer {
public:
    StepTimer();

    /// @brief Time since the previous lap (or the start) is booked on step.
    void lap(const std::string& step);

    /// @brief An extra value (e.g. a count) in the message.
    void value(const std::string& key, double v);

    /// @brief name = node name; values: stamp [s], every step [ms] in order, "total" [ms], then the extra values.
    diagnostic_msgs::msg::DiagnosticStatus toMsg(const std::string& name, double stamp) const;

private:
    std::chrono::steady_clock::time_point start_;
    std::chrono::steady_clock::time_point last_;
    std::vector<std::pair<std::string, double>> steps_;
    std::vector<std::pair<std::string, double>> values_;
};

/// Recent drone poses (stamp, body -> world), oldest first, to look up the pose at scan time.
class PoseBuffer {
public:
    /// @brief Store a pose and drop the ones older than buffer_duration [s] before it.
    void add(const rclcpp::Time& stamp, const Eigen::Isometry3d& T_WB, double buffer_duration);

    /// @brief Pose closest in time to stamp, if one is within max_time_offset [s].
    std::optional<Eigen::Isometry3d> at(const rclcpp::Time& stamp, double max_time_offset) const;

    /// @brief Rotation angle [deg] between the poses at stamp - window and stamp (angle of R(t - window)^-1 R(t), all
    ///        axes together), each looked up with at(); NaN if one of the poses is missing.
    double rotationDeg(const rclcpp::Time& stamp, double window, double max_time_offset) const;

private:
    std::deque<std::pair<rclcpp::Time, Eigen::Isometry3d>> poses_;
};

/// Everything the tracking keeps between scans, one per clustering method.
struct TrackerState {
    clustering::LidarObstacles tracks;  ///< tracked obstacles, each with its own measurement history
    int next_track_id = 0;              ///< ID of the next new track
    int num_confirmed_total = 0;        ///< tracks confirmed since the start (statistics)
};

/// @brief One tracking step for the clusters of a scan:
///        1. delete tracks not seen for too long: confirmed ones after track_timeout, unconfirmed ones once they missed
///           more than tentative_missed_scans scans in a row ((tentative_missed_scans + 1.5) / lidar_frequency, the
///           0.5 is slack for stamp jitter), so a single lost scan does not reset them
///        2. match the clusters to the tracks (clustering::associateClusters), new tracks for unmatched clusters
///        3. statistics of the confirmed tracks (TrackingStats.msg, header not set)
/// @param clusters points of each cluster of the scan, world frame
/// @param scan_time stamp of the scan [s]
/// @param[out] stats statistics of this scan
///        (also max_speed, max_speed_id; num_points_clustered and rotation_100ms are set by the
///        node)
/// @return track ID of each cluster, -1 for clusters of unconfirmed tracks (shown as such in the cluster cloud)
std::vector<int> updateTracking(TrackerState& state, const std::vector<std::vector<Eigen::Vector3d>>& clusters,
                                double scan_time, const clustering::ClusteringParams& params, double track_timeout,
                                double lidar_frequency, int tentative_missed_scans,
                                collision_avoidance_msgs::msg::TrackingStats& stats);

}  // namespace clustering_nodes
