#include "nodes/clustering_node.hpp"
#include "nodes/node_common.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <shape_msgs/msg/plane.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstddef>
#include <filesystem>
#include <limits>
#include <string>

using clustering_nodes::cloudToPoints;
using clustering_nodes::resolveMapPath;
using clustering_nodes::toCloud;
using clustering_nodes::toClusterCloud;
using clustering_nodes::toMarkers;
using clustering_nodes::toTrackedObstacleArray;

ClusteringNode::ClusteringNode() : Node("clustering_node") {
    param_listener_ =
        std::make_unique<clustering::ParamListener>(get_node_parameters_interface());
    params_ = param_listener_->get_params();

    // parameters of the clustering library (plain C++); validation guarantees positive values
    clustering_params_.eps = params_.dbscan.eps;
    clustering_params_.min_points = static_cast<std::size_t>(params_.dbscan.min_points);
    clustering_params_.num_measurements = static_cast<std::size_t>(params_.history.num_measurements);
    clustering_params_.min_measurements = static_cast<std::size_t>(params_.history.min_measurements);
    clustering_params_.max_static_speed = params_.history.max_static_speed;
    clustering_params_.max_association_distance = params_.history.max_association_distance;
    clustering_params_.known_obstacle_margin = params_.map_removal.margin;
    ground_params_ = clustering_nodes::surfaceRemovalParams(params_.ground_removal);
    ceiling_params_ = clustering_nodes::surfaceRemovalParams(params_.ceiling_removal);
    clustering_params_.min_matches = static_cast<std::size_t>(params_.history.min_matches);

    // sensor -> body extrinsic; fixed_size validation guarantees 9 and 3 entries
    const auto& r = params_.extrinsics.fast_lio_to_body.rotation;
    const auto& t = params_.extrinsics.fast_lio_to_body.translation;
    T_BS_ = Eigen::Isometry3d::Identity();
    T_BS_.linear() = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(r.data());  // file is row-major
    T_BS_.translation() = Eigen::Vector3d(t[0], t[1], t[2]);

    // obstacles of the offline map: map.yaml gives the parameters, the CSV the half-planes
    map_loader_ =
        std::make_unique<clustering_map::ParamListener>(get_node_parameters_interface());
    map_params_ = map_loader_->get_params();
    if (params_.map_removal.enabled) {
        const std::string map_path = resolveMapPath(map_params_.map.path);
        obstacles_ = map_obstacles::loadMapObstacles(map_path);
        map_marker_pub_ = std::make_unique<clustering_nodes::MapMarkerPublisher>(
            *this, params_.topics.output.map_markers, obstacles_, params_.map_visualization.hide_ceiling,
            params_.map_visualization.ceiling_band);
        RCLCPP_INFO(get_logger(), "Loaded %zu obstacles of the offline map from %s",
                    obstacles_.map_obstacle.size(), map_path.c_str());
    } else {
        RCLCPP_INFO(get_logger(), "map_removal.enabled is false: no offline map, all points are clustered");
    }

    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        params_.topics.input.points, clustering_nodes::pointCloudQoS(params_.topics.input.points_reliable),
        [this](const sensor_msgs::msg::PointCloud2& cloud) { cloudCallback(cloud); }
    );

    state_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        params_.topics.input.state, rclcpp::SensorDataQoS(),
        [this](const nav_msgs::msg::Odometry& msg) { stateCallback(msg); }
    );

    // PUBLISHING
    points_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(params_.topics.output.points, rclcpp::QoS(10));
    cluster_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(params_.topics.output.clusters, rclcpp::QoS(10));
    tracked_obstacle_pub_ = create_publisher<collision_avoidance_msgs::msg::LidarObstacleArray>(
        params_.topics.output.tracked_obstacles, rclcpp::QoS(10));
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(params_.topics.output.markers, rclcpp::QoS(10));
    stats_pub_ = create_publisher<collision_avoidance_msgs::msg::TrackingStats>(params_.topics.output.stats,
                                                                               rclcpp::QoS(10));
}

std::optional<Eigen::Isometry3d> ClusteringNode::poseAt(const rclcpp::Time& stamp) const {
    return pose_buffer_.at(stamp, params_.state.max_time_offset);
}

void ClusteringNode::transformToWorld(std::vector<Eigen::Vector3d>& points, const Eigen::Isometry3d& T_WB) const {
    // sensor -> world: x_W = R_WS x_S + p_WS, with T_WS = T_WB T_BS
    const Eigen::Isometry3d T_WS = T_WB * T_BS_;
    const Eigen::Matrix3d R_WS = T_WS.linear();
    const Eigen::Vector3d p_WS = T_WS.translation();
    for (Eigen::Vector3d& point : points) {
        point = R_WS * point + p_WS;
    }
}

void ClusteringNode::cloudCallback(const sensor_msgs::msg::PointCloud2& cloud) {
    using namespace clustering;
    // the map is in the world frame, so the pose at scan time is needed first
    const auto T_WB = poseAt(rclcpp::Time(cloud.header.stamp));
    if (!T_WB) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "No state estimate close to the scan time, scan skipped");
        return;
    }

    std::vector<Eigen::Vector3d> points = cloudToPoints(cloud, params_.range.min, params_.range.max);
    transformToWorld(points, *T_WB); // transform to world frame

    // scan time in seconds
    const double scan_time = rclcpp::Time(cloud.header.stamp).seconds();

    // points of known obstacles out
    if (params_.map_removal.enabled) {
        removeKnownPoints(obstacles_, points, clustering_params_.known_obstacle_margin);
    }
    // ground and ceiling points out (z histogram of this scan, from the bottom / from the top)
    if (params_.ground_removal.enabled || params_.ceiling_removal.enabled) {
        const std::vector<bool> ground = params_.ground_removal.enabled ? groundPointMask(points, ground_params_)
                                                                        : std::vector<bool>(points.size(), false);
        const std::vector<bool> ceiling = params_.ceiling_removal.enabled ? ceilingPointMask(points, ceiling_params_)
                                                                          : std::vector<bool>(points.size(), false);
        std::size_t kept = 0;
        for (std::size_t i = 0; i < points.size(); ++i) {
            if (!ground[i] && !ceiling[i]) {
                points[kept++] = points[i];
            }
        }
        points.resize(kept);
    }

    // the last accumulation.num_scans scans together (1: this scan only); everything below (clustering, box fit,
    // centers, tracking) uses all of them, each point where it was measured
    const std::vector<Eigen::Vector3d> integrated = integrateScans(scan_time, std::move(points));

    // cluster, then track (timeout, association, statistics)
    const std::vector<int> labels = dbscan_fast(integrated, clustering_params_);
    const std::vector<std::vector<Eigen::Vector3d>> clusters = splitClusters(integrated, labels);
    collision_avoidance_msgs::msg::TrackingStats stats;
    const std::vector<int> cluster_track_ids =
        clustering_nodes::updateTracking(tracker_, clusters, scan_time, clustering_params_,
                                         params_.history.track_timeout, params_.history.lidar_frequency,
                                         static_cast<int>(params_.history.tentative_missed_scans), stats);

    std_msgs::msg::Header header;
    header.stamp = cloud.header.stamp;
    header.frame_id = world_frame_;
    publishPoints(header, integrated);  // points not removed by the map, all integrated scans (input of DBSCAN)
    publishResults(header, clusters, cluster_track_ids);
    stats.num_points_clustered = static_cast<int>(integrated.size());
    stats.rotation_100ms = pose_buffer_.rotationDeg(rclcpp::Time(cloud.header.stamp), 0.1, params_.state.max_time_offset);
    stats.header = header;
    stats_pub_->publish(stats);
}

std::vector<Eigen::Vector3d> ClusteringNode::integrateScans(const double scan_time,
                                                            std::vector<Eigen::Vector3d> points) {
    if (!scan_buffer_.empty() && scan_buffer_.back().first > scan_time) {
        scan_buffer_.clear();  // time jumped back (bag restarted): the old scans do not belong to this one
    }
    scan_buffer_.emplace_back(scan_time, std::move(points));

    const auto num_scans = static_cast<std::size_t>(params_.accumulation.num_scans);
    const double max_age = (static_cast<double>(num_scans) - 0.5) / params_.history.lidar_frequency;
    while (scan_buffer_.size() > num_scans || scan_time - scan_buffer_.front().first > max_age) {
        scan_buffer_.pop_front();  // never the current scan: its age is 0
    }

    std::size_t total = 0;
    for (const auto& scan : scan_buffer_) {
        total += scan.second.size();
    }
    std::vector<Eigen::Vector3d> integrated;
    integrated.reserve(total);
    for (const auto& scan : scan_buffer_) {
        integrated.insert(integrated.end(), scan.second.begin(), scan.second.end());
    }
    return integrated;
}

void ClusteringNode::publishPoints(const std_msgs::msg::Header& header, const std::vector<Eigen::Vector3d>& points) {
    points_pub_->publish(toCloud(header, points));
}

void ClusteringNode::publishResults(const std_msgs::msg::Header& header,
                                    const std::vector<std::vector<Eigen::Vector3d>>& clusters,
                                    const std::vector<int>& cluster_track_ids) {
    cluster_pub_->publish(toClusterCloud(header, clusters, cluster_track_ids));
    tracked_obstacle_pub_->publish(toTrackedObstacleArray(header, tracker_.tracks));
    marker_pub_->publish(toMarkers(header, tracker_.tracks, rclcpp::Time(header.stamp).seconds()));
}

void ClusteringNode::stateCallback(const nav_msgs::msg::Odometry& msg) {
    const auto& p = msg.pose.pose.position;
    const auto& q = msg.pose.pose.orientation;

    Eigen::Isometry3d T_WB = Eigen::Isometry3d::Identity();
    T_WB.linear() = Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();
    T_WB.translation() = Eigen::Vector3d(p.x, p.y, p.z);

    pose_buffer_.add(rclcpp::Time(msg.header.stamp), T_WB, params_.state.buffer_duration);
    world_frame_ = msg.header.frame_id;
    if (map_marker_pub_) {
        map_marker_pub_->setFrame(world_frame_);  // the map is in the world frame
    }
}
