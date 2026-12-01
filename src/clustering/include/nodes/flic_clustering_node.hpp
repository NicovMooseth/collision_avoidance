// flic_clustering_node: the same pipeline as clustering_node, but clusters with FLIC (range image, see
// clustering/range_image.hpp) instead of DBSCAN. Runs next to clustering_node and publishes on its own topics
// (config/flic_clustering.yaml: /clustering/flic/...), so both methods can be compared on the same data.
//
// Per scan: pose at scan time -> points and rings (sensor frame) -> world frame -> mask of the points inside the
// offline map (kept in place, FLIC refers to the points by index) -> range image of the remaining points -> FLIC
// -> tracking (own tracks, IDs and statistics) -> publish.
// Differences to clustering_node: always only the current scan (one range image per scan, accumulation.num_scans is
// not used), the dbscan.* parameters are not used, and the cloud must have a field "ring".
#pragma once

#include <rclcpp/rclcpp.hpp>

#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <collision_avoidance_msgs/msg/lidar_obstacle_array.hpp>
#include <collision_avoidance_msgs/msg/tracking_stats.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "clustering/clustering.hpp"
#include "clustering/clustering_parameters.hpp"
#include "clustering/map_parameters.hpp"
#include "clustering/range_image.hpp"
#include "clustering/static_regions.hpp"
#include "nodes/node_common.hpp"

#include <memory>
#include <optional>
#include <string>
#include <vector>

class FlicClusteringNode : public rclcpp::Node {
    public:
        FlicClusteringNode();

    private:
        /// @brief Cluster one scan with FLIC, track the clusters, publish.
        void cloudCallback(const sensor_msgs::msg::PointCloud2& cloud);

        /// @brief Store the drone pose with its stamp, so the pose at scan time can be looked up later.
        void stateCallback(const nav_msgs::msg::Odometry& msg);

        std::unique_ptr<clustering::ParamListener> param_listener_;
        clustering::Params params_;

        std::unique_ptr<clustering_map::ParamListener> map_loader_;  ///< parameters of the offline map
        clustering_map::Params map_params_;
        map_obstacles::MapObstacles obstacles_;  ///< of the offline map (map_params_.map.path), loaded once

        clustering::ClusteringParams clustering_params_;  ///< tracking parameters of the library, from params_
        clustering::SurfaceRemovalParams ground_params_;   ///< from params_.ground_removal
        clustering::SurfaceRemovalParams ceiling_params_;  ///< from params_.ceiling_removal
        clustering::FlicParams flic_params_;              ///< from params_.flic
        clustering::StaticRegionParams static_params_;    ///< from params_.static_regions
        clustering::RangeImage image_;                    ///< range image, reused for every scan

        Eigen::Isometry3d T_BS_;                    ///< sensor -> body, from extrinsics.fast_lio_to_body
        clustering_nodes::PoseBuffer pose_buffer_;  ///< recent drone poses, to look up the pose at scan time
        std::string world_frame_;                   ///< frame_id of the state estimate (world frame)
        clustering_nodes::TrackerState tracker_;    ///< tracks of the FLIC clusters (independent of clustering_node)

        rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr state_sub_;

        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_pub_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cluster_pub_;
        rclcpp::Publisher<collision_avoidance_msgs::msg::LidarObstacleArray>::SharedPtr tracked_obstacle_pub_;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
        std::unique_ptr<clustering_nodes::MapMarkerPublisher> map_marker_pub_;  ///< offline map for RViz (if loaded)
        rclcpp::Publisher<collision_avoidance_msgs::msg::TrackingStats>::SharedPtr stats_pub_;
        rclcpp::Publisher<collision_avoidance_msgs::msg::LidarObstacleArray>::SharedPtr patch_obstacle_pub_;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr patch_marker_pub_;
        rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr timing_pub_;  ///< only if debug.publish_timing
};
