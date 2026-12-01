#include "nodes/flic_clustering_node.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace {

/// @brief Range image layout from the node parameters (rings x azimuth bins, range limits as for the points).
clustering::RangeImageParams rangeImageParams(const clustering::Params& params) {
    clustering::RangeImageParams image;
    image.rows = static_cast<int>(params.flic.image_rows);
    image.cols = static_cast<int>(params.flic.image_cols);
    image.min_range = params.range.min;
    image.max_range = params.range.max;
    return image;
}

}  // namespace

FlicClusteringNode::FlicClusteringNode()
    : Node("flic_clustering_node"),
      param_listener_(std::make_unique<clustering::ParamListener>(get_node_parameters_interface())),
      params_(param_listener_->get_params()),
      image_(rangeImageParams(params_)) {
    // tracking parameters of the library (as in clustering_node); validation guarantees positive values
    clustering_params_.num_measurements = static_cast<std::size_t>(params_.history.num_measurements);
    clustering_params_.min_measurements = static_cast<std::size_t>(params_.history.min_measurements);
    clustering_params_.max_static_speed = params_.history.max_static_speed;
    clustering_params_.max_association_distance = params_.history.max_association_distance;
    clustering_params_.known_obstacle_margin = params_.map_removal.margin;
    ground_params_ = clustering_nodes::surfaceRemovalParams(params_.ground_removal);
    ceiling_params_ = clustering_nodes::surfaceRemovalParams(params_.ceiling_removal);
    clustering_params_.min_matches = static_cast<std::size_t>(params_.history.min_matches);

    // validation (one_of) guarantees "euclidean" or "angle"
    flic_params_.criterion = params_.flic.criterion == "angle" ? clustering::FlicCriterion::Angle
                                                                : clustering::FlicCriterion::Euclidean;
    flic_params_.distance_threshold = params_.flic.distance_threshold;

    // static regions: validation (one_of) guarantees "ray" or "surface"
    static_params_.max_fill_factor = params_.static_regions.max_fill_factor;
    static_params_.min_extent = params_.static_regions.min_extent;
    static_params_.fill_voxel = params_.static_regions.fill_voxel;
    static_params_.patch_rows = static_cast<int>(params_.static_regions.patch_rows);
    static_params_.patch_cols = static_cast<int>(params_.static_regions.patch_cols);
    static_params_.depth = params_.static_regions.depth;
    static_params_.normal = params_.static_regions.normal == "surface" ? clustering::PatchNormal::Surface
                                                                       : clustering::PatchNormal::Ray;
    static_params_.planarity = params_.static_regions.planarity;
    flic_params_.angle_threshold = params_.flic.angle_threshold_deg * M_PI / 180.0;
    flic_params_.search_cols = static_cast<int>(params_.flic.search_cols);
    flic_params_.search_rows = static_cast<int>(params_.flic.search_rows);
    flic_params_.min_cluster_size = static_cast<std::size_t>(params_.flic.min_cluster_size);
    flic_params_.wrap_around = params_.flic.wrap_around;

    // sensor -> body extrinsic; fixed_size validation guarantees 9 and 3 entries
    const auto& r = params_.extrinsics.fast_lio_to_body.rotation;
    const auto& t = params_.extrinsics.fast_lio_to_body.translation;
    T_BS_ = Eigen::Isometry3d::Identity();
    T_BS_.linear() = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(r.data());  // file is row-major
    T_BS_.translation() = Eigen::Vector3d(t[0], t[1], t[2]);

    // obstacles of the offline map
    map_loader_ = std::make_unique<clustering_map::ParamListener>(get_node_parameters_interface());
    map_params_ = map_loader_->get_params();
    if (params_.map_removal.enabled) {
        const std::string map_path = clustering_nodes::resolveMapPath(map_params_.map.path);
        obstacles_ = map_obstacles::loadMapObstacles(map_path);
        map_marker_pub_ = std::make_unique<clustering_nodes::MapMarkerPublisher>(
            *this, params_.topics.output.map_markers, obstacles_, params_.map_visualization.hide_ceiling,
            params_.map_visualization.ceiling_band);
        RCLCPP_INFO(get_logger(), "Loaded %zu obstacles of the offline map from %s",
                    obstacles_.map_obstacle.size(), map_path.c_str());
    } else {
        RCLCPP_INFO(get_logger(), "map_removal.enabled is false: no offline map, all points are clustered");
    }
    if (flic_params_.criterion == clustering::FlicCriterion::Angle) {
        RCLCPP_INFO(get_logger(), "FLIC: range image %ld x %ld, angle criterion (beta > %.1f deg)",
                    params_.flic.image_rows, params_.flic.image_cols, params_.flic.angle_threshold_deg);
    } else {
        RCLCPP_INFO(get_logger(), "FLIC: range image %ld x %ld, Euclidean criterion (distance < %.2f m)",
                    params_.flic.image_rows, params_.flic.image_cols, params_.flic.distance_threshold);
    }

    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        params_.topics.input.points, clustering_nodes::pointCloudQoS(params_.topics.input.points_reliable),
        [this](const sensor_msgs::msg::PointCloud2& cloud) { cloudCallback(cloud); });
    state_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        params_.topics.input.state, rclcpp::SensorDataQoS(),
        [this](const nav_msgs::msg::Odometry& msg) { stateCallback(msg); });

    points_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(params_.topics.output.points, rclcpp::QoS(10));
    cluster_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(params_.topics.output.clusters, rclcpp::QoS(10));
    tracked_obstacle_pub_ = create_publisher<collision_avoidance_msgs::msg::LidarObstacleArray>(
        params_.topics.output.tracked_obstacles, rclcpp::QoS(10));
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(params_.topics.output.markers, rclcpp::QoS(10));
    stats_pub_ = create_publisher<collision_avoidance_msgs::msg::TrackingStats>(params_.topics.output.stats,
                                                                               rclcpp::QoS(10));
    patch_obstacle_pub_ = create_publisher<collision_avoidance_msgs::msg::LidarObstacleArray>(
        params_.topics.output.patch_obstacles, rclcpp::QoS(10));
    patch_marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(params_.topics.output.patch_markers,
                                                                              rclcpp::QoS(10));
    if (params_.debug.publish_timing) {
        timing_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticStatus>(params_.topics.output.timing,
                                                                               rclcpp::QoS(10));
    }
}

void FlicClusteringNode::cloudCallback(const sensor_msgs::msg::PointCloud2& cloud) {
    clustering_nodes::StepTimer timer;  // per-step wall-clock times (debug.publish_timing)
    // the map is in the world frame, so the pose at scan time is needed first
    const auto T_WB = pose_buffer_.at(rclcpp::Time(cloud.header.stamp), params_.state.max_time_offset);
    if (!T_WB) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "No state estimate close to the scan time, scan skipped");
        return;
    }
    timer.lap("pose_lookup");

    // points (sensor frame) and their rings: the rings are the rows of the range image
    std::vector<Eigen::Vector3d> points;
    std::vector<std::uint16_t> rings;
    if (!clustering_nodes::cloudToPointsAndRings(cloud, params_.range.min, params_.range.max, points, rings)) {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                              "The point cloud has no field 'ring': FLIC needs the ring of every point");
        return;
    }
    std::vector<Eigen::Vector3f> sensor_points(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
        sensor_points[i] = points[i].cast<float>();
    }

    timer.lap("cloud_conversion");

    // sensor -> world: x_W = R_WS x_S + p_WS, with T_WS = T_WB T_BS
    const Eigen::Isometry3d T_WS = *T_WB * T_BS_;
    for (Eigen::Vector3d& p : points) {
        p = T_WS * p;
    }

    timer.lap("transform");

    // points of known obstacles: masked, not removed (the range image refers to the points by index);
    // without map and ground removal every point is valid
    std::vector<bool> valid(points.size(), true);
    if (params_.map_removal.enabled) {
        const std::vector<bool> known = clustering::knownPointMask(obstacles_, points, params_.map_removal.margin);
        for (std::size_t i = 0; i < known.size(); ++i) {
            valid[i] = valid[i] && !known[i];
        }
    }
    timer.lap("map_mask");

    // ground and ceiling points (z histogram of this scan, from the bottom / from the top)
    if (params_.ground_removal.enabled) {
        const std::vector<bool> ground = clustering::groundPointMask(points, ground_params_);
        for (std::size_t i = 0; i < ground.size(); ++i) {
            valid[i] = valid[i] && !ground[i];
        }
    }
    if (params_.ceiling_removal.enabled) {
        const std::vector<bool> ceiling = clustering::ceilingPointMask(points, ceiling_params_);
        for (std::size_t i = 0; i < ceiling.size(); ++i) {
            valid[i] = valid[i] && !ceiling[i];
        }
    }
    std::vector<Eigen::Vector3d> unknown_points;
    unknown_points.reserve(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
        if (valid[i]) {
            unknown_points.push_back(points[i]);
        }
    }

    timer.lap("ground_ceiling_mask");

    // FLIC on the range image of this scan; distances in the world frame (same as in the sensor frame)
    image_.build(sensor_points, rings, &valid);
    timer.lap("range_image");
    const std::vector<int> labels = clustering::flicClustering(image_, points, flic_params_);
    const std::vector<std::vector<Eigen::Vector3d>> all_clusters = clustering::splitClusters(points, labels);
    timer.lap("flic");

    // static regions: large clusters with a low fill factor (desks, chairs, shelves touching each other) are not
    // tracked; their range image pixels become small patch boxes instead of one big box
    std::vector<std::vector<Eigen::Vector3d>> clusters;          // dynamic: tracked
    std::vector<std::vector<Eigen::Vector3d>> static_clusters;   // static regions: patch boxes
    std::vector<clustering::OrientedBox> static_boxes;
    if (params_.static_regions.enabled) {
        std::vector<std::vector<std::size_t>> indices(all_clusters.size());
        for (std::size_t i = 0; i < labels.size(); ++i) {
            if (labels[i] > 0) {
                indices[static_cast<std::size_t>(labels[i] - 1)].push_back(i);
            }
        }
        const Eigen::Vector3d sensor_origin = T_WS.translation();
        for (std::size_t k = 0; k < all_clusters.size(); ++k) {
            const std::vector<clustering::HalfPlane> box = clustering::fitAlignedBox(all_clusters[k], clustering_params_);
            if (clustering::isStaticRegion(all_clusters[k], box, static_params_)) {
                const auto patches = clustering::patchBoxes(image_, points, indices[k], sensor_origin, static_params_);
                static_boxes.insert(static_boxes.end(), patches.begin(), patches.end());
                static_clusters.push_back(all_clusters[k]);
            } else {
                clusters.push_back(all_clusters[k]);
            }
        }
    } else {
        clusters = all_clusters;
    }

    timer.lap("static_regions");

    // tracking (own tracks, independent of clustering_node)
    const double scan_time = rclcpp::Time(cloud.header.stamp).seconds();
    collision_avoidance_msgs::msg::TrackingStats stats;
    const std::vector<int> cluster_track_ids =
        clustering_nodes::updateTracking(tracker_, clusters, scan_time, clustering_params_,
                                         params_.history.track_timeout, params_.history.lidar_frequency,
                                         static_cast<int>(params_.history.tentative_missed_scans), stats);
    timer.lap("tracking");

    std_msgs::msg::Header header;
    header.stamp = cloud.header.stamp;
    header.frame_id = world_frame_;
    points_pub_->publish(clustering_nodes::toCloud(header, unknown_points));  // input of FLIC: not removed by the map
    // cluster cloud: tracked clusters by track ID, static regions with ID -2
    std::vector<std::vector<Eigen::Vector3d>> cloud_clusters = clusters;
    std::vector<int> cloud_ids = cluster_track_ids;
    cloud_clusters.insert(cloud_clusters.end(), static_clusters.begin(), static_clusters.end());
    cloud_ids.insert(cloud_ids.end(), static_clusters.size(), -2);
    cluster_pub_->publish(clustering_nodes::toClusterCloud(header, cloud_clusters, cloud_ids));
    patch_obstacle_pub_->publish(clustering_nodes::toPatchObstacleArray(header, static_boxes, scan_time));
    patch_marker_pub_->publish(clustering_nodes::toPatchMarkers(header, static_boxes));
    tracked_obstacle_pub_->publish(clustering_nodes::toTrackedObstacleArray(header, tracker_.tracks));
    marker_pub_->publish(clustering_nodes::toMarkers(header, tracker_.tracks, scan_time));
    stats.num_points_clustered = static_cast<int>(unknown_points.size());
    stats.rotation_100ms = pose_buffer_.rotationDeg(rclcpp::Time(cloud.header.stamp), 0.1, params_.state.max_time_offset);
    stats.header = header;
    stats_pub_->publish(stats);
    timer.lap("publishing");

    if (timing_pub_) {
        timer.value("n_points", static_cast<double>(points.size()));
        timer.value("n_valid_points", static_cast<double>(unknown_points.size()));
        timer.value("n_clusters", static_cast<double>(all_clusters.size()));
        timer.value("n_static_regions", static_cast<double>(static_clusters.size()));
        timer.value("n_static_boxes", static_cast<double>(static_boxes.size()));
        timer.value("n_tracks", static_cast<double>(tracker_.tracks.lidar_obstacles.size()));
        timing_pub_->publish(timer.toMsg(get_name(), scan_time));
    }
}

void FlicClusteringNode::stateCallback(const nav_msgs::msg::Odometry& msg) {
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
