// Implementation of flic_clustering_node, see nodes/flic_clustering_node.hpp: first the ROS helpers (namespace
// clustering_nodes), then the node.
#include "nodes/flic_clustering_node.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <shape_msgs/msg/plane.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <limits>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace clustering_nodes {

/// @brief map.path -> absolute path: a relative path is relative to the share directory of map_obstacles
///        (its maps/ folder is installed there), an absolute path is returned unchanged.
std::string resolveMapPath(const std::string& path) {
    const std::filesystem::path p(path);
    if (p.is_absolute()) {
        return path;
    }
    return (std::filesystem::path(ament_index_cpp::get_package_share_directory("map_obstacles")) / p).string();
}

bool cloudToPointsAndRings(const sensor_msgs::msg::PointCloud2& cloud, const double min_range,
                           const double max_range, std::vector<Eigen::Vector3d>& points,
                           std::vector<std::uint16_t>& rings) {
    points.clear();
    rings.clear();
    const bool has_ring = std::any_of(cloud.fields.begin(), cloud.fields.end(),
                                      [](const sensor_msgs::msg::PointField& f) { return f.name == "ring"; });
    if (!has_ring) {
        return false;
    }
    const double min_squared = min_range * min_range;
    const double max_squared = max_range * max_range;
    const std::size_t n = static_cast<std::size_t>(cloud.width) * cloud.height;
    points.reserve(n);
    rings.reserve(n);
    sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
    sensor_msgs::PointCloud2ConstIterator<std::uint16_t> ring(cloud, "ring");
    for (; x != x.end(); ++x, ++y, ++z, ++ring) {
        if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z)) {
            continue;
        }
        const Eigen::Vector3d p(*x, *y, *z);
        const double range_squared = p.squaredNorm();
        if (range_squared >= min_squared && range_squared <= max_squared) {
            points.push_back(p);
            rings.push_back(*ring);
        }
    }
    return true;
}

rclcpp::QoS pointCloudQoS(const bool reliable) {
    if (reliable) {
        return rclcpp::QoS(rclcpp::KeepLast(2)).reliable();
    }
    return rclcpp::SensorDataQoS();
}

/// @brief Stamp in seconds (as used by the clustering library) -> ROS time.
builtin_interfaces::msg::Time toTimeMsg(const double seconds) {
    return rclcpp::Time(static_cast<std::int64_t>(std::llround(seconds * 1e9)), RCL_ROS_TIME);
}

/// @brief Points as a cloud with fields x, y, z (float32).
sensor_msgs::msg::PointCloud2 toCloud(const std_msgs::msg::Header& header, const std::vector<Eigen::Vector3d>& points) {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header = header;
    cloud.height = 1;
    cloud.is_dense = true;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    // the first argument is the number of fields that follow (name, count, type each)
    modifier.setPointCloud2Fields(3,
                                  "x", 1, sensor_msgs::msg::PointField::FLOAT32,
                                  "y", 1, sensor_msgs::msg::PointField::FLOAT32,
                                  "z", 1, sensor_msgs::msg::PointField::FLOAT32);
    modifier.resize(points.size());

    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
    for (const Eigen::Vector3d& p : points) {
        *x = static_cast<float>(p.x());
        *y = static_cast<float>(p.y());
        *z = static_cast<float>(p.z());
        ++x; ++y; ++z;
    }
    return cloud;
}

/// @brief All cluster points in one cloud with fields x, y, z, track_id (float32), so RViz can color them by
///        track ID (PointCloud2 display, color transformer "Intensity", channel "track_id").
sensor_msgs::msg::PointCloud2 toClusterCloud(const std_msgs::msg::Header& header,
                                             const std::vector<std::vector<Eigen::Vector3d>>& clusters,
                                             const std::vector<int>& cluster_track_ids) {
    std::size_t num_points = 0;
    for (const auto& cluster : clusters) {
        num_points += cluster.size();
    }

    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header = header;
    cloud.height = 1;
    cloud.is_dense = true;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2Fields(4,
                                  "x", 1, sensor_msgs::msg::PointField::FLOAT32,
                                  "y", 1, sensor_msgs::msg::PointField::FLOAT32,
                                  "z", 1, sensor_msgs::msg::PointField::FLOAT32,
                                  "track_id", 1, sensor_msgs::msg::PointField::FLOAT32);
    modifier.resize(num_points);

    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z"), id(cloud, "track_id");
    for (std::size_t c = 0; c < clusters.size(); ++c) {
        for (const Eigen::Vector3d& p : clusters[c]) {
            *x = static_cast<float>(p.x());
            *y = static_cast<float>(p.y());
            *z = static_cast<float>(p.z());
            *id = static_cast<float>(cluster_track_ids[c]);
            ++x; ++y; ++z; ++id;
        }
    }
    return cloud;
}

collision_avoidance_msgs::msg::LidarObstacleArray toTrackedObstacleArray(const std_msgs::msg::Header& header,
                                                                   const clustering::LidarObstacles& tracks) {
    collision_avoidance_msgs::msg::LidarObstacleArray msg;
    msg.header = header;
    msg.obstacles.reserve(tracks.lidar_obstacles.size());
    for (const clustering::LidarObstacle& track : tracks.lidar_obstacles) {
        if (track.history.empty() || !track.confirmed) {
            continue;  // unconfirmed tracks are not published
        }
        collision_avoidance_msgs::msg::LidarObstacle obstacle;
        obstacle.id = track.ID;
        obstacle.motion = track.motion == 1 ? collision_avoidance_msgs::msg::LidarObstacle::LINEAR
                                            : collision_avoidance_msgs::msg::LidarObstacle::STATIC;
        obstacle.last_seen = toTimeMsg(track.last_seen);
        obstacle.lifetime = track.lifetime;
        obstacle.num_matches = track.num_matches;
        const Eigen::Vector3d& center = track.history.back().center;
        obstacle.center.x = center.x();
        obstacle.center.y = center.y();
        obstacle.center.z = center.z();
        obstacle.velocity.x = track.v.x();
        obstacle.velocity.y = track.v.y();
        obstacle.velocity.z = track.v.z();
        obstacle.planes.reserve(track.planes.size());
        for (const clustering::HalfPlane& plane : track.planes) {
            shape_msgs::msg::Plane plane_msg;
            plane_msg.coef = {plane.normal.x(), plane.normal.y(), plane.normal.z(), plane.offset};
            obstacle.planes.push_back(plane_msg);
        }
        msg.obstacles.push_back(std::move(obstacle));
    }
    return msg;
}

namespace {

/// @brief CUBE marker of a box from fitAlignedBox: 6 planes, normals out of the box, in the order
///        +u, -u, +w, -w (vertical sides), +z, -z. Returns false for any other shape.
bool toBoxMarker(const std::vector<clustering::HalfPlane>& planes, visualization_msgs::msg::Marker& marker) {
    if (planes.size() != 6) {
        return false;
    }
    // free side n·p + offset >= 0: the face at s_max has n = +axis, offset = -s_max; at s_min n = -axis, offset = s_min
    const Eigen::Vector3d u = planes[0].normal;
    const Eigen::Vector3d w = planes[2].normal;
    const double u_max = -planes[0].offset, u_min = planes[1].offset;
    const double w_max = -planes[2].offset, w_min = planes[3].offset;
    const double z_max = -planes[4].offset, z_min = planes[5].offset;

    const Eigen::Vector3d center = u * 0.5 * (u_min + u_max) + w * 0.5 * (w_min + w_max) +
                                   Eigen::Vector3d::UnitZ() * 0.5 * (z_min + z_max);
    const Eigen::Quaterniond orientation(Eigen::AngleAxisd(std::atan2(u.y(), u.x()), Eigen::Vector3d::UnitZ()));

    marker.type = visualization_msgs::msg::Marker::CUBE;
    marker.pose.position.x = center.x();
    marker.pose.position.y = center.y();
    marker.pose.position.z = center.z();
    marker.pose.orientation.w = orientation.w();
    marker.pose.orientation.x = orientation.x();
    marker.pose.orientation.y = orientation.y();
    marker.pose.orientation.z = orientation.z();
    marker.scale.x = u_max - u_min;
    marker.scale.y = w_max - w_min;
    marker.scale.z = z_max - z_min;
    return true;
}

}  // namespace

/// @brief Per track: box (static blue, moving red; faded if not matched in this scan), velocity arrow (1 s ahead,
///        moving tracks only) and ID text. Starts with DELETEALL, so markers of deleted tracks disappear.
visualization_msgs::msg::MarkerArray toMarkers(const std_msgs::msg::Header& header,
                                               const clustering::LidarObstacles& tracks, const double scan_time) {
    visualization_msgs::msg::MarkerArray markers;
    visualization_msgs::msg::Marker clear;
    clear.header = header;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    markers.markers.push_back(clear);

    for (const clustering::LidarObstacle& track : tracks.lidar_obstacles) {
        if (track.history.empty() || !track.confirmed) {
            continue;  // unconfirmed tracks are not published
        }
        const bool moving = track.motion == 1;
        const bool seen_now = std::abs(track.last_seen - scan_time) < 1e-6;
        const Eigen::Vector3d& center = track.history.back().center;

        visualization_msgs::msg::Marker box;
        box.header = header;
        box.ns = "boxes";
        box.id = track.ID;
        box.action = visualization_msgs::msg::Marker::ADD;
        if (toBoxMarker(track.planes, box)) {
            box.color.r = moving ? 0.9f : 0.2f;
            box.color.g = 0.3f;
            box.color.b = moving ? 0.2f : 0.9f;
            box.color.a = seen_now ? 0.5f : 0.15f;
            markers.markers.push_back(box);
        }

        if (moving) {
            visualization_msgs::msg::Marker arrow;
            arrow.header = header;
            arrow.ns = "velocity";
            arrow.id = track.ID;
            arrow.type = visualization_msgs::msg::Marker::ARROW;
            arrow.action = visualization_msgs::msg::Marker::ADD;
            arrow.pose.orientation.w = 1.0;
            geometry_msgs::msg::Point start, end;
            start.x = center.x(); start.y = center.y(); start.z = center.z();
            end.x = center.x() + track.v.x(); end.y = center.y() + track.v.y(); end.z = center.z() + track.v.z();
            arrow.points = {start, end};
            arrow.scale.x = 0.05;  // shaft diameter [m]
            arrow.scale.y = 0.1;   // head diameter [m]
            arrow.scale.z = 0.1;   // head length [m]
            arrow.color.r = 0.9f; arrow.color.g = 0.3f; arrow.color.b = 0.2f; arrow.color.a = 1.0f;
            markers.markers.push_back(arrow);
        }

        visualization_msgs::msg::Marker text;
        text.header = header;
        text.ns = "ids";
        text.id = track.ID;
        text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        text.action = visualization_msgs::msg::Marker::ADD;
        text.pose.position.x = center.x();
        text.pose.position.y = center.y();
        text.pose.position.z = center.z() + (box.scale.z > 0.0 ? 0.5 * box.scale.z : 0.0) + 0.2;
        text.pose.orientation.w = 1.0;
        text.scale.z = 0.2;  // text height [m]
        text.color.r = 1.0f; text.color.g = 1.0f; text.color.b = 1.0f; text.color.a = 1.0f;
        char label[64];
        std::snprintf(label, sizeof(label), moving ? "%d  %.2f m/s" : "%d", track.ID, track.v.norm());
        text.text = label;
        markers.markers.push_back(text);
    }
    return markers;
}

// ---- split clusters ------------------------------------------------------------------------------------------------

visualization_msgs::msg::MarkerArray toSplitMarkers(const std_msgs::msg::Header& header,
                                                    const std::vector<clustering::OrientedBox>& boxes) {
    visualization_msgs::msg::MarkerArray markers;
    visualization_msgs::msg::Marker clear;
    clear.header = header;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    markers.markers.push_back(clear);
    for (std::size_t k = 0; k < boxes.size(); ++k) {
        const clustering::OrientedBox& box = boxes[k];
        const Eigen::Quaterniond q(box.axes);  // columns: box x, y, z (upright: z = map z)

        visualization_msgs::msg::Marker cube;
        cube.header = header;
        cube.ns = "split_boxes";
        cube.id = static_cast<int>(k);
        cube.type = visualization_msgs::msg::Marker::CUBE;
        cube.action = visualization_msgs::msg::Marker::ADD;
        cube.pose.position.x = box.center.x();
        cube.pose.position.y = box.center.y();
        cube.pose.position.z = box.center.z();
        cube.pose.orientation.w = q.w();
        cube.pose.orientation.x = q.x();
        cube.pose.orientation.y = q.y();
        cube.pose.orientation.z = q.z();
        cube.scale.x = 2.0 * box.half_extent.x();
        cube.scale.y = 2.0 * box.half_extent.y();
        cube.scale.z = 2.0 * box.half_extent.z();
        cube.color.r = 0.1f; cube.color.g = 0.7f; cube.color.b = 0.6f; cube.color.a = 0.35f;
        markers.markers.push_back(cube);
    }
    return markers;
}

// ---- offline map for RViz -------------------------------------------------------------------------------------------

visualization_msgs::msg::MarkerArray toMapMarkers(const map_obstacles::MapObstacles& obstacles, const bool hide_ceiling,
                                                  const double ceiling_band) {
    visualization_msgs::msg::Marker faces;
    faces.ns = "map_faces";
    faces.id = 0;
    faces.type = visualization_msgs::msg::Marker::TRIANGLE_LIST;
    faces.action = visualization_msgs::msg::Marker::ADD;
    faces.pose.orientation.w = 1.0;
    faces.scale.x = faces.scale.y = faces.scale.z = 1.0;
    faces.color.r = 0.55f; faces.color.g = 0.55f; faces.color.b = 0.6f; faces.color.a = 0.25f;

    visualization_msgs::msg::Marker edges;
    edges.ns = "map_edges";
    edges.id = 0;
    edges.type = visualization_msgs::msg::Marker::LINE_LIST;
    edges.action = visualization_msgs::msg::Marker::ADD;
    edges.pose.orientation.w = 1.0;
    edges.scale.x = 0.01;  // line width [m]
    edges.color.r = 0.25f; edges.color.g = 0.25f; edges.color.b = 0.3f; edges.color.a = 0.8f;

    auto point = [](const Eigen::Vector3d& v) {
        geometry_msgs::msg::Point p;
        p.x = v.x(); p.y = v.y(); p.z = v.z();
        return p;
    };
    std::vector<map_obstacles::PolytopeMesh> meshes;
    meshes.reserve(obstacles.map_obstacle.size());
    double map_top = -std::numeric_limits<double>::infinity();
    for (const map_obstacles::MapObstacle& obstacle : obstacles.map_obstacle) {
        meshes.push_back(map_obstacles::polytopeMesh(obstacle.planes));
        for (const Eigen::Vector3d& v : meshes.back().vertices) {
            map_top = std::max(map_top, v.z());
        }
    }
    for (const map_obstacles::PolytopeMesh& mesh : meshes) {
        if (hide_ceiling && !mesh.vertices.empty()) {
            double bottom = std::numeric_limits<double>::infinity();
            for (const Eigen::Vector3d& v : mesh.vertices) {
                bottom = std::min(bottom, v.z());
            }
            if (bottom >= map_top - ceiling_band) {
                continue;  // ceiling (or something hanging from it)
            }
        }
        for (const auto& t : mesh.triangles) {
            for (const int v : t) {
                faces.points.push_back(point(mesh.vertices[static_cast<std::size_t>(v)]));
            }
        }
        for (const auto& e : mesh.edges) {
            edges.points.push_back(point(mesh.vertices[static_cast<std::size_t>(e[0])]));
            edges.points.push_back(point(mesh.vertices[static_cast<std::size_t>(e[1])]));
        }
    }
    visualization_msgs::msg::MarkerArray markers;
    markers.markers = {faces, edges};
    return markers;
}

MapMarkerPublisher::MapMarkerPublisher(rclcpp::Node& node, const std::string& topic,
                                       const map_obstacles::MapObstacles& obstacles, const bool hide_ceiling,
                                       const double ceiling_band)
    : markers_(toMapMarkers(obstacles, hide_ceiling, ceiling_band)) {
    publisher_ = node.create_publisher<visualization_msgs::msg::MarkerArray>(
        topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());
    timer_ = node.create_wall_timer(std::chrono::seconds(2), [this]() { publish(); });
}

void MapMarkerPublisher::setFrame(const std::string& frame) {
    if (frame.empty() || frame == frame_) {
        return;
    }
    frame_ = frame;
    publish();
}

void MapMarkerPublisher::publish() {
    if (frame_.empty()) {
        return;  // world frame not known yet (no state estimate so far)
    }
    for (auto& marker : markers_.markers) {
        marker.header.frame_id = frame_;
        marker.header.stamp = builtin_interfaces::msg::Time();  // 0: latest transform
    }
    publisher_->publish(markers_);
}

// ---- timing ----------------------------------------------------------------------------------------------------------

StepTimer::StepTimer() : start_(std::chrono::steady_clock::now()), last_(start_) {}

void StepTimer::lap(const std::string& step) {
    const auto now = std::chrono::steady_clock::now();
    steps_.emplace_back(step, std::chrono::duration<double, std::milli>(now - last_).count());
    last_ = now;
}

void StepTimer::value(const std::string& key, const double v) {
    values_.emplace_back(key, v);
}

diagnostic_msgs::msg::DiagnosticStatus StepTimer::toMsg(const std::string& name, const double stamp) const {
    diagnostic_msgs::msg::DiagnosticStatus msg;
    msg.name = name;
    msg.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    auto add = [&msg](const std::string& key, const double v) {
        diagnostic_msgs::msg::KeyValue kv;
        kv.key = key;
        char buffer[64];
        std::snprintf(buffer, sizeof(buffer), "%.6f", v);
        kv.value = buffer;
        msg.values.push_back(kv);
    };
    add("stamp", stamp);
    for (const auto& [step, ms] : steps_) {
        add(step, ms);
    }
    add("total", std::chrono::duration<double, std::milli>(last_ - start_).count());
    for (const auto& [key, v] : values_) {
        add(key, v);
    }
    return msg;
}

// ---- pose buffer ----------------------------------------------------------------------------------------------------

void PoseBuffer::add(const rclcpp::Time& stamp, const Eigen::Isometry3d& T_WB, const double buffer_duration) {
    poses_.emplace_back(stamp, T_WB);
    // keep only the last buffer_duration seconds (relative to the newest pose, not to now())
    const rclcpp::Time cutoff = stamp - rclcpp::Duration::from_seconds(buffer_duration);
    while (!poses_.empty() && poses_.front().first < cutoff) {
        poses_.pop_front();
    }
}

std::optional<Eigen::Isometry3d> PoseBuffer::at(const rclcpp::Time& stamp, const double max_time_offset) const {
    // nearest stored pose in time (states come at ~50 Hz, so at most ~10 ms away)
    const std::pair<rclcpp::Time, Eigen::Isometry3d>* best = nullptr;
    double best_dt = std::numeric_limits<double>::infinity();
    for (const auto& entry : poses_) {
        const double dt = std::abs((entry.first - stamp).seconds());
        if (dt < best_dt) {
            best_dt = dt;
            best = &entry;
        }
    }
    if (best == nullptr || best_dt > max_time_offset) {
        return std::nullopt;
    }
    return best->second;
}

double PoseBuffer::rotationDeg(const rclcpp::Time& stamp, const double window, const double max_time_offset) const {
    const auto now = at(stamp, max_time_offset);
    const auto before = at(stamp - rclcpp::Duration::from_seconds(window), max_time_offset);
    if (!now || !before) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    const Eigen::AngleAxisd delta(before->linear().transpose() * now->linear());
    return delta.angle() * 180.0 / M_PI;
}

// ---- tracking -------------------------------------------------------------------------------------------------------

std::vector<int> updateTracking(TrackerState& state, const std::vector<std::vector<Eigen::Vector3d>>& clusters,
                                const double scan_time, const clustering::ClusteringParams& params,
                                const double track_timeout, const double lidar_frequency,
                                const int tentative_missed_scans, collision_avoidance_msgs::msg::TrackingStats& stats) {
    using clustering::LidarObstacle;
    auto& tracks = state.tracks.lidar_obstacles;
    stats = collision_avoidance_msgs::msg::TrackingStats();

    // 1. delete tracks not seen for too long (relative to the scan stamp): confirmed ones after track_timeout,
    //    unconfirmed ones after more than tentative_missed_scans missed scans (+ 1.5 scan periods: the scan itself and
    //    a little slack for stamp jitter)
    const double tentative_timeout = (tentative_missed_scans + 1.5) / lidar_frequency;
    auto expired = [&](const LidarObstacle& track) {
        return scan_time - track.last_seen > (track.confirmed ? track_timeout : tentative_timeout);
    };
    double deleted_lifetime_sum = 0.0;
    for (const LidarObstacle& track : tracks) {
        if (!expired(track)) {
            continue;
        }
        if (track.confirmed) {
            ++stats.num_deleted;
            deleted_lifetime_sum += track.lifetime;
        } else {
            ++stats.num_tentative_dropped;
        }
    }
    stats.mean_lifetime_deleted = stats.num_deleted > 0 ? deleted_lifetime_sum / stats.num_deleted : 0.0;
    tracks.erase(std::remove_if(tracks.begin(), tracks.end(), expired), tracks.end());

    // 2. match the clusters to the tracks
    std::vector<int> cluster_track_ids =
        clustering::associateClusters(state.tracks, clusters, scan_time, params, state.next_track_id);

    // 3. statistics of this scan (confirmed tracks, see TrackingStats.msg)
    stats.num_clusters = static_cast<int>(clusters.size());
    stats.max_speed = 0.0;
    stats.max_speed_id = -1;
    std::vector<double> lifetimes;
    lifetimes.reserve(tracks.size());
    std::vector<int> unconfirmed_ids;
    for (const LidarObstacle& track : tracks) {
        if (!track.confirmed) {
            ++stats.num_tentative;
            unconfirmed_ids.push_back(track.ID);
            continue;
        }
        const bool matched_now = track.last_seen == scan_time;
        const bool confirmed_now =
            matched_now && static_cast<std::size_t>(track.num_matches) == std::max<std::size_t>(1, params.min_matches);
        stats.num_new += confirmed_now ? 1 : 0;
        stats.num_matched += (matched_now && !confirmed_now) ? 1 : 0;
        stats.num_moving += track.motion == 1 ? 1 : 0;
        lifetimes.push_back(track.lifetime);
        if (matched_now) {
            const double speed = track.v.norm();
            if (speed > stats.max_speed || stats.max_speed_id < 0) {
                stats.max_speed = speed;
                stats.max_speed_id = track.ID;
            }
        }
    }
    stats.num_tracks = static_cast<int>(lifetimes.size());
    state.num_confirmed_total += stats.num_new;
    stats.total_tracks_created = state.next_track_id;
    stats.total_tracks_confirmed = state.num_confirmed_total;
    if (!lifetimes.empty()) {
        double sum = 0.0;
        for (const double lifetime : lifetimes) {
            sum += lifetime;
        }
        stats.mean_lifetime = sum / static_cast<double>(lifetimes.size());
        stats.max_lifetime = *std::max_element(lifetimes.begin(), lifetimes.end());
        std::nth_element(lifetimes.begin(), lifetimes.begin() + lifetimes.size() / 2, lifetimes.end());
        stats.median_lifetime = lifetimes[lifetimes.size() / 2];
    }

    // clusters of unconfirmed tracks keep their points in the cluster cloud, but with track ID -1
    for (int& id : cluster_track_ids) {
        if (std::find(unconfirmed_ids.begin(), unconfirmed_ids.end(), id) != unconfirmed_ids.end()) {
            id = -1;
        }
    }
    return cluster_track_ids;
}

}  // namespace clustering_nodes

// ==== the node =======================================================================================================

namespace {

/// @brief Range image layout from the node parameters (rings x azimuth bins, range limits as for the points).
clustering::RangeImageParams rangeImageParams(const clustering::Params& params) {
    clustering::RangeImageParams image{};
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
    // tracking parameters of the library; validation guarantees positive values
    clustering_params_.num_measurements = static_cast<std::size_t>(params_.history.num_measurements);
    clustering_params_.min_measurements = static_cast<std::size_t>(params_.history.min_measurements);
    clustering_params_.max_static_speed = params_.history.max_static_speed;
    clustering_params_.dynamic_scans = static_cast<std::size_t>(params_.history.dynamic_scans);
    clustering_params_.static_again_speed = params_.history.static_again_speed;
    clustering_params_.max_association_distance = params_.history.max_association_distance;
    clustering_params_.min_matches = static_cast<std::size_t>(params_.history.min_matches);
    clustering_params_.reorient_ratio = params_.history.reorient_ratio;
    clustering_params_.min_size = params_.history.min_size;
    clustering_params_.shrink_speed = params_.history.shrink_speed;
    // validation (one_of) guarantees "faces", "centroid", "kf", "kf_faces" or "box_kalman_filter"
    clustering_params_.velocity_method = params_.history.velocity_method == "centroid" ? clustering::VelocityMethod::Centroid
                                         : params_.history.velocity_method == "kf"     ? clustering::VelocityMethod::KF
                                         : params_.history.velocity_method == "kf_faces" ? clustering::VelocityMethod::KFFaces
                                         : params_.history.velocity_method == "box_kalman_filter" ? clustering::VelocityMethod::BoxKalmanFilter
                                                                                       : clustering::VelocityMethod::Faces;
    clustering_params_.kf_sigma_a = params_.history.kf_sigma_a;
    clustering_params_.kf_sigma_meas = params_.history.kf_sigma_meas;
    clustering_params_.kf_faces_sigma_meas = params_.history.kf_faces_sigma_meas;
    clustering_params_.kf_sigma_v0 = params_.history.kf_sigma_v0;
    clustering_params_.kf_gate = params_.history.kf_gate;

    // validation (one_of) guarantees "euclidean" or "angle"
    flic_params_.criterion = params_.flic.criterion == "angle" ? clustering::FlicCriterion::Angle
                                                                : clustering::FlicCriterion::Euclidean;
    flic_params_.distance_threshold = params_.flic.distance_threshold;

    // split of large, sparsely filled clusters
    split_params_.max_fill_factor = params_.split.max_fill_factor;
    split_params_.min_extent = params_.split.min_extent;
    split_params_.fill_voxel = params_.split.fill_voxel;
    split_params_.ratio = params_.split.ratio;
    split_params_.slice = params_.split.slice;
    split_params_.max_boxes = static_cast<int>(params_.split.max_boxes);
    split_params_.min_box_points = static_cast<std::size_t>(params_.split.min_box_points);
    split_params_.min_thickness = params_.split.min_thickness;
    split_params_.reuse = params_.split.reuse;
    split_params_.reuse_ratio = params_.split.reuse_ratio;
    split_params_.reuse_margin = params_.split.reuse_margin;
    split_params_.reuse_max_growth = params_.split.reuse_max_growth;
    // validation (one_of) guarantees "split" or "patches"
    split_params_.method =
        params_.split.method == "patches" ? clustering::SplitMethod::Patches : clustering::SplitMethod::Split;
    split_params_.patch_rows = static_cast<int>(params_.split.patch_rows);
    split_params_.patch_cols = static_cast<int>(params_.split.patch_cols);
    split_params_.min_patch_points = static_cast<std::size_t>(params_.split.min_patch_points);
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
    const std::string map_path = clustering_nodes::resolveMapPath(map_params_.map.path);
    obstacles_ = map_obstacles::loadMapObstacles(map_path);
    map_marker_pub_ = std::make_unique<clustering_nodes::MapMarkerPublisher>(
        *this, params_.topics.output.map_markers, obstacles_, params_.map_visualization.hide_ceiling,
        params_.map_visualization.ceiling_band);
    RCLCPP_INFO(get_logger(), "Loaded %zu obstacles of the offline map from %s", obstacles_.map_obstacle.size(),
                map_path.c_str());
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
    split_marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(params_.topics.output.split_markers,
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

    // points of known obstacles: masked, not removed (the range image refers to the points by index)
    const std::vector<bool> known = clustering::knownPointMask(obstacles_, points, params_.map_removal.margin);
    std::vector<bool> valid(points.size());
    for (std::size_t i = 0; i < known.size(); ++i) {
        valid[i] = !known[i];
    }
    std::vector<Eigen::Vector3d> unknown_points;
    unknown_points.reserve(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
        if (valid[i]) {
            unknown_points.push_back(points[i]);
        }
    }

    timer.lap("map_mask");

    // FLIC on the range image of this scan; distances in the world frame (same as in the sensor frame)
    image_.build(sensor_points, rings, &valid);
    timer.lap("range_image");
    const std::vector<int> labels = clustering::flicClustering(image_, points, flic_params_);
    const std::vector<std::vector<Eigen::Vector3d>> all_clusters = clustering::splitClusters(points, labels);
    timer.lap("flic");

    // indices of each cluster's points into points (patches need their pixels in the range image)
    std::vector<std::vector<std::size_t>> cluster_indices;
    if (params_.split.enabled && split_params_.method == clustering::SplitMethod::Patches) {
        cluster_indices.resize(all_clusters.size());
        for (std::size_t i = 0; i < labels.size(); ++i) {
            if (labels[i] > 0) {
                cluster_indices[static_cast<std::size_t>(labels[i] - 1)].push_back(i);
            }
        }
    }
    const Eigen::Vector3d sensor_origin = T_WS.translation();

    // split: large clusters with a low fill factor (desks, chairs, shelves touching each other) are split into parts
    // (boxes of the previous scan if they still fit, else splitBoxes or patchBoxes); the points of each part are tracked
    // as a cluster
    std::vector<std::vector<Eigen::Vector3d>> clusters;  // tracked
    std::vector<clustering::OrientedBox> split_boxes;    // of this scan, for reuse and RViz
    int n_split = 0;   // clusters split
    int n_reused = 0;  // of them, with the previous scan's boxes
    std::vector<bool> claimed(previous_split_boxes_.size(), false);  // old boxes taken by a cluster of this scan
    for (std::size_t k = 0; k < all_clusters.size(); ++k) {
        const auto& cluster = all_clusters[k];
        if (!params_.split.enabled ||
            !clustering::needsSplit(cluster, clustering::fitAlignedBox(cluster, clustering_params_), split_params_)) {
            clusters.push_back(cluster);
            continue;
        }
        ++n_split;
        std::vector<clustering::OrientedBox> boxes;
        if (split_params_.reuse) {
            boxes = clustering::reuseBoxes(previous_split_boxes_, claimed, cluster, split_params_);
            n_reused += boxes.empty() ? 0 : 1;
        }
        if (boxes.empty()) {
            boxes = split_params_.method == clustering::SplitMethod::Split
                        ? clustering::splitBoxes(cluster, split_params_)
                        : clustering::patchBoxes(image_, points, cluster_indices[k], sensor_origin, split_params_);
        }
        if (boxes.empty()) {  // patches: no pixel of the cluster in the image (should not happen)
            clusters.push_back(cluster);
            continue;
        }
        split_boxes.insert(split_boxes.end(), boxes.begin(), boxes.end());
        for (auto& part : clustering::partitionByBoxes(cluster, boxes)) {
            clusters.push_back(std::move(part));
        }
    }
    previous_split_boxes_ = split_boxes;
    timer.lap("split");

    // tracking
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
    cluster_pub_->publish(clustering_nodes::toClusterCloud(header, clusters, cluster_track_ids));
    split_marker_pub_->publish(clustering_nodes::toSplitMarkers(header, split_boxes));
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
        timer.value("n_split", static_cast<double>(n_split));
        timer.value("n_split_reused", static_cast<double>(n_reused));
        timer.value("n_split_boxes", static_cast<double>(split_boxes.size()));
        timer.value("n_tracked_clusters", static_cast<double>(clusters.size()));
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
