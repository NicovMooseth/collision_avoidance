// Implementation of cbf_node: read parameters, keep the latest state and obstacles,
// convert ROS messages <-> library types and publish. No CBF math belongs here.
#include "cbf_safety_filter/nodes/cbf_node.hpp"

#include "cbf_safety_filter/cbf_filter.hpp"

#include "map_obstacles/map_obstacles.hpp"  // MapObstacle, loadMapObstacles, polytopeMesh

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <algorithm>
#include <cmath>
#include <deque>
#include <cstdio>
#include <filesystem>
#include <limits>
#include <string>
#include <vector>

namespace {

/// @brief map.path -> absolute path: a relative path is relative to the share directory of map_obstacles
///        (its maps/ folder is installed there), an absolute path is returned unchanged.
std::string resolveMapPath(const std::string& path) {
    const std::filesystem::path p(path);
    if (p.is_absolute()) {
        return path;
    }
    return (std::filesystem::path(ament_index_cpp::get_package_share_directory("map_obstacles")) / p).string();
}

/// @brief Obstacle of the offline map -> obstacle of the filter. Same fields as a LiDAR obstacle; the tracking
///        fields get the MAP defaults (never measured, not moving). The planes are pcd_constraints::HalfPlane in
///        both, so they are copied as they are.
cbf_safety_filter::Obstacle toFilterObstacle(const map_obstacles::MapObstacle& obs) {
    cbf_safety_filter::Obstacle obstacle;
    obstacle.id = obs.id;
    obstacle.motion = -1;                          // MAP
    obstacle.last_seen = {-1, 0};                  // never measured
    obstacle.num_matches = -1;                     // not tracked
    obstacle.center = Eigen::Vector3d::Zero();     // not used for map obstacles
    obstacle.velocity = Eigen::Vector3d::Zero();   // static
    obstacle.planes = obs.planes;
    return obstacle;
}

/// @brief Convert the EKF state estimate (nav_msgs/Odometry) into the 13-entry model state.
///        In the bag, frame_id = map and the twist.linear velocity is in the world frame (map),
///        matching VX, VY, VZ of the model.
///        UF_ROLL / UF_PITCH (lagged command) are not in Odometry; they are set to the current tilt,
///        which is where the tilt servo settles (d_roll -> uf_roll), so the prediction starts steady.
/// @param msg state estimate from /filter/state_estimate
/// @return state vector, layout see ekf_estimator/types.hpp
ekf_estimator::StateVec toStateVec(const nav_msgs::msg::Odometry& msg) {
    using namespace ekf_estimator;
    const auto& p = msg.pose.pose.position;
    const auto& q = msg.pose.pose.orientation;
    const auto& v = msg.twist.twist.linear;
    const auto& w = msg.twist.twist.angular;

    // quaternion -> roll, pitch, yaw (ZYX convention)
    const double roll  = std::atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y));
    const double pitch = std::asin(std::clamp(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0));
    const double yaw   = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));

    StateVec x = StateVec::Zero();
    x(PX) = p.x;  x(PY) = p.y;  x(PZ) = p.z;
    x(VX) = v.x;  x(VY) = v.y;  x(VZ) = v.z;
    x(DROLL) = roll;   x(DPITCH) = pitch;  // tilt angles
    x(WROLL) = w.x;    x(WPITCH) = w.y;    // tilt rates (body rates, close to angle rates for small tilts)
    x(YAW) = yaw;
    x(UF_ROLL)  = roll;                    // TODO: Is this needed? How much is this affecting estimation of state ~0.1 s ahead
    x(UF_PITCH) = pitch;
    return x;
}


/// @brief shape_msgs/Plane coef = [n_x, n_y, n_z, offset] -> HalfPlane (same convention: free side n·p + offset >= 0).
pcd_constraints::HalfPlane toHalfPlane(const shape_msgs::msg::Plane& plane) {
    const auto& c = plane.coef;
    pcd_constraints::HalfPlane hp;
    hp.normal = Eigen::Vector3d(c[0], c[1], c[2]);
    hp.offset = c[3];
    return hp;
}

/// @brief ROS time -> Time of the filter.
cbf_safety_filter::Time toTime(const builtin_interfaces::msg::Time& t) {
    return {static_cast<int>(t.sec), static_cast<int>(t.nanosec)};
}

/// @brief Tracked obstacles of the clustering node (FLIC) -> obstacles of the filter, one per track.
///        Positions and planes are at last_seen (world frame of the state estimate). lifetime is not used.
std::vector<cbf_safety_filter::Obstacle> toFilterObstacles(const collision_avoidance_msgs::msg::LidarObstacleArray& msg) {
    std::vector<cbf_safety_filter::Obstacle> obstacles;
    obstacles.reserve(msg.obstacles.size());
    for (const auto& o : msg.obstacles) {
        cbf_safety_filter::Obstacle obstacle;
        obstacle.id = o.id;
        obstacle.motion = static_cast<int>(o.motion);  // STATIC (0) or LINEAR (1)
        obstacle.last_seen = toTime(o.last_seen);
        obstacle.lifetime = o.lifetime;
        obstacle.num_matches = o.num_matches;
        obstacle.center = Eigen::Vector3d(o.center.x, o.center.y, o.center.z);
        obstacle.velocity = Eigen::Vector3d(o.velocity.x, o.velocity.y, o.velocity.z);
        obstacle.planes.reserve(o.planes.size());
        for (const auto& plane : o.planes) {
            obstacle.planes.push_back(toHalfPlane(plane));
        }
        obstacles.push_back(obstacle);
    }
    return obstacles;
}

/// @brief Command message -> model input. Convention (see ekf_estimator/types.hpp):
///        roll = linear.y, pitch = linear.x, yaw_rate = angular.z, v_z = linear.z
ekf_estimator::InputVec toInputVec(const geometry_msgs::msg::TwistStamped& msg) {
    using namespace ekf_estimator;
    InputVec u = InputVec::Zero();
    u(U_ROLL)   = msg.twist.linear.y;
    u(U_PITCH)  = msg.twist.linear.x;
    u(YAW_RATE) = msg.twist.angular.z;
    u(U_VEL_Z)  = msg.twist.linear.z;
    return u;
}

/// @brief Model input -> command message, inverse of toInputVec(). The header is set by the caller.
geometry_msgs::msg::TwistStamped toInputMsg(const ekf_estimator::InputVec& input) {
    using namespace ekf_estimator;
    geometry_msgs::msg::TwistStamped msg;
    msg.twist.linear.y  = input(U_ROLL);
    msg.twist.linear.x  = input(U_PITCH);
    msg.twist.angular.z = input(YAW_RATE);
    msg.twist.linear.z  = input(U_VEL_Z);
    return msg;
}

/// @brief Generated ROS parameters -> barrier function parameters of the core library.
cbf_safety_filter::BarrierFunctionParams toBarrierFunctionParams(const cbf::Params& p) {
    cbf_safety_filter::BarrierFunctionParams bf;
    bf.r_safety   = p.barrier_function.R_SAFETY;
    bf.t_reaction = p.barrier_function.T_REACTION;
    bf.alpha      = p.barrier_function.ALPHA;
    bf.max_tilt   = p.barrier_function.MAX_TILT;
    bf.max_v_z    = p.barrier_function.MAX_V_Z;
    bf.dt         = p.barrier_function.DT;
    bf.rho        = p.optimization.RHO;
    bf.method     = p.barrier_function.METHOD == "LSE" ? cbf_safety_filter::BarrierMethod::LSE
                                                       : cbf_safety_filter::BarrierMethod::MaxH;  // validated: max_h or LSE
    bf.k_lse      = p.barrier_function.K_LSE;
    return bf;
}

/// @brief Generated ROS parameters -> drone model parameters (g keeps its default).
ekf_estimator::ModelParams toModelParams(const cbf::Params& p) {
    ekf_estimator::ModelParams m;
    m.C               = p.model.C;
    m.OMEGA_0         = p.model.omega_0;
    m.ETA             = p.model.ETA;
    m.TAUZ_INV        = p.model.TAUZ_INV;
    m.TAU_CMD         = p.model.TAU_CMD;
    m.INPUT_DELAY_SEC = p.model.INPUT_DELAY_SEC;
    return m;
}

/// @brief Point message from an Eigen vector.
geometry_msgs::msg::Point toPoint(const Eigen::Vector3d& p) {
    geometry_msgs::msg::Point point;
    point.x = p.x();
    point.y = p.y();
    point.z = p.z();
    return point;
}

/// Draw h_obs as text above each boundary (ns "cbf_h"). Disabled for now.
constexpr bool kShowBarrierText = false;

/// @brief CBF boundary of every obstacle the filter used (FilterDebug), as markers. Starts with DELETEALL, so
///        markers of obstacles that are gone disappear. Per obstacle (id = index in the filter's obstacles):
///          ns "cbf_boundary"  edges of the boundary h = 0 (no faces). Each edge is colored by the largest weight
///                             of the planes it lies on: grey (0) -> red (1); max_h: the edges of the active face
///          ns "cbf_h"         h_obs [m] above the boundary, only if kShowBarrierText
///        Only obstacles with h_obs < h_max are drawn (the relevant ones). Obstacles whose boundary is not closed
///        (e.g. a single half-plane) are skipped.
///
///        marker_distance >= 0: the fixed part of the margin (r_safety, and log(m)/k for LSE) is replaced by
///        marker_distance, so at rest each marker sits marker_distance outside its obstacle and it is clear which
///        obstacle it belongs to. The velocity part of the margin is kept: the marker still grows towards the faces
///        the drone approaches. This is NOT the true boundary. marker_distance < 0: the true boundary h = 0.
/// @param obstacles the obstacles passed to safety_filter() (barrier.obstacle_index points into them)
/// @param h_max [m] threshold on h_obs (visualization.MARKER_H_MAX)
/// @param marker_distance [m] distance of the marker to its obstacle at rest (visualization.MARKER_DISTANCE)
visualization_msgs::msg::MarkerArray toBarrierMarkers(const std_msgs::msg::Header& header,
                                                      const cbf_safety_filter::FilterDebug& debug,
                                                      const std::vector<cbf_safety_filter::Obstacle>& obstacles,
                                                      double h_max, double marker_distance) {
    using visualization_msgs::msg::Marker;
    constexpr double kOnPlaneTol = 1e-3;  // [m] same tolerance as polytopeMesh() for "corner lies on the plane"

    visualization_msgs::msg::MarkerArray markers;
    Marker clear;
    clear.header = header;
    clear.action = Marker::DELETEALL;
    markers.markers.push_back(clear);

    for (const cbf_safety_filter::ObstacleBarrier& barrier : debug.barriers) {
        if (barrier.h_obs >= h_max) {
            continue;  // far from the boundary: not relevant (also saves the polytopeMesh() call)
        }

        // planes to draw: the true boundary, or the obstacle moved out by marker_distance + velocity margin
        std::vector<cbf_safety_filter::HalfPlane> planes = barrier.boundary;
        if (marker_distance >= 0.0) {
            const std::vector<cbf_safety_filter::HalfPlane>& obstacle_planes =
                obstacles[barrier.obstacle_index].planes;
            for (std::size_t i = 0; i < planes.size(); ++i) {
                planes[i].offset = obstacle_planes[i].offset - marker_distance - barrier.velocity_margin[i];
            }
        }
        const map_obstacles::PolytopeMesh mesh = map_obstacles::polytopeMesh(planes);
        if (mesh.edges.empty()) {
            continue;
        }
        const int id = static_cast<int>(barrier.obstacle_index);

        Marker edges;
        edges.header = header;
        edges.ns = "cbf_boundary";
        edges.id = id;
        edges.type = Marker::LINE_LIST;
        edges.action = Marker::ADD;
        edges.pose.orientation.w = 1.0;
        edges.scale.x = 0.03;  // line width [m]
        edges.color.a = 1.0f;  // the per-vertex colors below are used
        for (const auto& edge : mesh.edges) {
            const Eigen::Vector3d& a = mesh.vertices[edge[0]];
            const Eigen::Vector3d& b = mesh.vertices[edge[1]];
            // an edge lies on the planes that contain both of its corners (two for a box)
            double w_max = 0.0;
            for (std::size_t i = 0; i < planes.size(); ++i) {
                const cbf_safety_filter::HalfPlane& plane = planes[i];
                if (std::abs(plane.normal.dot(a) + plane.offset) < kOnPlaneTol &&
                    std::abs(plane.normal.dot(b) + plane.offset) < kOnPlaneTol) {
                    w_max = std::max(w_max, barrier.weights[i]);
                }
            }
            const float w = static_cast<float>(std::clamp(w_max, 0.0, 1.0));
            std_msgs::msg::ColorRGBA color;
            color.r = 0.5f + 0.5f * w;
            color.g = 0.5f - 0.3f * w;
            color.b = 0.5f - 0.4f * w;
            color.a = 0.6f + 0.4f * w;
            edges.points.push_back(toPoint(a));
            edges.points.push_back(toPoint(b));
            edges.colors.push_back(color);
            edges.colors.push_back(color);
        }
        markers.markers.push_back(edges);

        if (kShowBarrierText) {
            // h_obs, centered above the boundary
            Eigen::Vector3d top = Eigen::Vector3d::Zero();
            double z_max = -std::numeric_limits<double>::infinity();
            for (const Eigen::Vector3d& vertex : mesh.vertices) {
                top += vertex;
                z_max = std::max(z_max, vertex.z());
            }
            top /= static_cast<double>(mesh.vertices.size());
            top.z() = z_max + 0.3;

            Marker text;
            text.header = header;
            text.ns = "cbf_h";
            text.id = id;
            text.type = Marker::TEXT_VIEW_FACING;
            text.action = Marker::ADD;
            text.pose.position = toPoint(top);
            text.pose.orientation.w = 1.0;
            text.scale.z = 0.3;  // text height [m]
            text.color.r = text.color.g = text.color.b = 1.0f;
            text.color.a = 1.0f;
            char label[32];
            std::snprintf(label, sizeof(label), "h=%.2f", barrier.h_obs);
            text.text = label;
            markers.markers.push_back(text);
        }
    }
    return markers;
}

}  // namespace

CbfNode::CbfNode() : Node("cbf_node") {
    param_listener_ = 
        std::make_unique<cbf::ParamListener>(get_node_parameters_interface());
    params_ = param_listener_->get_params();

    // convert the ROS parameters once into the types of the core library
    bf_params_ = toBarrierFunctionParams(params_);
    model_.emplace(toModelParams(params_));

    // obstacles of the offline map (static, loaded once), used together with the LiDAR obstacles of every scan
    const std::string map_path = resolveMapPath(params_.map.path);
    for (const auto& obs : map_obstacles::loadMapObstacles(map_path).map_obstacle) {
        
        map_obstacles_.push_back(toFilterObstacle(obs));
    }
    RCLCPP_INFO(get_logger(), "loaded %zu map obstacles from %s", map_obstacles_.size(), map_path.c_str());

    // PUBLISHER
    input_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(params_.topics.output.safe_command, rclcpp::QoS(10));
    constraint_marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(params_.topics.output.constraint_marker, rclcpp::QoS(10));

    // SUBSCRIBERS
    input_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
        params_.topics.input.nominal_command, rclcpp::SensorDataQoS(),
        [this](const geometry_msgs::msg::TwistStamped& msg) {controllerCallback(msg); }
    );

    state_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        params_.topics.input.state, rclcpp::SensorDataQoS(),
        [this](const nav_msgs::msg::Odometry& msg) {stateCallback(msg); }
    );
    
    tracked_obstacle_sub_ = create_subscription<collision_avoidance_msgs::msg::LidarObstacleArray>(
        params_.topics.input.tracked_obstacles, rclcpp::SensorDataQoS(),
        [this](const collision_avoidance_msgs::msg::LidarObstacleArray& msg) {trackedObstacleCallback(msg); });
}

void CbfNode::trackedObstacleCallback(const collision_avoidance_msgs::msg::LidarObstacleArray& msg) {
    tracked_obstacles_ = toFilterObstacles(msg);
}

void CbfNode::controllerCallback(const geometry_msgs::msg::TwistStamped& msg) {
    if (!state_) {
        return;  // no state estimate yet: nothing to filter with
    }
    const rclcpp::Time t = now();

    // drop commands the drone already applies (sent more than INPUT_DELAY_SEC ago)
    const rclcpp::Time cutoff = t - rclcpp::Duration::from_seconds(model_->params().INPUT_DELAY_SEC);
    while (!pending_.empty() && pending_.front().first < cutoff) {
        pending_.pop_front();
    }
    std::deque<ekf_estimator::InputVec> u_sent;
    for (const auto& [stamp, u_pending] : pending_) {
        u_sent.push_back(u_pending);
    }

    const ekf_estimator::InputVec u_ref = toInputVec(msg);

    // all obstacles: offline map and FLIC tracked obstacles (latest scan)
    std::vector<cbf_safety_filter::Obstacle> obstacles;
    obstacles.reserve(map_obstacles_.size() + tracked_obstacles_.size());
    obstacles.insert(obstacles.end(), map_obstacles_.begin(), map_obstacles_.end());
    obstacles.insert(obstacles.end(), tracked_obstacles_.begin(), tracked_obstacles_.end());

    ekf_estimator::InputVec u = u_ref;
    double slack = 0.0;
    int num_rows = 0;
    // the barriers for the markers are only computed if someone listens
    const bool publish_markers = constraint_marker_pub_->get_subscription_count() > 0;
    cbf_safety_filter::FilterDebug debug;
    if (!cbf_safety_filter::safety_filter(*state_, obstacles, u_sent, u_ref, u,
                                            *model_, bf_params_, slack, num_rows,
                                            publish_markers ? &debug : nullptr)) {
        // TODO: decide on a fallback (u_ref unchanged is sent for now)
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "CBF QP failed, sending the nominal command");
    }

    // keep yaw rate
    u(ekf_estimator::YAW_RATE) = u_ref(ekf_estimator::YAW_RATE);

    auto out = toInputMsg(u);
    out.header.stamp = t;
    out.header.frame_id = msg.header.frame_id;

    // publish the largest slack (one per CBF row) on out.twist.angular.x
    out.twist.angular.x = slack;
    // publish num_rows on out.twist.angular.y
    out.twist.angular.y = num_rows;

    input_pub_->publish(out);

    // CBF boundary of every obstacle, in the frame of the state estimate (the obstacles are in the same frame)
    if (publish_markers) {
        std_msgs::msg::Header header;
        header.stamp = t;
        header.frame_id = state_frame_;
        constraint_marker_pub_->publish(toBarrierMarkers(header, debug, obstacles, params_.visualization.MARKER_H_MAX,
                                                         params_.visualization.MARKER_DISTANCE));
    }

    // remember what was sent, for the delay prediction
    // (bag replay: the drone flew the nominal commands, so store u_ref instead of u there)
    pending_.emplace_back(t, u);
}

void CbfNode::stateCallback(const nav_msgs::msg::Odometry& msg) {
    state_ = toStateVec(msg);
    state_frame_ = msg.header.frame_id;
}
