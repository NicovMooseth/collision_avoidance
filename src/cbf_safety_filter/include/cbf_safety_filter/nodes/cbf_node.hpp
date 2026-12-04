// Declaration of cbf_node: the safety filter.
// Subscribes to the obstacles of flic_clustering_node (tracked obstacles), state estimate and nominal command;
// loads the obstacles of the offline map; publishes the safe command.
// Node headers hold only the ROS plumbing; the filter itself is cbf_safety_filter::CbfFilter.
#pragma once

#include <rclcpp/rclcpp.hpp>
#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include "collision_avoidance_msgs/msg/lidar_obstacle_array.hpp"

#include "cbf_safety_filter/cbf_parameters.hpp"

#include "pcd_constraints/constraints.hpp"

#include "cbf_safety_filter/cbf_filter.hpp"
#include "cbf_safety_filter/ekf/drone_model.hpp"
#include "cbf_safety_filter/ekf/types.hpp"

class CbfNode : public rclcpp::Node {
    public: 
        CbfNode();

    private:
        /// @brief Filter the nominal command with the CBF and publish the safe command.
        void controllerCallback(const geometry_msgs::msg::TwistStamped& msg);

        /// @brief Store the obstacles of the latest FLIC scan (tracked clusters).
        void trackedObstacleCallback(const collision_avoidance_msgs::msg::LidarObstacleArray& msg);

        void stateCallback(const nav_msgs::msg::Odometry& msg);

        // PARAMS
        std::unique_ptr<cbf::ParamListener> param_listener_;
        cbf::Params params_;

        // SUBSCRIBERS
        rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr input_sub_;
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr state_sub_;
        rclcpp::Subscription<collision_avoidance_msgs::msg::LidarObstacleArray>::SharedPtr tracked_obstacle_sub_;

        // PUBLISHERS
        rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr input_pub_;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr constraint_marker_pub_;

        // obstacles in the filter's type (converted on arrival), all in the world / map frame
        std::vector<cbf_safety_filter::Obstacle> map_obstacles_;        ///< of the offline map (path_map), loaded once
        std::vector<cbf_safety_filter::Obstacle> tracked_obstacles_;      ///< of the FLIC clustering node, latest scan
        std::optional<ekf_estimator::StateVec> state_;
        std::string state_frame_;  ///< frame_id of the state estimate (world / map), used for the markers

        cbf_safety_filter::BarrierFunctionParams bf_params_;
        std::optional<ekf_estimator::DroneModel> model_;
        /// Commands sent but not yet applied by the drone (send time, command), oldest first.
        std::deque<std::pair<rclcpp::Time, ekf_estimator::InputVec>> pending_;

};