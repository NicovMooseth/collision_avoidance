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

#include "map_obstacles/half_plane.hpp"

#include "cbf_safety_filter/cbf_filter.hpp"
#include "cbf_safety_filter/collision_checking.hpp"
#include "cbf_safety_filter/ekf/drone_model.hpp"
#include "cbf_safety_filter/ekf/types.hpp"
#include "cbf_safety_filter/collision_checking.hpp"

class CbfNode : public rclcpp::Node {
    public: 
        CbfNode();

    private:
        void controllerCallback(const geometry_msgs::msg::TwistStamped& msg);
        /// @brief ID label of every map obstacle (ns "map_ids", visualization.SHOW_MAP_IDS); skips the obstacles that
        ///        already have a red "unsafe_map_id" label in markers
        void appendMapIdMarkers(const std_msgs::msg::Header& header, visualization_msgs::msg::MarkerArray& markers) const;

        void trackedObstacleCallback(const collision_avoidance_msgs::msg::LidarObstacleArray& msg);

        void stateCallback(const nav_msgs::msg::Odometry& msg);

        // PARAMS
        std::unique_ptr<cbf::ParamListener> param_listener_;
        cbf::Params params_;

        // SUBSCRIBERS
        // reference input
        rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr input_sub_;
        // state estimate
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr state_sub_;
        // tracked obstacles from lidar
        rclcpp::Subscription<collision_avoidance_msgs::msg::LidarObstacleArray>::SharedPtr tracked_obstacle_sub_;

        // PUBLISHERS
        // CBF optimal input
        rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr input_pub_;
        // Active constraints (for visualization)
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr constraint_marker_pub_;

        // OBSTACLES
        // loaded once from offline map (map_obstacles/maps)
        std::vector<cbf_safety_filter::Obstacle> map_obstacles_;
        std::vector<Eigen::Vector3d> map_label_positions_;  ///< [m] ID label position of each map obstacle (top center)
        // created from lidar scans
        std::vector<cbf_safety_filter::Obstacle> tracked_obstacles_;


        std::optional<ekf_estimator::StateVec> state_;
        std::string state_frame_;
        cbf_safety_filter::BarrierFunctionParams bf_params_{};
        std::optional<ekf_estimator::DroneModel> model_;
        cbf_safety_filter::PredictionParams prediction_params_{};  ///< collision prediction (collision_checking.hpp)
        
        /// Commands sent (send time, command), oldest first: the one the drone applies now and the ones not applied
        /// yet (sent during the last INPUT_DELAY_SEC).
        std::deque<std::pair<rclcpp::Time, ekf_estimator::InputVec>> pending_;

};