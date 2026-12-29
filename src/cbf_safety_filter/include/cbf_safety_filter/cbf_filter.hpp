#pragma once

#include <Eigen/Core>

#include <deque>
#include <vector>

#include "cbf_safety_filter/ekf/drone_model.hpp"
#include "map_obstacles/half_plane.hpp"

using ekf_estimator::StateVec;
using ekf_estimator::InputVec;
using ekf_estimator::DroneModel;
using ekf_estimator::ModelParams;

namespace cbf_safety_filter {

    using HalfPlane = map_obstacles::HalfPlane;

    /// @brief used to select the method to compute CBF boundary
    enum class BarrierMethod {
        MaxH,
        LSE,
    };

    /// @brief Tuning of the barrier function h(x) and the limits of the safe command. No defaults here: the node
    ///        fills every field from the ROS parameters (src/cbf_params.yaml, which holds the defaults).
    struct BarrierFunctionParams {
        double r_safety;    ///< [m]     extra distance kept to every half-plane
        double t_reaction;  ///< [s]     reaction time: distance travelled before braking starts is t_reaction * v
        double alpha;       ///< [1/s]   CBF gain in h_dot >= -alpha * h (larger = approaches the boundary faster)
        double max_tilt;    ///< [rad]   limit of the total tilt (roll and pitch combined: tan² roll + tan² pitch <= tan² max_tilt)
        double max_v_z;     ///< [m/s]   limit for the vertical velocity command
        double dt;          ///< [s]     step of the collision prediction (not used by the filter itself)
        double rho;         ///< [-]     QP weight of the slacks s_i (larger = constraints are relaxed less)
        BarrierMethod method;  ///< how the planes of an obstacle are combined into h_obs
        double k_lse;  ///< [1/m]   sharpness of the LSE smooth max; at most log(n)/k below max_i h_i (n planes used)
        int lse_max_planes = 3;  ///< [-] LSE over the planes with the largest h_i only, at most this many (n);
                                 ///<     <= 0: all planes of the obstacle
        double obstacle_range;  ///< [m]  only obstacles with h_obs <= obstacle_range get a CBF row; < 0: all obstacles
        bool obstacle_velocity;  ///< true: moving obstacles (motion 1) use the relative velocity v - v_obs in h and
                                 ///<       h_dot (their planes must be at the time of x_hat, see obstacleAt())
    };

    /// @brief A command as the drone applies it: from t_start on until the next command starts.
    ///        t_start [s] relative to now = send time + INPUT_DELAY_SEC - now; <= 0 for the command applied right now.
    struct TimedInput {
        double t_start;
        InputVec u;
    };

    /// @brief Used to track when obstacles arrive / disappear
    struct Time {
        int sec;
        int nanosec;
    };

    /// @brief Convex obstacle: the intersection of the obstacle sides of its half-planes (world / map frame).
    ///        HalfPlane convention: normals point out of the obstacle towards free space, free side
    ///        normal.dot(p) + offset >= 0. p is inside iff normal.dot(p) + offset < 0 for all planes.
    struct Obstacle {
        int id = -1;                                         ///< ID in its source (map CSV, clustering), for debugging
        int motion = 0;                                          ///< MAP (-1), STATIC (0) or LINEAR (1) 
        Time last_seen = {-1, 0};  
        double lifetime = -1.0;                                  ///< [s] how long the obstacle has been tracked; MAP (-1)
        int num_matches = 0;                                     ///< MAP (-1)
        Eigen::Vector3d center= Eigen::Vector3d::Zero();                              ///< MAP (-1)
        Eigen::Vector3d velocity = Eigen::Vector3d::Zero();  ///< [m/s] world frame; 0 for static obstacles (map)
        std::vector<HalfPlane> planes;                       ///< at least one; one plane = a plain half-plane constraint

    };

    struct CbfRows {
        Eigen::MatrixXd A;
        Eigen::VectorXd b;
    };

    /// @brief Barrier of one obstacle at the predicted state x_hat, for visualization / debugging.
    struct ObstacleBarrier {
        std::size_t obstacle_index = 0;   ///< index into the obstacles passed to safety_filter()
        double h_obs = 0.0;               ///< [m] barrier function of the obstacle (max_h or LSE)
        std::size_t active = 0;           ///< plane with the largest h_i
        std::vector<double> weights;      ///< weight of each plane in the CBF row: max_h one-hot, LSE softmax
        std::vector<HalfPlane> boundary;  ///< obstacle planes moved out to the CBF boundary at x_hat (world frame):
                                          ///< plane i by its margin h_i = 0, for LSE additionally by log(n)/k (n planes used)
        std::vector<double> velocity_margin;  ///< [m] velocity part of the margin of each plane:
                                              ///< t_reaction v_bar + v_bar^2 / (2 a_max), 0 at rest or moving away
    };

    /// @brief What the filter computed in one call, filled only if safety_filter() with FilterDebug
    struct FilterDebug {
        Eigen::Vector3d p_hat = Eigen::Vector3d::Zero();  ///< predicted position at which the rows were evaluated
        std::vector<ObstacleBarrier> barriers;            ///< one per CBF row, same order as the rows
    };

    /// @brief CBF safety filter: modifies the reference command as little as possible so that the drone
    ///        stays outside of all obstacles.
    /// @param x            current (estimated) drone state
    /// @param obstacles    convex obstacles (map, tracked), world frame. With bf_params.obstacle_velocity, moving
    ///                     obstacles (motion 1) must already be at the time of x_hat (now + INPUT_DELAY_SEC,
    ///                     obstacleAt()): their velocity only enters the approach speed, it does not move them here
    /// @param u_applied    sent commands with the time they reach the drone, oldest first: the one applied now
    ///                     (t_start <= 0) and the ones not applied yet (input delay), see estimate_state()
    /// @param u_ref        nominal command from the controller (roll, pitch, vertical velocity, ...)
    /// @param[out] u       safe command; only written if the function returns true
    /// @param model        drone dynamics model, used to predict the state over the input delay
    /// @param bf_params    barrier function tuning and command limits
    /// @param model_params drone model parameters (ekf_estimator::ModelParams)
    /// @param[out] slack   largest slack of the QP (one per row): 0 = all constraints satisfied, > 0 = at least one
    ///                     constraint had to be relaxed
    /// @param[out] num_rows number of CBF rows in the QP (one per obstacle at most)
    /// @param[out] debug   optional: barrier of every obstacle at x_hat (e.g. for markers); nullptr = not computed.
    ///                     Filled even if the QP fails.
    /// @return true if the QP was solved and u is valid, false otherwise (caller decides on a fallback)
    bool safety_filter(const StateVec& x, const std::vector<Obstacle>& obstacles, const std::deque<TimedInput>& u_applied,
                       const InputVec& u_ref, InputVec& u, const DroneModel& model, const BarrierFunctionParams& bf_params,
                       double& slack, int& num_rows, FilterDebug* debug = nullptr);

    /// @brief Predict the state at which a newly computed command starts to act (now + horizon, horizon =
    ///        INPUT_DELAY_SEC). Until then the drone applies the commands already sent: each one from its t_start
    ///        until the next one starts (the real command timing, independent of the command rate). The model is
    ///        integrated piecewise with constant input, in RK4 steps of at most 0.02 s.
    /// @param x         current state of the drone (copied, then integrated forward)
    /// @param u_applied sent commands, oldest first, t_start relative to now; the first one should have t_start <= 0
    ///                  (the command applied now). If it starts later, it is also used before (no older command known).
    /// @param horizon   [s] integration time, INPUT_DELAY_SEC
    /// @return the predicted state x_hat (x itself if u_applied is empty or horizon <= 0)
    StateVec estimate_state(StateVec x, const DroneModel& model, const std::deque<TimedInput>& u_applied, double horizon);

    /// @brief Barrier function h_obs of one obstacle at state x, as in the filter: h_i of each plane (distance minus
    ///        r_safety, reaction and braking distance) combined by bf_params.method (max_h or LSE).
    ///        h_obs < 0: the drone is in the unsafe region of the obstacle.
    /// @param x            drone state (e.g. the current estimate)
    /// @param obstacle     convex obstacle, world frame
    /// @param bf_params    barrier function parameters (r_safety, t_reaction, max_tilt, method, k_lse)
    /// @param model_params drone model parameters (g, for the maximum deceleration)
    /// @return h_obs [m]; +inf if the obstacle has no planes
    double barrierValue(const StateVec& x, const Obstacle& obstacle, const BarrierFunctionParams& bf_params,
                        const ModelParams& model_params);

} // namespace cbf_safety_filter
