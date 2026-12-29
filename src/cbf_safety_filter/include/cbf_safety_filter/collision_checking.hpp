#pragma once

#include <cstddef>
#include <deque>
#include <limits>
#include <vector>

#include "cbf_safety_filter/cbf_filter.hpp"
#include "cbf_safety_filter/ekf/drone_model.hpp"
#include "cbf_safety_filter/ekf/types.hpp"

namespace cbf_safety_filter {

    /// @brief Settings of the collision prediction. No defaults here: the node fills every field from the ROS
    ///        parameters (collision_prediction.* in src/cbf_params.yaml, values in config/collision_checking.yaml).
    struct PredictionParams {
        int n_predict;  ///< [-] prediction steps; horizon = n_predict x dt
        double dt;      ///< [s] step size (barrier_function.DT)
        double r_drone;   ///< [m] collisionCheck: radius of the drone, collision if the distance is below it
        double t_reaction;
    };

    /// @brief Future drone states by constant velocity extrapolation.
    ///        Commands take INPUT_DELAY_SEC to reach the drone, so the prediction first integrates the model over the
    ///        commands already sent with their real timing (estimate_state). From this state x_hat on, the velocity is
    ///        kept constant: p_j = p_hat + v_hat j dt; all other states stay those of x_hat.
    /// @param x         current state estimate of the drone
    /// @param u_applied sent commands with the time they reach the drone, oldest first (as for safety_filter)
    /// @return n_predict + 1 states: [0] = x_hat (now + INPUT_DELAY_SEC), [j] = j x dt later
    std::vector<ekf_estimator::StateVec> predictStates(const ekf_estimator::StateVec& x,
                                                       const std::deque<TimedInput>& u_applied,
                                                       const ekf_estimator::DroneModel& model,
                                                       const PredictionParams& params);

    /// @brief [s] Time as seconds (sec + nanosec 1e-9).
    double toSeconds(const Time& t);

    /// @brief Closest obstacle to a position.
    struct ClosestObstacle {
        std::size_t index = 0;                                      ///< index into the obstacles
        double distance = std::numeric_limits<double>::infinity();  ///< [m] signed distance, < 0 inside
    };

    /// @brief Obstacle with the smallest signed distance to p at time t. The signed distance to a convex obstacle is
    ///        approximated by max_i (n_i·p + offset_i) over its planes: exact inside (< 0, penetration depth) and in
    ///        front of a face; next to an edge or corner it is below the true distance (conservative).
    ///        Moving obstacles (motion 1) are where they are at t: their planes are from last_seen, so p is moved back
    ///        by velocity (t - last_seen) instead of the obstacle forward. Map (-1) and static (0) obstacles as stored.
    ///        Obstacles without planes or with ignore[o] are skipped.
    /// @param obstacles map and LiDAR obstacles (the filter's obstacles), world frame
    /// @param p         [m] position, world frame
    /// @param ignore    one flag per obstacle; empty: none ignored
    /// @param t         [s] absolute time of p, same clock as last_seen
    /// @return distance = +inf if there is no obstacle with planes
    ClosestObstacle closestObstacle(const std::vector<Obstacle>& obstacles, const Eigen::Vector3d& p,
                                    const std::vector<bool>& ignore, double t);

    /// @brief Obstacle at time t: a moving obstacle (motion 1) is moved by velocity (t - last_seen) (plane offsets
    ///        offset - n·velocity (t - last_seen)); map and static obstacles are returned unchanged.
    Obstacle obstacleAt(const Obstacle& obstacle, double t);

    /// @brief One finding of collisionCheck(); found == false: none.
    struct CollisionHit {
        bool found = false;
        std::size_t step = 0;    ///< 0 = current state x, j + 1 = x_pred[j]
        double time = 0.0;       ///< [s] after now (0 for the current state)
        std::size_t index = 0;   ///< index into the obstacles (the worst one at that step)
        double value = std::numeric_limits<double>::infinity();  ///< [m] signed distance of the center (collision) or h (unsafe)
    };

    /// @brief Result of collisionCheck(): the first state (current first, then the prediction) that is
    struct CollisionCheckResult {
        CollisionHit collision;  ///< the drone touches an obstacle (signed distance < r_drone, ignore_unsafe: < 0)
        CollisionHit unsafe;     ///< in the unsafe region (h < 0, as in the filter), obstacles not in ignore_unsafe
    };

    /// @brief Collision and unsafe-region check of the current state and of the predicted states, in time order.
    ///        Per state:
    ///          collision: closestObstacle() < params.r_drone (moving obstacles at the time of the state): the
    ///                     drone (a sphere with this radius) touches the obstacle. Obstacles in ignore_unsafe
    ///                     (floor, ceiling) only when the center is inside them (< 0)
    ///          unsafe:    min over the obstacles of barrierValue() < 0 (h as in the filter: distance minus
    ///                     r_safety, reaction and braking distance, METHOD); value and index are those of the
    ///                     obstacle with the smallest h at that state
    ///        Moving obstacles are moved to the time of the state (obstacleAt) for the predicted states, and also for
    ///        the current state if bf_params.obstacle_velocity (as the filter does then; else the planes as stored). The current state is tested exactly like
    ///        the earlier check of the node, so everything found there is still found (step 0).
    ///        Positions are only tested at the steps: an obstacle thinner than the step v dt can be missed between two.
    /// @param x             current state estimate
    /// @param t_now         [s] absolute time of x, same clock as last_seen
    /// @param x_pred        predicted states (predictStates), [j] at t_hat + j dt
    /// @param t_hat         [s] absolute time of x_pred[0] (t_now + INPUT_DELAY_SEC)
    /// @param obstacles     map and LiDAR obstacles (the filter's obstacles), world frame
    /// @param ignore_unsafe one flag per obstacle skipped in the unsafe test (floor, ceiling); empty: none
    CollisionCheckResult collisionCheck(const ekf_estimator::StateVec& x, double t_now,
                                        const std::vector<ekf_estimator::StateVec>& x_pred, double t_hat,
                                        const std::vector<Obstacle>& obstacles, const std::vector<bool>& ignore_unsafe,
                                        const BarrierFunctionParams& bf_params,
                                        const ekf_estimator::ModelParams& model_params,
                                        const PredictionParams& params);

}  // namespace cbf_safety_filter
