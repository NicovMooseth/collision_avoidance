#include "cbf_safety_filter/collision_checking.hpp"
#include "cbf_safety_filter/cbf_filter.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>


namespace cbf_safety_filter {

std::vector<ekf_estimator::StateVec> predictStates(const ekf_estimator::StateVec& x,
                                                   const std::deque<TimedInput>& u_applied,
                                                   const ekf_estimator::DroneModel& model,
                                                   const PredictionParams& params) {
    if (params.n_predict < 0 || params.dt <= 0.0) {
        throw std::invalid_argument("predictStates: n_predict must be >= 0 and dt > 0");
    }
    std::vector<ekf_estimator::StateVec> x_pred;
    x_pred.reserve(static_cast<std::size_t>(params.n_predict) + 1);
    // state at which a new command starts to act: the commands already sent are applied first, with their real timing
    const ekf_estimator::StateVec x_hat = estimate_state(x, model, u_applied, model.params().INPUT_DELAY_SEC);
    x_pred.push_back(x_hat);
    // constant velocity extrapolation
    for (int j = 1; j <= params.n_predict; ++j) {
        ekf_estimator::StateVec x_j = x_hat;
        x_j.segment<3>(ekf_estimator::PX) += x_hat.segment<3>(ekf_estimator::VX) * (j * params.dt);
        x_pred.push_back(x_j);
    }
    return x_pred;
}

double toSeconds(const Time& t) {
    return static_cast<double>(t.sec) + 1e-9 * static_cast<double>(t.nanosec);
}

ClosestObstacle closestObstacle(const std::vector<Obstacle>& obstacles, const Eigen::Vector3d& p,
                                const std::vector<bool>& ignore, double t) {
    ClosestObstacle closest;
    for (std::size_t o = 0; o < obstacles.size(); ++o) {
        const Obstacle& obs = obstacles[o];
        if ((!ignore.empty() && ignore[o]) || obs.planes.empty()) {
            continue;
        }
        // moving: the planes are where the obstacle was at last_seen, so move p back instead of the obstacle forward
        const Eigen::Vector3d p_rel =
            obs.motion == 1 ? Eigen::Vector3d(p - obs.velocity * (t - toSeconds(obs.last_seen))) : p;
        double d = -std::numeric_limits<double>::infinity();
        for (const auto& plane : obs.planes) {
            d = std::max(d, plane.normal.dot(p_rel) + plane.offset);
        }
        if (d < closest.distance) {
            closest = {o, d};
        }
    }
    return closest;
}

Obstacle obstacleAt(const Obstacle& obstacle, double t) {
    if (obstacle.motion != 1) {
        return obstacle;
    }
    Obstacle moved = obstacle;
    const Eigen::Vector3d shift = obstacle.velocity * (t - toSeconds(obstacle.last_seen));
    moved.center += shift;
    for (auto& plane : moved.planes) {
        plane.offset -= plane.normal.dot(shift);
    }
    return moved;
}

namespace {

/// Obstacle with the smallest h at state x (obstacles moved to time t if move), skipping ignore[o].
CollisionHit lowestBarrier(const ekf_estimator::StateVec& x, const std::vector<Obstacle>& obstacles,
                           const std::vector<bool>& ignore, bool move, double t,
                           const BarrierFunctionParams& bf_params, const ekf_estimator::ModelParams& model_params) {
    CollisionHit worst;
    for (std::size_t o = 0; o < obstacles.size(); ++o) {
        if (!ignore.empty() && ignore[o]) {
            continue;
        }
        const double h = move ? barrierValue(x, obstacleAt(obstacles[o], t), bf_params, model_params)
                              : barrierValue(x, obstacles[o], bf_params, model_params);
        if (h < worst.value) {
            worst.index = o;
            worst.value = h;
        }
    }
    return worst;
}

}  // namespace

CollisionCheckResult collisionCheck(const ekf_estimator::StateVec& x, double t_now,
                                    const std::vector<ekf_estimator::StateVec>& x_pred, double t_hat,
                                    const std::vector<Obstacle>& obstacles, const std::vector<bool>& ignore_unsafe,
                                    const BarrierFunctionParams& bf_params,
                                    const ekf_estimator::ModelParams& model_params,
                                    const PredictionParams& params) {
    CollisionCheckResult result;
    // step 0: current state, step j + 1: x_pred[j]
    for (std::size_t step = 0; step <= x_pred.size(); ++step) {
        if (result.collision.found && result.unsafe.found) {
            break;
        }
        const bool now = step == 0;
        const ekf_estimator::StateVec& state = now ? x : x_pred[step - 1];
        const double t = now ? t_now : t_hat + static_cast<double>(step - 1) * params.dt;
        if (!result.collision.found) {
            // the drone touches an obstacle: closer than its radius. The ignored map obstacles (floor, ceiling: the
            // drone stands on the floor before takeoff) only count when the center is inside them
            const Eigen::Vector3d p = state.segment<3>(ekf_estimator::PX);
            const ClosestObstacle closest = closestObstacle(obstacles, p, ignore_unsafe, t);
            const ClosestObstacle closest_all = closestObstacle(obstacles, p, {}, t);
            if (closest.distance < params.r_drone) {
                result.collision = {true, step, t - t_now, closest.index, closest.distance};
            } else if (closest_all.distance < 0.0) {
                result.collision = {true, step, t - t_now, closest_all.index, closest_all.distance};
            }
        }
        if (!result.unsafe.found) {
            // with the obstacle velocity in h the filter uses moving obstacles at their current place, so the current
            // state also uses them moved to t_now
            const bool move = !now || bf_params.obstacle_velocity;
            CollisionHit worst = lowestBarrier(state, obstacles, ignore_unsafe, move, t, bf_params, model_params);
            if (worst.value < 0.0) {
                worst.found = true;
                worst.step = step;
                worst.time = t - t_now;
                result.unsafe = worst;
            }
        }
    }
    return result;
}

}  // namespace cbf_safety_filter
