#include "cbf_safety_filter/cbf_filter.hpp"

#include <qpmad/solver.h>

#include <algorithm>
#include <cmath>
#include <exception>
#include <limits>
#include <utility>

using namespace ekf_estimator;

namespace cbf_safety_filter {

namespace {

    // --- structs ---

    /// Number of sides of the polygon that approximates the tilt limit |a_h| <= g tan(max_tilt) in the QP.
    constexpr int N_TILT = 64;

    /// @brief One CBF row of a single half-plane, with its h.
    struct PlaneRow {
        Eigen::RowVector3d A;  ///< row in the world-frame acceleration a_W
        double b;
        double h;              ///< [m] barrier function of the plane, compute_h()
    };


    // --- drone input limits ---

    /// @brief Radius of the tilt disc: the horizontal acceleration at the total tilt limit.
    ///        Holding altitude, the vertical thrust carries the weight (T cos θ = m g) and the horizontal
    ///        part accelerates the drone (T sin θ = m a), so a = g * tan(θ). With the model's
    ///        a_fwd = g tan(pitch), a_lat = -g tan(roll), the total tilt θ is tan²θ = tan²(pitch) + tan²(roll),
    ///        so θ <= max_tilt  <=>  |a_h| = sqrt(a_fwd² + a_lat²) <= g tan(max_tilt).
    /// @param bf_params contains the tilt limit max_tilt [rad]
    /// @param model_params contains g
    /// @return [m/s^2]
    double tilt_disc_radius(const BarrierFunctionParams& bf_params, const ModelParams& model_params) {
        return model_params.g * std::tan(bf_params.max_tilt);
    }

    /// @brief Maximum horizontal acceleration reachable in every direction: the inradius of the N_TILT-gon
    ///        inscribed in the tilt disc, a_max = g tan(max_tilt) cos(π / N_TILT) (2 % below the disc for 16 sides).
    ///        Used as the braking deceleration in h and as the limit of the tilt rows in the QP.
    /// @param bf_params contains the tilt limit max_tilt [rad]
    /// @param model_params contains g
    /// @return a_max [m/s^2]
    double max_acceleration(const BarrierFunctionParams& bf_params, const ModelParams& model_params) {
        return tilt_disc_radius(bf_params, model_params) * std::cos(M_PI / N_TILT);
    }


    // --- Drone model --- 

    /// @brief Linear drag of the drone: c*vx in x, c*vy in y and 0 in z (z is handled by the
    ///        vertical velocity loop).
    /// @param v velocity vector of the current state
    /// @param model_params contains the drag coefficient C
    /// @return drag acceleration [m/s^2] that reduces the velocity in each direction
    Eigen::Vector3d drag_term(const Eigen::Vector3d& v, const ModelParams& model_params) {
        return {model_params.C * v.x(), model_params.C * v.y(), 0.0};
    }

    /// @brief Convert a command into the body-frame acceleration it produces; inverse of to_command().
    ///          a_fwd = g * tan(pitch),  a_lat = -g * tan(roll)   (as in DroneModel::f)
    ///          az = (v_z_cmd - vz_hat) * tauz_inv
    /// @param x_hat predicted state (for the current vertical velocity)
    /// @param u_ref reference command
    /// @param model_params drone model parameters (g, TAUZ_INV)
    /// @return reference acceleration a_ref [m/s^2], body frame
    Eigen::Vector3d to_acceleration(const StateVec& x_hat, const InputVec& u_ref, const ModelParams& model_params) {
        const double g = model_params.g;
        return {g * std::tan(u_ref(ekf_estimator::U_PITCH)), -g * std::tan(u_ref(ekf_estimator::U_ROLL)),
                (u_ref(ekf_estimator::U_VEL_Z) - x_hat(ekf_estimator::VZ)) * model_params.TAUZ_INV};
    }

    /// @brief Convert a (safe) body-frame acceleration into a command; inverse of to_acceleration().
    ///          pitch = atan(a_fwd / g),  roll = -atan(a_lat / g)   (as in DroneModel::f)
    ///          v_z   = vz_hat + az / tauz_inv   (first-order vertical velocity response, TAUZ_INV)
    ///        The QP keeps |a_h| inside the tilt disc already; as a numerical safety net a longer a_h is scaled
    ///        back onto the disc (keeps its direction, unlike clamping roll and pitch on their own).
    ///        All outputs are clamped to the command limits.
    /// @param x_hat predicted state (for the current vertical velocity)
    /// @param a acceleration from the QP, body frame [a_fwd, a_lat, az]
    /// @param bf_params command limits (max_tilt, max_v_z)
    /// @param model_params drone model parameters (g, TAUZ_INV)
    /// @return command with pitch, roll and vertical velocity set, all other entries 0
    InputVec to_command(const StateVec& x_hat, const Eigen::Vector3d& a,
                        const BarrierFunctionParams& bf_params, const ModelParams& model_params) {
        const double g = model_params.g;

        Eigen::Vector2d a_h = a.head<2>();  // [a_fwd, a_lat]
        const double radius = tilt_disc_radius(bf_params, model_params);
        if (a_h.norm() > radius) {
            a_h *= radius / a_h.norm();
        }

        InputVec u = InputVec::Zero();
        u(ekf_estimator::U_PITCH) = std::clamp(std::atan(a_h.x() / g), -bf_params.max_tilt, bf_params.max_tilt);
        u(ekf_estimator::U_ROLL) = std::clamp(-std::atan(a_h.y() / g), -bf_params.max_tilt, bf_params.max_tilt);
        u(ekf_estimator::U_VEL_Z) = std::clamp(x_hat(ekf_estimator::VZ) + a.z() / model_params.TAUZ_INV,
                                            -bf_params.max_v_z, bf_params.max_v_z);
        return u;
    }


}  // namespace

    // --- 1. State prediction over the input delay ---

    // documented in cbf_filter.hpp
    StateVec estimate_state(StateVec x, const DroneModel& model, const std::deque<TimedInput>& u_applied,
                            double horizon) {
        constexpr double kMaxStep = 0.02;  // [s] RK4 step limit (tilt servo omega_0 ~ 19 rad/s)
        double t = 0.0;
        for (std::size_t i = 0; i < u_applied.size() && t < horizon; ++i) {
            // command i acts until command i + 1 starts (the last one until the horizon)
            const double t_end = (i + 1 < u_applied.size()) ? std::min(u_applied[i + 1].t_start, horizon) : horizon;
            const double duration = t_end - t;
            if (duration <= 1e-9) {
                continue;  // replaced before now
            }
            const int steps = static_cast<int>(std::ceil(duration / kMaxStep));
            for (int k = 0; k < steps; ++k) {
                x = model.rk4Step(x, u_applied[i].u, duration / steps);
            }
            t = t_end;
        }
        return x;
    }

namespace {

    // --- 2a. Barrier function and CBF row of one half-plane ---

    /// @brief Barrier function h(x) for one half-plane: h >= 0 means safe, h < 0 means too close.
    ///
    ///        Convention of HalfPlane (map_obstacles/half_plane.hpp): n faces the free side (away from the obstacle),
    ///        free side n·p + offset >= 0.
    ///
    ///        h = n·p + offset - r_safety - t_reaction * v_bar - v_bar^2 / (2 * a_max)
    ///
    ///        n·p + offset           distance of the drone to the plane (> 0 on the free side)
    ///        - r_safety             safety margin
    ///        - t_reaction * v_bar   distance travelled during the reaction time
    ///        - v_bar^2 / (2 a_max)  braking distance at maximum deceleration
    ///
    ///        v_bar = max(0, -n·(v - v_obs)) is the speed towards the plane, relative to the obstacle; moving away
    ///        does not reduce h. For a moving obstacle the plane must be at the time of x (d(t) = d(t_seen) -
    ///        n·v_obs (t - t_seen)), then the distance n·p + d(t) changes with n·(v - v_obs).
    /// @param x current state of the drone
    /// @param constraint half-plane representing an obstacle
    /// @param v_obs [m/s] velocity of the obstacle, world frame (0 for static and map obstacles)
    /// @param bf_params barrier function parameters (r_safety, t_reaction)
    /// @param a_max [m/s^2] maximum deceleration, from max_acceleration()
    /// @return h(x) in [m]
    double compute_h(const StateVec& x, const HalfPlane& constraint, const Eigen::Vector3d& v_obs,
                     const BarrierFunctionParams& bf_params, double a_max) {
        const Eigen::Vector3d& n = constraint.normal;                            // faces the free side
        const double v_bar = std::max(0.0, -n.dot(x.segment<3>(VX) - v_obs));   // approach speed, 0 when moving away

        return n.dot(x.segment<3>(PX)) + constraint.offset - bf_params.r_safety - bf_params.t_reaction * v_bar -
           v_bar * v_bar / (2 * a_max);
    }

    /// @brief Linear row of the CBF condition h_dot >= -alpha * h for one half-plane, in the acceleration a.
    ///
    ///        n faces the free side. With v_n = -n·(v - v_obs) (approach speed relative to the obstacle, v_obs
    ///        constant) and the total acceleration a - drag (drag of the drone's own velocity v):
    ///          h_dot = -v_n + gain * n·(a - drag),   gain = t_reaction + v_n / a_max
    ///        so  h_dot >= -alpha * h  becomes
    ///          gain * n^T a  >=  v_n + gain * n·drag - alpha * h
    ///          \_ A_i __/       \__________ b_i ______________/
    ///
    ///        Moving away (v_n <= 0): v_bar = 0 in h, so the gain is t_reaction (pushes the drone back out if it is
    ///        inside the margin). Rows are not skipped when moving away and h >= 0 (skipping is disabled).
    /// @param x predicted state of the drone (x_hat)
    /// @param plane half-plane, world frame (moving obstacle: at the time of x)
    /// @param v_obs [m/s] velocity of the obstacle, world frame (0 for static and map obstacles)
    /// @param model_params drone model parameters (drag coefficient)
    /// @param bf_params barrier function parameters (alpha, t_reaction, r_safety)
    /// @param a_max [m/s^2] maximum deceleration, from max_acceleration()
    PlaneRow planeRow(const StateVec& x, const HalfPlane& plane, const Eigen::Vector3d& v_obs,
                      const ModelParams& model_params, const BarrierFunctionParams& bf_params, double a_max) {
        const Eigen::Vector3d& n = plane.normal;               // faces the free side
        const Eigen::Vector3d v = x.segment<3>(VX);
        const double v_n = -n.dot(v - v_obs);                  // approach speed towards the plane, relative
        const double h = compute_h(x, plane, v_obs, bf_params, a_max);
        // approaching: gain from the derivative of the reaction and braking distance terms
        const double gain = v_n <= 0.0 ? bf_params.t_reaction : bf_params.t_reaction + v_n / a_max;
        return {gain * n.transpose(), v_n + gain * n.dot(drag_term(v, model_params)) - bf_params.alpha * h, h};
    }


    /// @brief Velocity of an obstacle as used in h: its velocity for moving obstacles (motion 1) if
    ///        bf_params.obstacle_velocity, else 0 (map and static obstacles, or the option off).
    Eigen::Vector3d obstacleVelocity(const Obstacle& obstacle, const BarrierFunctionParams& bf_params) {
        return bf_params.obstacle_velocity && obstacle.motion == 1 ? obstacle.velocity : Eigen::Vector3d::Zero();
    }


    // --- 2b. Combining the planes of an obstacle: max_h or LSE ---

    /// @brief Row of an obstacle with h_obs = max_i h_i: the row of the active plane (largest h_i).
    ///        Switches between planes at the edges of the obstacle.
    /// @param plane_rows rows of all planes of the obstacle, from planeRow(); not empty
    /// @return row of the plane with the largest h (its h is h_obs)
    PlaneRow maxHRow(const std::vector<PlaneRow>& plane_rows) {
        return *std::max_element(plane_rows.begin(), plane_rows.end(),
                                 [](const PlaneRow& a, const PlaneRow& b) { return a.h < b.h; });
    }

    /// @brief Number of planes the LSE uses for an obstacle with m planes: min(lse_max_planes, m), all if <= 0.
    std::size_t lsePlaneCount(std::size_t m, const BarrierFunctionParams& bf_params) {
        return bf_params.lse_max_planes > 0 ? std::min(m, static_cast<std::size_t>(bf_params.lse_max_planes)) : m;
    }

    /// @brief Row of an obstacle with the smooth max (Log-Sum-Exp) of its n planes with the largest h_i
    ///        (n = lsePlaneCount(), the planes that meet at the nearest edge / corner):
    ///          h_obs = 1/k log(sum_{i in top n} exp(k h_i)) - log(n)/k,   max_i h_i - log(n)/k <= h_obs <= max_i h_i
    ///        h_obs >= 0 still implies the drone is outside the obstacle (conservative by at most log(n)/k). Using only
    ///        the top n planes keeps this shift small and independent of the number of planes (bevel planes); h_obs
    ///        stays continuous (when the n-th and (n+1)-th plane swap, their h_i are equal), only the gradient changes
    ///        by the (small) weight of the plane that leaves the set.
    ///        The gradient of h_obs is the softmax w_i = exp(k h_i) / sum_j exp(k h_j) over the top n (0 for the
    ///        others), so with h_i_dot = A_i a - d_i and d_i = b_i + alpha h_i (planeRow), h_obs_dot >= -alpha h_obs
    ///        becomes
    ///          (sum_i w_i A_i) a  >=  sum_i w_i d_i - alpha h_obs
    ///        The exponentials are shifted by max_i h_i (no overflow). One plane gives the plane row itself.
    /// @param plane_rows rows of all planes of the obstacle, from planeRow(); not empty
    /// @param bf_params barrier function parameters (alpha, k_lse, lse_max_planes)
    /// @param[out] weights optional: the softmax weight w_i of each plane (0 outside the top n, for FilterDebug),
    ///                     nullptr = not needed
    /// @return combined row A, b and h = h_obs
    PlaneRow lseRow(const std::vector<PlaneRow>& plane_rows, const BarrierFunctionParams& bf_params,
                    std::vector<double>* weights = nullptr) {
        const double k = bf_params.k_lse;
        const std::size_t m = plane_rows.size();
        const std::size_t n = lsePlaneCount(m, bf_params);

        // indices of the n planes with the largest h, largest first
        std::vector<std::size_t> top(m);
        for (std::size_t i = 0; i < m; ++i) {
            top[i] = i;
        }
        std::partial_sort(top.begin(), top.begin() + static_cast<std::ptrdiff_t>(n), top.end(),
                          [&](std::size_t a, std::size_t b) { return plane_rows[a].h > plane_rows[b].h; });
        top.resize(n);
        const double h_max = plane_rows[top.front()].h;

        double sum_exp = 0.0;  // sum over the top n of exp(k (h_i - h_max)), >= 1
        for (const std::size_t i : top) {
            sum_exp += std::exp(k * (plane_rows[i].h - h_max));
        }
        const double h_obs = h_max + (std::log(sum_exp) - std::log(static_cast<double>(n))) / k;

        Eigen::RowVector3d A_obs = Eigen::RowVector3d::Zero();
        double d_obs = 0.0;  // sum_i w_i d_i
        if (weights) {
            weights->assign(m, 0.0);
        }
        for (const std::size_t i : top) {
            const PlaneRow& r = plane_rows[i];
            const double w = std::exp(k * (r.h - h_max)) / sum_exp;
            A_obs += w * r.A;
            d_obs += w * (r.b + bf_params.alpha * r.h);
            if (weights) {
                (*weights)[i] = w;
            }
        }
        return {A_obs, d_obs - bf_params.alpha * h_obs, h_obs};
    }


    // --- 2c. Debug output (FilterDebug) ---

    /// @brief Barrier of one obstacle for FilterDebug: active plane, weights and the planes moved out to h = 0.
    ///
    ///        h_i = n·p + offset - margin_i (compute_h), so at x_hat the boundary h_i = 0 of plane i is the same plane
    ///        moved out by margin_i = n·p_hat + offset - h_i, i.e. with offset' = offset - margin_i = h_i - n·p_hat.
    ///        LSE: h_obs is about h_max - log(n)/k on the faces, so its boundary lies a further log(n)/k out
    ///        (exact away from the edges, the true boundary is rounded at the edges).
    ///        velocity_margin_i = margin_i - r_safety is the part of the margin that comes from the velocity.
    /// @param obstacle the obstacle whose plane_rows were computed
    /// @param obstacle_index index of the obstacle in the obstacles of safety_filter()
    /// @param plane_rows rows of its planes, from planeRow(); not empty, same order as obstacle.planes
    /// @param row combined row of the obstacle (maxHRow() or lseRow()), for h_obs
    /// @param weights weight of each plane in row (LSE softmax); empty = one-hot on the active plane (max_h)
    /// @param p_hat predicted position of the drone
    /// @param bf_params barrier function parameters (method, k_lse, r_safety)
    ObstacleBarrier obstacleBarrier(const Obstacle& obstacle, std::size_t obstacle_index,
                                    const std::vector<PlaneRow>& plane_rows, const PlaneRow& row,
                                    std::vector<double> weights, const Eigen::Vector3d& p_hat,
                                    const BarrierFunctionParams& bf_params) {
        ObstacleBarrier barrier;
        barrier.obstacle_index = obstacle_index;
        barrier.h_obs = row.h;
        barrier.weights = std::move(weights);

        const double lse_shift =
            bf_params.method == BarrierMethod::LSE
                ? std::log(static_cast<double>(lsePlaneCount(plane_rows.size(), bf_params))) / bf_params.k_lse
                : 0.0;
        barrier.boundary.reserve(plane_rows.size());
        barrier.velocity_margin.reserve(plane_rows.size());
        for (std::size_t i = 0; i < plane_rows.size(); ++i) {
            if (plane_rows[i].h > plane_rows[barrier.active].h) {
                barrier.active = i;
            }
            const HalfPlane& plane = obstacle.planes[i];
            const double margin = plane.normal.dot(p_hat) + plane.offset - plane_rows[i].h;
            HalfPlane moved = plane;
            moved.offset = plane.offset - margin - lse_shift;
            barrier.boundary.push_back(moved);
            barrier.velocity_margin.push_back(margin - bf_params.r_safety);
        }
        if (barrier.weights.empty()) {
            barrier.weights.assign(plane_rows.size(), 0.0);
            barrier.weights[barrier.active] = 1.0;
        }
        return barrier;
    }


    // --- 2d. CBF rows of all obstacles ---

    /// @brief One linear row per obstacle of the CBF condition h_obs_dot >= -alpha * h_obs, in the acceleration a.
    ///
    ///        The drone is outside a convex obstacle iff it is on the free side of at least one of its planes, so
    ///        the barrier function of the obstacle is a max over its planes (one constraint per obstacle, not per
    ///        plane): maxHRow() (hard max) or lseRow() (smooth max), chosen by bf_params.method.
    ///
    ///        Only obstacles with h_obs <= bf_params.obstacle_range get a row (if obstacle_range >= 0). h_obs already
    ///        subtracts r_safety and the velocity-dependent braking distance, so the range grows with the approach
    ///        speed. h_obs decreases continuously, so an obstacle enters the QP well before h_obs = 0 as long as the
    ///        range is larger than what h_obs can lose in one command period.
    ///
    ///        Moving obstacles (bf_params.obstacle_velocity): relative velocity v - v_obs in h and h_dot
    ///        (obstacleVelocity()); their planes must already be at the time of x (obstacleAt()).
    /// @param x predicted state of the drone (x_hat)
    /// @param obstacles convex obstacles, world frame
    /// @param model_params drone model parameters (drag coefficient)
    /// @param bf_params barrier function parameters (alpha, t_reaction, r_safety, method, k_lse)
    /// @param a_max [m/s^2] maximum deceleration, from max_acceleration()
    /// @param[out] debug optional: one ObstacleBarrier per row is appended (obstacleBarrier()), nullptr = skipped
    /// @return rows A (k x 3) and b (k), with k <= obstacles.size() (obstacles without planes or with
    ///         h_obs > obstacle_range are skipped)
    CbfRows buildCbfRows(const StateVec& x, const std::vector<Obstacle>& obstacles,
                         const ModelParams& model_params, const BarrierFunctionParams& bf_params, double a_max,
                         FilterDebug* debug = nullptr) {

        // allocate for the worst case (one row per obstacle), shrink to the used rows at the end
        CbfRows rows;
        rows.A.resize(static_cast<Eigen::Index>(obstacles.size()), 3);
        rows.b.resize(static_cast<Eigen::Index>(obstacles.size()));
        Eigen::Index count = 0;  // number of rows filled so far
        std::vector<PlaneRow> plane_rows;  // rows of the planes of one obstacle, reused for every obstacle
        std::vector<double> weights;       // weight of each plane in the row, only filled for debug
        for (std::size_t o = 0; o < obstacles.size(); ++o) {
            const Obstacle& obstacle = obstacles[o];
            if (obstacle.planes.empty()) {
                continue;
            }
            plane_rows.clear();
            const Eigen::Vector3d v_obs = obstacleVelocity(obstacle, bf_params);
            for (const HalfPlane& plane : obstacle.planes) {
                plane_rows.push_back(planeRow(x, plane, v_obs, model_params, bf_params, a_max));
            }
            
            // compute CbfRow based on desired method
            PlaneRow row;
            if (bf_params.method == BarrierMethod::LSE) {
                row = lseRow(plane_rows, bf_params, debug ? &weights : nullptr);
            } else {
                row = maxHRow(plane_rows);
            }

            // far obstacles: their row cannot become active before the next commands, leave them out of the QP
            if (bf_params.obstacle_range >= 0.0 && row.h > bf_params.obstacle_range) {
                continue;
            }

            if (debug) {
                if (bf_params.method != BarrierMethod::LSE) {
                    weights.clear();  // max_h: obstacleBarrier() sets the one-hot weights of the active plane
                }
                debug->barriers.push_back(
                    obstacleBarrier(obstacle, o, plane_rows, row, weights, x.segment<3>(PX), bf_params));
            }

            rows.A.row(count) = row.A;
            rows.b(count) = row.b;
            ++count;
        }
        // drop the unused rows of the skipped obstacles
        rows.A.conservativeResize(count, 3);
        rows.b.conservativeResize(count);
        return rows;
    }

    /// @brief Rotate the CBF rows from the world-frame acceleration a_W to the body-frame acceleration a_B.
    ///        The tilt acceleration is generated in the yaw-aligned body frame (DroneModel::f):
    ///          a_W = R_z(yaw) a_B   ->   A a_W = (A R_z(yaw)) a_B
    ///        z is the same in both frames, so only the x/y columns change.
    /// @param rows CBF rows in a_W from buildCbfRows(), rotated in place
    /// @param yaw [rad] heading of the predicted state
    void rotateRowsToBody(CbfRows& rows, double yaw) {
        const double cy = std::cos(yaw);
        const double sy = std::sin(yaw);
        Eigen::Matrix2d R_z;  // horizontal part of R_z(yaw): body -> world
        R_z << cy, -sy,
               sy,  cy;
        rows.A.leftCols<2>() = (rows.A.leftCols<2>() * R_z).eval();
    }


    // --- 3. Safety QP ---

    /// @brief Solve the safety QP for the acceleration closest to the reference.
    ///
    ///        variables z = [a (3), s (m)],  a = [a_fwd, a_lat, az] in the body frame, one slack s_i per CBF row
    ///        min   1/2 |a - a_ref|^2 + 1/2 |s|^2 + rho * sum_i s_i
    ///        s.t.  A_i a + s_i >= b_i                            (CBF rows, each relaxed by its own slack)
    ///              cos(φ_k) a_fwd + sin(φ_k) a_lat <= a_max      (tilt: N_TILT-gon, φ_k = 2πk / N_TILT, no slack)
    ///              az_min <= az <= az_max                         (vertical velocity limit)
    ///              s >= 0
    ///
    ///        The tilt rows limit the total tilt (roll and pitch combined), not each angle on its own: the polygon
    ///        is inscribed in the disc |a_h| <= g tan(max_tilt), so the tilt limit is never exceeded.
    ///        The slacks keep the QP feasible when CBF rows conflict with the input limits; rho weights how strongly
    ///        a violation is penalised. One slack per row: a row that cannot be met (e.g. a wall inside the margin,
    ///        needing more horizontal acceleration than the tilt allows) only relaxes itself, the other rows (e.g.
    ///        the ceiling, met with az) stay enforced. With a single shared slack, that row would relax all of them.
    /// @param a_ref reference acceleration (from the nominal command), body frame
    /// @param az_min lower bound on az
    /// @param az_max upper bound on az
    /// @param a_max inradius of the tilt polygon, from max_acceleration()
    /// @param rows CBF rows in the body-frame acceleration, from buildCbfRows() and rotateRowsToBody()
    /// @param rho weight of the slacks in the cost (bf_params.rho)
    /// @param[out] a safe acceleration, body frame
    /// @param[out] slack largest slack max_i s_i of the solution (0 = no constraint relaxed, also when m = 0)
    /// @return true if qpmad found a solution
    bool solve_qp(const Eigen::Vector3d& a_ref, double az_min, double az_max, double a_max, const CbfRows& rows, double rho,
            Eigen::Vector3d& a, double& slack) {

        const double inf = std::numeric_limits<double>::infinity();
        const Eigen::Index m = rows.b.size();  // number of CBF rows = number of slacks
        const Eigen::Index n = 3 + m;          // number of variables

        // the variables z = [a, s], cost written as 1/2 z'Hz + h'z.
        // H = I gives 1/2|a|^2 + 1/2|s|^2; h = [-a_ref, rho, ..., rho] adds -a_ref·a (closest to a_ref) and
        // rho * sum_i s_i
        Eigen::MatrixXd H = Eigen::MatrixXd::Identity(n, n);
        Eigen::VectorXd h(n);
        h.head<3>() = -a_ref;
        h.tail(m).setConstant(rho);

        // bounds on z: a_fwd, a_lat free (limited by the tilt rows), az by the vertical velocity limit, s >= 0
        Eigen::VectorXd lower(n), upper(n);
        lower.head<3>() << -inf, -inf, az_min;
        upper.head<3>() << inf, inf, az_max;
        lower.tail(m).setZero();
        upper.tail(m).setConstant(inf);

        // general constraints  A_lb <= A z <= A_ub
        Eigen::MatrixXd A = Eigen::MatrixXd::Zero(m + N_TILT, n);
        Eigen::VectorXd A_lb(m + N_TILT), A_ub(m + N_TILT);
        // CBF rows [A_rows, I_m] z >= b: the identity block adds slack s_i to row i only. The upper bound is
        // needed: with a lower bound alone, qpmad treats the rows as equalities
        A.topLeftCorner(m, 3) = rows.A;
        A.topRightCorner(m, m).setIdentity();
        A_lb.head(m) = rows.b;
        A_ub.head(m).setConstant(inf);
        // tilt rows: cos(φ_k) a_fwd + sin(φ_k) a_lat <= a_max, without slack (hard limit)
        for (int k = 0; k < N_TILT; ++k) {
            const double phi = 2.0 * M_PI * k / N_TILT;
            A(m + k, 0) = std::cos(phi);
            A(m + k, 1) = std::sin(phi);
            A_lb(m + k) = -inf;
            A_ub(m + k) = a_max;
        }

        Eigen::VectorXd z(n);
        qpmad::Solver solver;
        try {
            if (solver.solve(z, H, h, lower, upper, A, A_lb, A_ub) != qpmad::Solver::OK) {
                return false;
            }
        } catch (const std::exception&) {  // for example invalid input: the slack keeps the rows feasible
            return false;
        }
        // split the solution back into acceleration and slacks
        a = z.head<3>();
        slack = m > 0 ? z.tail(m).maxCoeff() : 0.0;
        return true;
    }

}  // namespace

// Public entry point, documented in cbf_filter.hpp.
bool safety_filter(const StateVec& x, const std::vector<Obstacle>& obstacles, const std::deque<TimedInput>& u_applied,
                    const InputVec& u_ref, InputVec& u, const DroneModel& model, const BarrierFunctionParams& bf_params,
                    double& slack, int& num_rows, FilterDebug* debug) {

    // 1. state at which the new command acts 
    const StateVec& x_hat = estimate_state(x, model, u_applied, model.params().INPUT_DELAY_SEC);
    const double a_max = max_acceleration(bf_params, model.params());  // reachable in every direction, from max_tilt
    if (debug) {
        debug->p_hat = x_hat.segment<3>(PX);
        debug->barriers.clear();
    }

    // 2. one CBF row per obstacle
    CbfRows rows = buildCbfRows(x_hat, obstacles, model.params(), bf_params, a_max, debug);  // in a_W
    rotateRowsToBody(rows, x_hat(YAW));  // the QP solves for a_B, the frame of the tilt commands

    num_rows = static_cast<int>(rows.b.size());

    // input limits (body frame): the total tilt (polygon with inradius a_max, in solve_qp), and the v_z limit
    // as an acceleration (az = (v_z_cmd - vz) * TAUZ_INV, with v_z_cmd in [-max_v_z, max_v_z])
    const double tau_inv = model.params().TAUZ_INV;
    const double az_min = (-bf_params.max_v_z - x_hat(VZ)) * tau_inv;
    const double az_max = (bf_params.max_v_z - x_hat(VZ)) * tau_inv;

    // 3. closest safe acceleration to the reference
    // TODO: if (solve_qp == false)
    Eigen::Vector3d a;
    if (!solve_qp(to_acceleration(x_hat, u_ref, model.params()), az_min, az_max, a_max, rows, bf_params.rho, a,
                    slack)) {
        return false;
    }
    // 4. back to a command
    u = to_command(x_hat, a, bf_params, model.params());
    return true;
}

double barrierValue(const StateVec& x, const Obstacle& obstacle, const BarrierFunctionParams& bf_params,
                    const ModelParams& model_params) {
    if (obstacle.planes.empty()) {
        return std::numeric_limits<double>::infinity();
    }
    const double a_max = max_acceleration(bf_params, model_params);
    std::vector<PlaneRow> plane_rows;
    plane_rows.reserve(obstacle.planes.size());
    const Eigen::Vector3d v_obs = obstacleVelocity(obstacle, bf_params);
    for (const HalfPlane& plane : obstacle.planes) {
        plane_rows.push_back(planeRow(x, plane, v_obs, model_params, bf_params, a_max));
    }
    return bf_params.method == BarrierMethod::LSE ? lseRow(plane_rows, bf_params).h : maxHRow(plane_rows).h;
}

} // namespace cbf_safety_filter
