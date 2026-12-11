# CBF Safety Filter

## Known Issues
Oszillating behaviour when initializing the drone within an unsafe region to an obstacle

## Description

ROS 2 node (`cbf_node`, executable `cbf_app`) implementing a Control Barrier Function (CBF) safety filter for a quadrotor
(Parrot Anafi). It takes the nominal command of the controller and changes it as little as possible so that the drone
stays outside all obstacles: the offline map and the tracked obstacles of `flic_clustering_node`
(package `clustering`).

The filter itself is plain C++ without ROS (`cbf_safety_filter_core`: `src/cbf_filter.cpp`, drone model in
`src/ekf/drone_model.cpp`); the node (`src/nodes/cbf_node.cpp`) only converts messages and keeps the latest state,
obstacles and sent commands.

Every nominal command runs through these steps:

1. predict the state $\hat x$ at which the new command takes effect (input delay, see [State prediction](#state-prediction))
2. build one linear CBF row per obstacle, in the acceleration $a$ (see [Obstacles](#obstacles)); obstacles farther
   than `OBSTACLE_RANGE` are left out
3. solve a QP for the acceleration closest to the one of the nominal command
4. convert the safe acceleration back to a command and publish it

## Obstacles

The filter works on convex obstacles (`cbf_safety_filter::Obstacle`: planes + velocity, map frame). An obstacle is the
intersection of the obstacle sides of its half-planes; the normals point out of the obstacle (free side
$n^\top p + b \ge 0$). The node collects them from two sources and converts them into this type:

| source | type in the node | ID |
|---|---|---|
| offline map, CSV `map.path` (`nx,ny,nz,offset,obstacle`, set in `map_obstacles/config/map.yaml`), loaded once with `map_obstacles::loadMapObstacles` (drops obstacles that are not closed) | `map_obstacles::MapObstacle` | obstacle column of the CSV |
| `flic_clustering_node`, topic `tracked_obstacles` | `LidarObstacleArray`: tracked clusters (planes, center, velocity, ...) | track ID |

The barrier function and CBF row of a single plane $i$ are below ($h_i$, [Barrier function](#barrier-function)). The
drone is outside an obstacle as soon as it is on the free side of one of its planes, so the barrier function of an
obstacle is a maximum over its planes, and each obstacle gives **one** CBF row. `barrier_function.METHOD` chooses how
the planes are combined:

- **`max_h`** (hard maximum): $h_{obs} = \max_i h_i$; the row of the active plane (largest $h_i$) is used. At the
  edges of an obstacle the active plane, and with it the row, switches abruptly.
- **`LSE`** (smooth maximum, Log-Sum-Exp, used in `config/cbf.yaml`), over the $n$ planes with the largest $h_i$
  ($T$, $n = \min($`LSE_MAX_PLANES`$, m)$ of the $m$ planes, default 3; all if `LSE_MAX_PLANES` $\le 0$):

  $$
  h_{obs} = \frac{1}{k}\log\sum_{i \in T} e^{k h_i} - \frac{\log n}{k},
  \qquad \max_i h_i - \frac{\log n}{k} \;\le\; h_{obs} \;\le\; \max_i h_i
  $$

  with the sharpness $k$ (`K_LSE`). The LSE itself is always at least the maximum (up to $\log(n)/k$ above it, when all
  $n$ planes are equal); the shift by $\log(n)/k$ makes $h_{obs}$ a lower bound of the maximum, so $h_{obs} \ge 0$ still
  means the drone is outside the obstacle. On a face, where one plane dominates, the shift is a pure extra margin: the
  boundary lies $\log(n)/k$ further out (0.11 m for $n = 3$, $k = 10$ 1/m). Using only the top $n$ planes (the ones that
  meet at the nearest edge or corner: 2 at an edge, 3 at a box corner) keeps this shift small and independent of the
  number of planes (bevel planes); with all planes it would be $\log(m)/k$, 0.18 m for a box and up to 0.27 m with 15
  planes. $h_{obs}$ stays continuous when the $n$-th and $(n+1)$-th plane swap (their $h_i$ are equal then); only the
  gradient changes by the small weight of the plane that leaves $T$. The gradient of $h_{obs}$ is the softmax
  $w_i = e^{k h_i} / \sum_{j \in T} e^{k h_j}$ ($w_i = 0$ outside $T$), so the row of the obstacle is the weighted sum of
  the plane rows (below):

  $$
  \Big(\sum_{i \in T} w_i\, \gamma_i n_i^\top\Big) a \;\ge\; \sum_{i \in T} w_i \big(v_{n,i} + \gamma_i n_i^\top d(v)\big) - \alpha\, h_{obs}
  $$

  Around an edge the row turns smoothly from one face to the next. A larger $k$ gives tighter edges, but sharper
  switching.

The plane distance $\max_i (n_i^\top p + b_i)$ in $h$ is too small beyond sharp edges (e.g. 0.5 m at 3 m beyond the tip
of a narrow obstacle). The map obstacles therefore get redundant side planes when they are loaded
(`MAP_BEVEL_MAX_GAP_DEG`, see "Bevel planes" in the `map_obstacles` README); the shape does not change.

Only obstacles with $h_{obs} \le$ `OBSTACLE_RANGE` get a row (`< 0`: all), so far obstacles do not enlarge the QP.
$h_{obs}$ already subtracts $r_{safe}$ and the braking distance at the current approach speed, so the range grows with
the speed. It must be clearly larger than what $h_{obs}$ can lose within one command period.

## Barrier function

A half-plane is given by its unit normal $n$ (facing the **free side**, i.e. towards the LiDAR / origin and away from
the obstacle) and offset $b$; the free side is $n^\top p + b \ge 0$. With position $p$ and velocity $v$ of the predicted
state $\hat x$ (map frame), the barrier function of one half-plane is

$$
h(x) = n^\top p + b - r_{safe} - t_r \cdot \bar v_n - \frac{\bar v_n^2}{2\,a_{max}},
\qquad v_n = -n^\top v, \qquad \bar v_n = \max(v_n, 0)
$$

- $n^\top p + b$: distance of the drone to the plane (positive on the free side)
- $v_n$: speed towards the plane (approach speed)
- $r_{safe}$ (`R_SAFETY`): safety margin
- $t_r \bar v_n$ (`T_REACTION`): distance travelled before braking starts
- $\bar v_n^2 / (2 a_{max})$: braking distance, with $a_{max}$ the horizontal acceleration reachable in every direction
  at the tilt limit $\theta_{max}$ (`MAX_TILT`): $a_{max} = g \tan(\theta_{max}) \cos(\pi / 64)$, the inradius of the
  tilt polygon of the QP (see [Optimization problem](#optimization-problem))

$h \ge 0$ is safe. Moving away from a plane ($v_n \le 0$) does not reduce $h$.

## CBF condition

The drone model gives the velocity derivative $\dot v = a - d(v)$, with the acceleration from tilt and vertical velocity
command $a$ and the linear drag $d(v) = C\,[v_x, v_y, 0]^\top$ (`C`). For an approaching plane ($v_n > 0$):

$$
\dot h = -v_n + \gamma \, n^\top (a - d(v)), \qquad \gamma = t_r + \frac{v_n}{a_{max}}
$$

The CBF condition $\dot h \ge -\alpha h$ (linear class-$\mathcal K$ function, gain `ALPHA`) is linear in $a$:

$$
\gamma \, n^\top a \;\ge\; v_n + \gamma \, n^\top d(v) - \alpha \, h(x)
$$

- approaching ($v_n > 0$): the row above
- moving away ($v_n \le 0$): the same row with $\gamma = t_r$; it only becomes active when $h$ is small or negative
  (already inside the margin), and then pushes the drone back out

These plane rows are combined into one row per obstacle ([Obstacles](#obstacles)). Everything except $a$ (the state,
$h_i$, $\gamma_i$, $d(v)$, the weights $w_i$) is evaluated at the predicted state $\hat x$ before the QP, so the rows are
linear in $a$.

## Optimization problem

The decision variables are the acceleration and one slack per CBF row (= per obstacle),
$z = [a_x, a_y, a_z, s_1, \dots, s_m]^\top$, **not** the command itself: the CBF rows are linear in the acceleration.
$a$ is in the yaw-aligned body frame, the frame in which roll and pitch produce the acceleration: the rows are built in
the map frame and rotated by the yaw of $\hat x$ ($A\,a_W = (A R_z(\psi))\,a_B$, z unchanged). The nominal command is
converted to a reference acceleration $a_{ref}$ (inverse of the conversion below), and the QP (solver: qpmad) is

$$
\begin{aligned}
\min_{a,\,s} \quad & \tfrac12 \lVert a - a_{ref} \rVert^2 + \tfrac12 \lVert s \rVert^2 + \rho \textstyle\sum_i s_i \\
\text{s.t.} \quad & A_i\, a + s_i \ge b_i \qquad \text{(one row per obstacle } i \text{ within OBSTACLE\_RANGE)} \\
& \cos(\varphi_k)\, a_x + \sin(\varphi_k)\, a_y \le a_{max}, \quad \varphi_k = 2\pi k / 64, \; k = 0 \dots 63 \\
& (-v_{z,max} - v_z)\,\tau_z^{-1} \le a_z \le (v_{z,max} - v_z)\,\tau_z^{-1} \\
& s_i \ge 0
\end{aligned}
$$

i.e. $\min_z \tfrac12 z^\top H z + f^\top z$ with $H = I_{3+m}$ and $f = [-a_{ref}^\top, \rho, \dots, \rho]^\top$.

- **Tilt limit:** the total tilt (roll and pitch combined) is limited, $\tan^2\phi + \tan^2\theta \le \tan^2\theta_{max}$,
  i.e. the horizontal acceleration lies in the disc $\lVert a_h \rVert \le g\tan\theta_{max}$. The QP uses the 64-gon
  inscribed in this disc (hard constraints, no slack), so the limit is never exceeded.
- **Slacks:** each slack $s_i$ relaxes only its own row and keeps the QP feasible when that constraint conflicts with
  the input limits; $\rho$ (`RHO`) sets how strongly that is penalised. $s_i > 0$ means constraint $i$ could not be
  met. Per-row slacks matter when one row is infeasible (e.g. a wall already inside the margin needs more horizontal
  acceleration than the tilt limit allows): with a single shared slack it would relax every other row too (e.g. the
  ceiling, which $a_z$ could still satisfy).

The safe acceleration is converted back to a command (and clamped to the limits):

$$
\theta_{pitch} = \arctan\frac{a_x}{g}, \qquad \phi_{roll} = -\arctan\frac{a_y}{g}, \qquad
v_{z,cmd} = v_z + \frac{a_z}{\tau_z^{-1}}
$$

with $\tau_z^{-1}$ = `TAUZ_INV` (first-order vertical velocity response) and $v_z$ from the predicted state.

## State prediction

Commands take `INPUT_DELAY_SEC` to reach the drone, so the command computed now acts on the state at
now + `INPUT_DELAY_SEC`. The node keeps the commands it sent (`pending_`, send time and command, oldest first): the
newest one sent before now − `INPUT_DELAY_SEC` (the drone applies it right now) and all sent after. Before each solve,
`estimate_state()` integrates the current state estimate over `INPUT_DELAY_SEC` with the full drone model: each command
acts from its send time + `INPUT_DELAY_SEC` until the next one starts (`TimedInput`), piecewise constant, in RK4 steps
of at most 0.02 s. This uses the real command timing, so it does not depend on the command rate (the office bag:
about 24 Hz, 1–3 commands within the delay). The barrier functions are evaluated on this predicted state $\hat x$.

Before 2026-12-08, each pending command was applied for `DT` (0.0667 s) and the command applied right now was ignored,
so $\hat x$ was 0.07–0.2 s ahead instead of 0.1 s. Office bag, position error of $\hat x$ at the time the new command
acts: median 1.4 cm → 0.8 cm, 90 % 3.0 cm → 1.7 cm.

### Collision prediction (in progress)

`cbf_safety_filter::predictStates()` (`collision_checking.hpp`, core library) predicts the future states by constant
velocity extrapolation: it starts from $\hat x$ (`estimate_state()`, as above, at now + `INPUT_DELAY_SEC`) and moves the
position with the velocity of $\hat x$, $p_j = \hat p + \hat v\, j\, \mathrm{DT}$, for `N_PREDICT` steps (the other
states stay those of $\hat x$). Office bag, predicted vs. recorded position (`PLOTS/scripts/pred_test.cpp`), compared
with the earlier constant input extrapolation (nominal command held, drone model):

| Horizon after $\hat x$ | Constant velocity: median / 90 % | Constant input: median / 90 % |
|---|---|---|
| 0.5 s | 0.04 / 0.08 m | 0.04 / 0.07 m |
| 1.0 s (`N_PREDICT` 15) | 0.08 / 0.18 m | 0.07 / 0.14 m |
| 2.0 s | 0.18 / 0.53 m | 0.22 / 0.49 m |
| 3.0 s | 0.31 / 1.00 m | 0.48 / 1.11 m |

The collision check on these states is not implemented yet.

## Interfaces

### Subscribed topics

| Parameter | Default topic | Type | Content |
|---|---|---|---|
| `topics.input.tracked_obstacles` | `/clustering/flic/tracked_obstacles` | `collision_avoidance_msgs/LidarObstacleArray` | tracked obstacles of FLIC, replaced on every message |
| `topics.input.state` | `/filter/state_estimate` | `nav_msgs/Odometry` | EKF state estimate |
| `topics.input.nominal_command` | `/control_input/mux` | `geometry_msgs/TwistStamped` | nominal command of the controller; every message triggers one filter step |

All subscriptions use the sensor-data QoS (best effort).

- **Obstacles:** a plane `coef = [n_x, n_y, n_z, b]` is the half-plane with the free side $n^\top p + b \ge 0$, with
  $n$ a unit vector facing the free side (out of the obstacle). The planes must be in the same frame as the state
  estimate (`map`); the message's `frame_id` is not checked.
- **State:** converted to the 13-entry `ekf_estimator::StateVec` (`Eigen::Matrix<double, 13, 1>`, layout in
  `include/cbf_safety_filter/ekf/types.hpp`): position and linear velocity (both in the map frame), roll and pitch
  from the orientation, their rates from the angular velocity, yaw. The lagged commands `uf_roll` / `uf_pitch` are not
  in the message and are set to the current roll / pitch.
- **Nominal command:** converted to `ekf_estimator::InputVec` (`Eigen::Matrix<double, 4, 1>`):

  | Command | Field |
  |---|---|
  | pitch [rad] | `twist.linear.x` |
  | roll [rad] | `twist.linear.y` |
  | vertical velocity [m/s] | `twist.linear.z` |
  | yaw rate [rad/s] | `twist.angular.z` |

  Commands that arrive before the first state estimate are dropped (nothing is published).

### Published topics

| Parameter | Default topic | Type | Content |
|---|---|---|---|
| `topics.output.safe_command` | `/collision_avoidance/safe_command` | `geometry_msgs/TwistStamped` | safe command, same field layout as the nominal command |
| `topics.output.constraint_marker` | `collision_avoidance/constraint_marker` | `visualization_msgs/MarkerArray` | CBF boundary of the obstacles in the QP, only computed while subscribed |

- **Safe command:**
  - the yaw rate is passed through unchanged (the filter only acts on roll, pitch and vertical velocity)
  - `twist.angular.x` carries the largest QP slack $\max_i s_i$ (0 = all constraints met)
  - `twist.angular.y` carries the number of CBF rows (obstacles within `OBSTACLE_RANGE`)
  - `header.stamp` is the time of the filter step, `header.frame_id` is copied from the nominal command
- **Constraint markers** (frame of the state estimate), only for obstacles with $h_{obs}$ < `MARKER_H_MAX`:
  - ns `cbf_boundary`: edges of the boundary $h = 0$ of each obstacle, colored by the weight of the planes they lie on
    (grey = 0 to red = 1; `max_h`: the edges of the active face)
  - with `MARKER_DISTANCE` $\ge 0$ the fixed part of the margin ($r_{safe}$, and $\log(n)/k$ for LSE) is replaced by
    `MARKER_DISTANCE` in the drawing, so each marker sits close to its obstacle at rest and still grows towards the
    faces the drone approaches. This is not the true boundary; `MARKER_DISTANCE` $< 0$ draws the true boundary.

### Terminal output (collision check)

At every filter step the node calls `cbf_safety_filter::collisionCheck()` (`collision_checking.hpp`) on the current
estimated state and on the predicted states (`predictStates()`: constant velocity, `N_PREDICT` steps of `DT` after the
input delay), against all obstacles. Each message is throttled to one per second. For the current state:

- **Collision** (`ERROR`): the drone is inside an obstacle, signed distance $d = \max_i (n_i^\top p + b_i) < 0$:
  `COLLISION: drone inside <map|LiDAR> obstacle <id> (<depth> m deep) at (x, y, z)`
- **Unsafe region** (`WARN`): otherwise, if the smallest barrier function $h_{obs}$ of all obstacles is negative (as in
  the filter: distance minus `R_SAFETY`, reaction and braking distance, combined by `METHOD`, see
  `barrierValue()`): `Unsafe region: h = <h> m for <map|LiDAR> obstacle <id> at (x, y, z), speed <|v|> m/s`.
  With `LSE` this also includes the $\log(n)/k$ shift, so at rest the warning starts up to $\log(n)/k$ (0.11 m with
  $n = 3$) before `R_SAFETY`.

For the predicted states, if not already found for the current state (moving LiDAR obstacles are moved to the time
of the state; for the current state h uses the planes as stored, as the filter does):

- **Predicted collision** (`WARN`): `Predicted COLLISION in <t> s: <map|LiDAR> obstacle <id>, at (x, y, z), speed <|v|> m/s`
- **Predicted unsafe region** (`WARN`): `Predicted unsafe region in <t> s: h = <h> m for <map|LiDAR> obstacle <id>, ...`

(x, y, z) and the speed are those of the current state; t is the time from now. The current state is tested exactly
as before the prediction was added, so every earlier message is still printed. Cost: about 0.85 ms per command
(office bag, about 265 obstacles, `PLOTS/scripts/cc_bench.cpp`).

The id is the obstacle column of the map CSV or the track ID.

Map obstacles listed in `collision_check.IGNORE_MAP_IDS` (in `cbf.yaml`: 0 = floor, 1 and 2 = ceiling) get no
`Unsafe region` messages; `COLLISION` is still reported for every obstacle, and the filter itself still uses them all.

## Parameters

Values in `config/cbf.yaml` and `config/collision_checking.yaml` (both loaded by the launch file), schema with defaults and validation in `src/cbf_params.yaml`
(generate_parameter_library). All parameters are read once at startup.

| Parameter | Default | `cbf.yaml` | Unit | Meaning |
|---|---|---|---|---|
| `barrier_function.R_SAFETY` | 1.0 | 1.0 | m | safety margin $r_{safe}$ to every plane |
| `barrier_function.T_REACTION` | 0.4 | 0.4 | s | reaction time $t_r$ |
| `barrier_function.ALPHA` | 1.0 | 1.0 | 1/s | CBF gain $\alpha$ |
| `barrier_function.MAX_TILT` | 0.4363 | 0.2618 | rad | total tilt limit $\theta_{max}$ (roll and pitch combined), gives $a_{max}$ |
| `barrier_function.MAX_V_Z` | 6.0 | 6.0 | m/s | vertical velocity limit $v_{z,max}$ |
| `barrier_function.DT` | 0.0667 | 0.0667 | s | step of the collision prediction (`collision_prediction.N_PREDICT`); the prediction over the input delay uses the real command times |
| `barrier_function.METHOD` | `max_h` | `LSE` | – | how the planes of an obstacle are combined: `max_h` (active plane) or `LSE` (smooth max) |
| `barrier_function.K_LSE` | 10.0 | 10.0 | 1/m | sharpness $k$ of the LSE; at most $\log(n)/k$ conservative |
| `barrier_function.LSE_MAX_PLANES` | 3 | 3 | – | LSE over the $n$ planes with the largest $h_i$ only ($n$ = min(this, planes)); $\le 0$: all planes |
| `barrier_function.MAP_BEVEL_MAX_GAP_DEG` | 90.0 | 90.0 | deg | redundant side planes for map obstacles at edges sharper than this (`map_obstacles::addBevelPlanes`); $\le 0$: off |
| `barrier_function.OBSTACLE_RANGE` | 3.0 | 5.0 | m | only obstacles with $h_{obs} \le$ this get a CBF row; $< 0$: all |
| `optimization.RHO` | 1000.0 | 1000.0 | – | slack weight $\rho$ |
| `visualization.MARKER_H_MAX` | 1.0 | 10.0 | m | only obstacles with $h_{obs}$ below this get a boundary marker |
| `visualization.MARKER_DISTANCE` | 0.2 | 0.2 | m | marker distance to its obstacle at rest; $< 0$: true boundary |
| `model.g` | 9.81 | 9.81 | m/s² | gravitational acceleration |
| `model.C` | 0.26 | 0.26 | 1/s | horizontal drag coefficient |
| `model.omega_0` | 18.89 | 18.89 | rad/s | tilt servo natural frequency |
| `model.ETA` | 0.921 | 0.921 | – | tilt servo damping (= 2ζ) |
| `model.TAUZ_INV` | 2.0 | 2.0 | 1/s | inverse time constant of the vertical velocity response $\tau_z^{-1}$ |
| `model.TAU_CMD` | 0.08 | 0.08 | s | time constant of the roll / pitch command lag |
| `model.INPUT_DELAY_SEC` | 0.10 | 0.10 | s | delay from sending a command to the drone reacting |
| `collision_check.IGNORE_MAP_IDS` | `[-1]` | `[0, 1, 2]` | – | map obstacles without `Unsafe region` messages (floor, ceiling); `COLLISION` is still printed; -1 = none |
| `collision_prediction.N_PREDICT` | `15` | `15` (`collision_checking.yaml`) | – | prediction steps of the collision check; horizon = `N_PREDICT` × `DT` |
| `map.path` | – | – | – | offline map CSV, set in `map_obstacles/config/map.yaml` (shared with `flic_clustering_node`) |

## Usage

Build (from the workspace root):

```bash
colcon build --packages-up-to cbf_safety_filter
source install/setup.bash
```

Run the filter with the launch file (`cbf_node`; `flic_clustering_node` is started separately), by default on simulated time from a bag played with
`--clock`:

```bash
ros2 launch cbf_safety_filter collision_avoidance.launch.py
# arguments: use_sim_time (default true), cbf_config (default cbf.yaml), collision_config (default
# collision_checking.yaml), map_config (default map.yaml, in share/map_obstacles/config)
```

Run only the filter:

```bash
ros2 run cbf_safety_filter cbf_app --ros-args \
  --params-file $(ros2 pkg prefix map_obstacles)/share/map_obstacles/config/map.yaml \
  --params-file $(ros2 pkg prefix cbf_safety_filter)/share/cbf_safety_filter/config/cbf.yaml \
  --params-file $(ros2 pkg prefix cbf_safety_filter)/share/cbf_safety_filter/config/collision_checking.yaml
```

In RViz, show `constraint_marker` as MarkerArray to see the CBF boundaries of the obstacles in the QP.

## Current limitations

- **Moving obstacles:** the velocity of the tracked obstacles is passed to the filter (`Obstacle::velocity`) but not
  used yet; every obstacle is treated as static (TODO: relative velocity $v - v_{obs}$ in $h$ and $\dot h$).
- **QP failure:** if the QP cannot be solved, the nominal command is published unchanged (warning, throttled to 1 s).
- **No LiDAR obstacles yet:** until the first FLIC messages arrive, only the map obstacles are used. Old LiDAR obstacles
  are kept if FLIC stops publishing (no timeout yet).
