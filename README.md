# collision_avoidance

ROS 2 Jazzy workspace for LiDAR-based drone collision avoidance.

- `src/clustering`: `flic_clustering_node` (LiDAR clustering and tracking → convex obstacles)
- `src/cbf_safety_filter`: `cbf_node` (CBF safety filter)
- `src/map_obstacles`: offline map obstacles and the shared `HalfPlane` type (plain C++ library)
- `src/collision_avoidance_msgs`: messages (`LidarObstacleArray`, `TrackingStats`, ...)
- `src/qpmad`: QP solver, git submodule

## Build

```bash
git clone --recurse-submodules <repo-url> ros2_ws
cd ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build
```
