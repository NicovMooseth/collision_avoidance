# Clustering LiDAR scans

## Description

The ROS 2 node `flic_clustering_node` detects and tracks obstacles in the incoming LiDAR scans. Each scan is first
compared with the offline map (CSV in `map_obstacles/maps`): LiDAR points inside obstacles known from the map are
removed. The remaining points are clustered with a range image approach based on FLIC (Fast LiDAR Image Clustering).
For each cluster a box is fitted, and the velocity is estimated from the box faces of several consecutive measurements.

Two categories of obstacles are returned:

- **static obstacles:** tracked clusters slower than `history.max_static_speed` (0.75 m/s, see [Tracking](#tracking))
- **moving obstacles:** tracked clusters with a speed above it

Clusters whose bounding box is large but only sparsely filled (desks, chairs, shelves that touch each other) would block
far too much space for the drone as one box. They are split into a few parts first, and each part is tracked like any
other cluster (see [Split of large clusters](#split-of-large-clusters)).

Both are published together as *tracked obstacles* (`collision_avoidance_msgs/LidarObstacleArray`), which
`cbf_safety_filter` uses.

The package contains a plain C++ library without ROS (`clustering_core`: map mask, FLIC, box fit, cluster split,
tracking) and the node (`flic_clustering_app`, ROS plumbing only).

## Obstacles

The obstacles are published as `collision_avoidance_msgs/LidarObstacleArray` (header + `LidarObstacle[]`). Each
obstacle contains:

| Field | Content |
|---|---|
| `id` | track ID, stays the same while the obstacle is tracked |
| `motion` | `STATIC` (0) or `LINEAR` (1) |
| `last_seen` | stamp of the last scan it was matched in |
| `lifetime` | `last_seen` − first measurement [s] |
| `num_matches` | scans it was matched in |
| `center` | center of the last measured cluster (map frame) |
| `velocity` | velocity estimate, zero if `STATIC` [m/s] |
| `planes` | 6 planes of the box around the cluster |

A plane `coef = [n_x, n_y, n_z, b]` is a half-plane with unit normal $n$ pointing **out of the obstacle**, with free side
$n^\top p + b \ge 0$ (same convention as the map CSV and `map_obstacles::HalfPlane`). The obstacle is the
intersection of the other sides. All positions are in the world frame of the state estimate (`map`).

Only confirmed tracks are published (see [Tracking](#tracking)). Tracks not matched in the current scan stay in the
message until their timeout. Compare `last_seen` with `header.stamp` to see which tracks those are.

## Pipeline

Every scan goes through the same steps (`FlicClusteringNode::cloudCallback`; with `debug.publish_timing` the time of
each step is published):

1. **pose lookup:** drone pose at the scan stamp from the buffered state estimates (nearest one, at most
   `state.max_time_offset` away, otherwise the scan is skipped)
2. **points and rings:** finite points with a range in [`range.min`, `range.max`] and their ring (field `ring`,
   required)
3. **transform:** sensor → world, $x_W = T_{WB}\,T_{BS}\,x_S$ with the extrinsic $T_{BS}$ (`extrinsics.fast_lio_to_body`)
4. **map mask:** points inside a map obstacle, or at most `map_removal.margin` outside one, are marked as known. They
   are only masked, not removed, because the range image refers to the points by index
5. **range image:** the unknown points in an image with row = ring and column = azimuth bin
6. **FLIC:** connected components of the range image (see [FLIC](#flic))
7. **split:** large, sparsely filled clusters → parts (see [Split of large clusters](#split-of-large-clusters))
8. **tracking:** the clusters and parts are matched to the tracks (see [Tracking](#tracking))
9. **publish**

Only the current scan is used; there is no accumulation over several scans.

## FLIC

A scan of the Hesai JT128 (128 rings, 0.8° azimuth steps, 10 Hz) is stored as a range image of
`flic.image_rows` × `flic.image_cols` pixels. If several points fall into one pixel, the closest one represents the
pixel.

Each pixel is compared with its neighbours within `flic.search_rows` rows and `flic.search_cols` columns. Neighbouring
pixels that pass the criterion are joined (union-find). Because the whole window is searched, empty pixels in between
(no echo, removed by the map) are bridged. With `flic.wrap_around` the first and last column are neighbours (360°).

Two criteria are available (`flic.criterion`):

- `euclidean`: connected if the 3D distance of the points is below `flic.distance_threshold`
- `angle` (Bogoslavskyi & Stachniss 2016): with $\alpha$ the angle between the two beams and $d_1 \ge d_2$ their ranges,

  $$
  \beta = \operatorname{atan2}\big(d_2 \sin\alpha,\; d_1 - d_2 \cos\alpha\big)
  $$

  is the angle between the farther beam and the line to the nearer point. The pixels are connected if
  $\beta >$ `flic.angle_threshold_deg`. A small $\beta$ means a depth jump (different objects). The test does not
  depend on the range, so far, sparse objects do not fall apart.

The other points of a pixel are attached to the pixel's point if they pass the same criterion. Components with fewer
than `flic.min_cluster_size` points are noise.

## Split of large clusters

For every cluster an upright box is fitted (`fitAlignedBox`): its $z$ axis is the map $z$ axis, its horizontal
orientation comes from a PCA of the $x, y$ coordinates (first axis = direction of the largest spread), and its extent
is the min / max of the points along the three axes, with at least 0.1 m per side. The cluster is **split** (`needsSplit`)
if

- its longest box side is at least `split.min_extent`, and
- its fill factor (occupied voxels of size `split.fill_voxel` × voxel volume / box volume) is below
  `split.max_fill_factor`.

The boxes come from one of two methods (`split.method`):

**Split** (`"split"`, default, `splitBoxes`): recursive minimum-volume split of the cluster's box, in its upright frame. Along each axis the
points are sorted into slices of `split.slice`; running min / max from both ends give the tight box on each side of
every slice boundary, so the volume of the two parts is known for every cut in one pass. The cut with the smallest
volume is taken if it is below `split.ratio` × the box volume and both parts have at least `split.min_box_points`
points. This repeats on the largest box until no cut passes or there are `split.max_boxes` boxes. Every side is at
least `split.min_thickness`. Gives a few boxes, e.g. one for the desks and one for a pole standing on them.

**Patches** (`"patches"`, `patchBoxes`): the cluster's pixels in the range image are grouped into patches of
`split.patch_rows` × `split.patch_cols` pixels, and each patch becomes one upright box ($z$ = map $z$, horizontal
orientation from a PCA of the patch's own points) around its points, plus half a pixel footprint, every side at least
`split.min_thickness`. Gives a tight fit, but many small, overlapping boxes (about 60 per scan for the desks in the
office bag instead of 3–4), and each one becomes a track.

**Reuse** (`reuseBoxes`, `split.reuse`): to keep the parts stable over the scans, the boxes of the previous scan are
kept if they still fit. Every point of the cluster is assigned to its nearest old box. If at least `split.reuse_ratio`
of the points are within `split.reuse_margin` of their box, the old boxes that got points are kept: same frame, refit
tightly around their points. If too few points match, or the boxes would grow by more than `split.reuse_max_growth` ×
their volume, the cluster is split again from scratch. Old boxes that no cluster claims are dropped.

**Parts** (`partitionByBoxes`): each point goes to the box that contains it, or else the nearest box. The points of
each box are a cluster of their own and are tracked like every other cluster (track ID, velocity, own box from
`fitAlignedBox`). The split boxes themselves are only published for RViz (`split_markers`).

## Tracking

The node keeps its own tracks (`clustering::LidarObstacle`), each with the last `history.num_measurements`
measurements (stamp, cluster center). Per scan:

1. **delete:**
   - confirmed tracks not seen for `history.track_timeout`
   - unconfirmed tracks after more than `history.tentative_missed_scans` missed scans
2. **associate:** the center of each track is predicted to the scan stamp, $\hat c = c_{last} + v\,(t - t_{last})$.
   - All track–cluster pairs closer than `history.max_association_distance` are candidates.
   - The closest pairs are matched first (greedy); each track and each cluster is matched at most once.
   - Clusters without a match start a new track.
3. **update** of each matched track:
   - history and time
   - box of the cluster (planes): the track keeps its horizontal box axis over the scans and only refits the
     extents. It takes the PCA axis of the new cluster only if the footprint with the kept axis is larger than
     (1 + `history.reorient_ratio`) × the PCA footprint, so the box does not rotate with the PCA of every scan.
   - velocity, from the measured box faces
   - **grow immediately, shrink slowly** (`history.shrink_speed` $> 0$): a face that moved outwards is taken as
     measured, a face that moved inwards may move at most `shrink_speed` $\cdot\,\Delta t$ relative to the obstacle
     (previous box moved by $v\,\Delta t$). The published box always contains the measured one, and points hidden for a
     few scans do not make it jump. It does not apply to a new box axis: then the measured box is taken. Choose
     `shrink_speed` $\ge$ `max_static_speed`: an obstacle just below that speed counts as static ($v = 0$), and its rear
     face would otherwise fall behind more and more.

A track is **confirmed** (and published) once it was matched in `history.min_matches` scans.

The velocity comes from least-squares lines over the history, $\mathrm{slope}(x) = \sum_k (t_k - \bar t)(x_k - \bar x) /
\sum_k (t_k - \bar t)^2$, chosen by `history.velocity_method`:

- **`faces`** (default): only the latest measurements with the track's current box axis are used. Per box axis
  ($u, w, z$) the slopes $v_{lo}$ of the min face and $v_{hi}$ of the max face are fitted. A rigid object that moves
  shifts both faces the same way; points appearing or disappearing on one side (occlusion, viewpoint, clusters
  splitting or merging) shift only one. The velocity along the axis is the smaller of the two if both have the same
  sign, else 0.
- **`centroid`**: slope of the cluster centers $c_k$. Every change of the visible points moves the center, so
  occlusion gives false velocities.
- **`kf`**: Kalman filter per track with a constant-velocity model, state $[p, v]$ of the cluster center. Each
  measurement is one predict (time since the last one, process noise `history.kf_sigma_a`) and one update (center
  with noise `history.kf_sigma_meas`, Joseph form). The filter starts at the first center with $v = 0$ (uncertainty
  `history.kf_sigma_v0`). A center whose squared Mahalanobis distance to the prediction exceeds `history.kf_gate`
  (a jump: clusters splitting or merging, occlusion) restarts the filter there. Uses the whole track, not only the
  history; like `centroid` it sees every change of the visible points.
- **`kf_faces`**: the filter of `kf` on the box faces instead of the center: one filter on the min faces and one on the
  max faces along the box axes ($u, w, z$), with face noise `history.kf_faces_sigma_meas`. Per axis their velocities
  are combined as in `faces` (the smaller one if both have the same sign, else 0), so points appearing or
  disappearing on one side do not give a velocity. There is no gate: the combination already rejects jumps of one
  face, and a restart would hide moving obstacles for `history.min_measurements` scans. A new box axis restarts both
  filters.
- **`box_kalman_filter`**: one filter per track on the offsets of its 6 box faces (`box_kalman_filter.hpp`), with the same model,
  parameters and combination of opposite faces as `kf_faces`. A new box axis does not restart it: the offsets are taken
  from the new box and the velocity is rotated into the new axes, so moving obstacles stay moving.

It is only estimated with at least `history.min_measurements` (usable) measurements. Uneven time steps (lost scans,
occlusion) are handled correctly. 
A track is `STATIC` with $v = 0$ (the remaining velocity is mostly noise) or `LINEAR`:

- `STATIC` → `LINEAR`: $\lVert v \rVert >$ `history.max_static_speed` in `history.dynamic_scans` measurements in a row
- `LINEAR` → `STATIC`: $\lVert v \rVert \le$ `history.static_again_speed`

The second, lower threshold avoids that tracks close to one threshold switch back and forth.

## Interfaces

### Subscribed topics

| Parameter | Default topic | Type | Content |
|---|---|---|---|
| `topics.input.points` | `/rms2/lidar/points` | `sensor_msgs/PointCloud2` | LiDAR scan in the sensor frame, needs a field `ring` (uint16) |
| `topics.input.state` | `/filter/state_estimate` | `nav_msgs/Odometry` | drone pose (world frame), buffered for `state.buffer_duration` |

- **Point cloud QoS:** with `topics.input.points_reliable: true`, reliable `KeepLast(2)`. A scan is about 1.5 MB, and
  with best effort one lost UDP fragment drops the whole scan. Set it to `false` if the driver publishes best effort,
  because a reliable subscriber does not connect to a best-effort publisher.
- **State:** sensor-data QoS. Its `frame_id` becomes the `frame_id` of all published messages.

### Published topics

| Parameter | Default topic | Type | Content |
|---|---|---|---|
| `topics.output.tracked_obstacles` | `/clustering/flic/tracked_obstacles` | `collision_avoidance_msgs/LidarObstacleArray` | confirmed tracks (static and moving) |
| `topics.output.points` | `/clustering/flic/points` | `sensor_msgs/PointCloud2` | points not removed by the map (input of FLIC), world frame |
| `topics.output.clusters` | `/clustering/flic/clusters` | `sensor_msgs/PointCloud2` | cluster points with field `track_id` |
| `topics.output.markers` | `/clustering/flic/markers` | `visualization_msgs/MarkerArray` | track boxes (static blue, moving red, faded if not matched), velocity arrows, IDs |
| `topics.output.split_markers` | `/clustering/flic/split_markers` | `visualization_msgs/MarkerArray` | boxes of the split clusters, debug only (namespace `split_boxes`) |
| `topics.output.map_markers` | `/clustering/flic/map_markers` | `visualization_msgs/MarkerArray` | offline map (latched, repeated every 2 s) |
| `topics.output.stats` | `/clustering/flic/stats` | `collision_avoidance_msgs/TrackingStats` | tracking statistics per scan |
| `topics.output.timing` | `/clustering/flic/timing` | `diagnostic_msgs/DiagnosticStatus` | time per step [ms], only if `debug.publish_timing` |

All messages carry the scan stamp.

## Parameters

Values in `config/flic_clustering.yaml`, schema with defaults and validation in `src/clustering_params.yaml`
(generate_parameter_library). The map path has its own schema (`src/map_params.yaml`), and its value comes from
`map_obstacles/config/map.yaml`, shared with `cbf_node`. All parameters are read-only and read once at startup. The
values below are those of `config/flic_clustering.yaml`.

| Parameter | Value | Unit | Meaning |
|---|---|---|---|
| `map.path` | `maps/Office2_new_lidar_obstacles.csv` | – | offline map, relative to `share/map_obstacles` (in `map.yaml`) |
| `map_removal.margin` | 0.15 | m | points this close outside a map obstacle are removed too |
| `range.min` / `range.max` | 0.3 / 7.0 | m | range limits of the points |
| `state.buffer_duration` | 1.0 | s | how long poses are kept |
| `state.max_time_offset` | 0.20 | s | maximum time between scan stamp and nearest pose |
| `extrinsics.fast_lio_to_body.rotation` | (see file) | – | $R_{BS}$, row-major 3×3 |
| `extrinsics.fast_lio_to_body.translation` | [0, 0, 0] | m | $t_{BS}$ |
| `flic.criterion` | `angle` | – | `euclidean` or `angle` |
| `flic.distance_threshold` | 0.1 | m | `euclidean`: maximum distance of connected pixels |
| `flic.angle_threshold_deg` | 10.0 | deg | `angle`: minimum $\beta$ of connected pixels |
| `flic.search_cols` / `flic.search_rows` | 2 / 1 | – | neighbours per side (columns) and below (rows) |
| `flic.min_cluster_size` | 15 | – | smaller clusters are noise |
| `flic.wrap_around` | true | – | first and last column are neighbours |
| `flic.image_rows` / `flic.image_cols` | 128 / 450 | – | rings / azimuth bins (0.8°) |
| `split.enabled` | true | – | split large, sparsely filled clusters into parts |
| `split.method` | `split` | – | `split` (recursive minimum-volume split) or `patches` (one box per pixel patch) |
| `split.max_fill_factor` | 0.1 | – | fill factor below this ... |
| `split.min_extent` | 1.5 | m | ... and longest box side at least this → split |
| `split.fill_voxel` | 0.1 | m | voxel size of the fill factor |
| `split.ratio` | 0.6 | – | `split`: cut only if the two parts have less than this × the volume |
| `split.slice` | 0.1 | m | `split`: slice width of the cut positions |
| `split.max_boxes` | 10 | – | `split`: parts per cluster |
| `split.min_box_points` | 20 | – | `split`: points per part of a cut |
| `split.patch_rows` | 8 | – | `patches`: rows (rings) per patch |
| `split.patch_cols` | 8 | – | `patches`: columns (azimuth bins) per patch |
| `split.min_thickness` | 0.3 | m | minimum side of a box (both methods) |
| `split.reuse` | true | – | keep the previous scan's boxes if they still fit |
| `split.reuse_ratio` | 0.95 | – | `reuse`: fraction of points within `reuse_margin` of an old box |
| `split.reuse_margin` | 0.2 | m | `reuse`: matching distance |
| `split.reuse_max_growth` | 0.2 | – | `reuse`: maximum volume growth per scan, else split again |
| `history.num_measurements` | 5 | – | measurements kept per track |
| `history.min_measurements` | 3 | – | measurements before the velocity is estimated |
| `history.velocity_method` | `faces` | – | `faces` (both box faces must move), `centroid`, `kf`, `kf_faces` or `box_kalman_filter` |
| `history.kf_sigma_a` | 1.0 | m/s² | `kf`, `kf_faces`, `box_kalman_filter`: acceleration process noise |
| `history.kf_sigma_meas` | 0.05 | m | `kf`: noise of the cluster center |
| `history.kf_faces_sigma_meas` | 0.1 | m | `kf_faces`, `box_kalman_filter`: noise of a box face |
| `history.kf_sigma_v0` | 1.0 | m/s | `kf`, `kf_faces`, `box_kalman_filter`: initial velocity uncertainty |
| `history.kf_gate` | 11.34 | – | `kf`: restart the filter above this squared Mahalanobis distance; 0 = off |
| `history.max_static_speed` | 0.75 | m/s | a static track becomes dynamic above this speed ... |
| `history.dynamic_scans` | 1 | – | ... in this many measurements in a row |
| `history.static_again_speed` | 0 | m/s | a dynamic track becomes static at this speed or below; 0 = `max_static_speed` |
| `history.max_association_distance` | 0.5 (default) | m | maximum distance of predicted track center and cluster center |
| `history.reorient_ratio` | 0.2 | – | keep the box axis unless the PCA footprint is this much smaller |
| `history.shrink_speed` | 0 (off) | m/s | box faces move inwards at most this fast (outwards: immediately) |
| `history.min_matches` | 3 | – | scans before a track is confirmed and published |
| `history.tentative_missed_scans` | 1 | – | missed scans an unconfirmed track survives |
| `history.track_timeout` | 0.5 | s | confirmed tracks not seen this long are deleted |
| `history.lidar_frequency` | 10 | Hz | scan rate, for the timeout of unconfirmed tracks |
| `map_visualization.hide_ceiling` | true | – | do not draw the ceiling in `map_markers` |
| `map_visualization.ceiling_band` | 1.0 | m | obstacles this close to the top of the map count as ceiling |
| `debug.publish_timing` | false | – | publish the time per step on `topics.output.timing` |

## Usage

Build (from the workspace root):

```bash
colcon build --packages-up-to clustering
source install/setup.bash
```

There is no launch file yet. Run the node with the shared map file and its own config, by default on simulated time
from a bag played with `--clock`:

```bash
ros2 run clustering flic_clustering_app --ros-args \
  --params-file $(ros2 pkg prefix map_obstacles)/share/map_obstacles/config/map.yaml \
  --params-file $(ros2 pkg prefix clustering)/share/clustering/config/flic_clustering.yaml \
  -p use_sim_time:=true
```

In RViz, show `/clustering/flic/clusters` as PointCloud2 (color transformer "Intensity", channel `track_id`), and
`markers`, `split_markers` and `map_markers` as MarkerArray.

## Current limitations

- **Ring field:** FLIC needs the field `ring` in the point cloud. Scans without it are skipped (error, throttled).
- **One scan only:** the clusters come from one scan; sparse or partly hidden objects can split or flicker. This is
  reduced by `min_matches` and `tentative_missed_scans`.
- **Motion during the scan:** all points of a scan are transformed with the pose at the scan stamp. A scan takes
  100 ms, so fast rotations of the drone smear the points (see `rotation_100ms` in the stats).
- **Parts of split clusters:** their centers shift when the cluster is split differently or seen from another side,
  which can give them a false velocity.
- **Track boxes:** a box is fitted only to the visible side of an object and is rotated about $z$ only.
