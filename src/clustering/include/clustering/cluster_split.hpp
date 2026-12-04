// Splitting of large, sparsely filled clusters (desks, chairs and shelves that touch each other): instead of one big,
// mostly empty box, such a cluster is split into parts by a recursive minimum-volume split of its box (splitBoxes).
// The points of each part (partitionByBoxes) are then tracked like any other cluster. To keep the parts stable over
// the scans, the boxes of the previous scan are reused while they still fit (reuseBoxes).
// All boxes are upright (z = map z, horizontal orientation by a PCA). Plain C++ / Eigen only.
#pragma once

#include "clustering/clustering.hpp"

#include <Eigen/Core>

#include <cstddef>
#include <vector>

namespace clustering {

/// Parameters of the cluster split.
struct SplitParams {
    double max_fill_factor = 0.1;   ///< a cluster with a lower fill factor ...
    double min_extent = 1.5;        ///< ... and a box side at least this long is split [m]
    double fill_voxel = 0.1;        ///< voxel size for the fill factor [m]
    double ratio = 0.6;             ///< a cut is made only if the two parts' volume is below this x the volume of the
                                    ///< box [-]
    double slice = 0.1;             ///< width of the slices the cut positions are chosen from [m]
    int max_boxes = 10;             ///< at most this many boxes per cluster [-]
    std::size_t min_box_points = 20;  ///< both parts of a cut need at least this many points [-]
    double min_thickness = 0.3;     ///< minimum side length of a box [m]
    bool reuse = true;              ///< keep the boxes of the previous scan if they still fit (reuseBoxes)
    double reuse_ratio = 0.95;      ///< reuse: at least this fraction of the points within reuse_margin of an old box [-]
    double reuse_margin = 0.2;      ///< reuse: points this close to an old box count as matched [m]
    double reuse_max_growth = 0.2;  ///< reuse: the boxes may grow by at most this x their volume per scan [-]
};

/// A box with arbitrary orientation: center, axes (columns: x, y, z of the box, a rotation; here upright,
/// z = map z) and half extents.
struct OrientedBox {
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    Eigen::Matrix3d axes = Eigen::Matrix3d::Identity();
    Eigen::Vector3d half_extent = Eigen::Vector3d::Zero();

    /// @brief The 6 half-planes (normals out of the box, HalfPlane convention): +x, -x, +y, -y, +z, -z.
    std::vector<HalfPlane> planes() const;

    double volume() const;

    /// @brief Is p inside the box (up to eps [m])?
    bool contains(const Eigen::Vector3d& p, double eps = 1e-9) const;
};

/// @brief Side lengths of a box from fitAlignedBox (6 planes +u, -u, +w, -w, +z, -z) [m].
Eigen::Vector3d alignedBoxExtent(const std::vector<HalfPlane>& box);

/// @brief Fill factor of a cluster: occupied voxels (edge voxel) x voxel volume / box volume, at most 1.
///        Close to 1: the box fits the points tightly; close to 0: the box is mostly empty.
double fillFactor(const std::vector<Eigen::Vector3d>& points, const std::vector<HalfPlane>& box, double voxel);

/// @brief Should the cluster be split: fill factor below max_fill_factor and its longest box side at least
///        min_extent?
bool needsSplit(const std::vector<Eigen::Vector3d>& points, const std::vector<HalfPlane>& box,
                const SplitParams& params);

/// @brief Boxes of one cluster by a recursive minimum-volume split. All boxes share the upright frame of the whole
///        cluster (z = map z, x = largest horizontal spread, horizontalMainAxis). Starting from the box around all
///        points, the box with the largest volume is split next:
///          1. along each axis, the points are sorted into slices of width slice; the min / max of each slice on the
///             other two axes, accumulated from both ends, give the tight box on each side of every cut
///          2. the cut (any axis, between two slices) with the smallest volume of the two parts is taken if that volume
///             is below ratio x the box volume and both parts have at least min_box_points points
///        until no box can be split or there are max_boxes boxes. Every side is at least min_thickness (also in the
///        volumes compared). Linear in the number of points per split.
/// @param points the cluster's points, world frame (at least one)
std::vector<OrientedBox> splitBoxes(const std::vector<Eigen::Vector3d>& points, const SplitParams& params);

/// @brief Split a cluster's points by boxes: each point goes to the box that contains it, or else the nearest one
///        (distance to the box). Boxes without points give no part, so there are at most boxes.size() parts.
/// @param boxes at least one
std::vector<std::vector<Eigen::Vector3d>> partitionByBoxes(const std::vector<Eigen::Vector3d>& points,
                                                           const std::vector<OrientedBox>& boxes);

/// @brief Reuse of the previous scan's boxes for one cluster. Each point is assigned to the nearest old box that
///        is not claimed yet (distance 0 inside, else the distance to the box). If at least reuse_ratio of the points
///        are within reuse_margin of their box, the old boxes that got points are kept and marked in claimed: same
///        frame, refit tightly around their points (the other points go to the nearest kept box; every side at least
///        min_thickness), so they can grow and shrink. Otherwise, or if the kept boxes would grow by more than
///        reuse_max_growth x their volume, nothing is claimed and the result is empty: the cluster has to be split
///        again.
/// @param previous boxes of all split clusters of the previous scan, world frame
/// @param[in,out] claimed one flag per previous box: already taken by another cluster of this scan
/// @param points the cluster's points, world frame
std::vector<OrientedBox> reuseBoxes(const std::vector<OrientedBox>& previous, std::vector<bool>& claimed,
                                    const std::vector<Eigen::Vector3d>& points, const SplitParams& params);

}  // namespace clustering
