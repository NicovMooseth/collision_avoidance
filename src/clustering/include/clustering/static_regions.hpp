// Static regions: large clusters that fill their box only sparsely (desks, chairs and shelves that touch each other)
// are not tracked as one dynamic obstacle with one big box. Their pixels in the range image are grouped into small
// patches; every patch becomes a tight oriented box whose front face is a half-plane through its closest point,
// facing the LiDAR (or the estimated surface), and which only covers the patch's own region.
// Plain C++ / Eigen only.
#pragma once

#include "clustering/clustering.hpp"
#include "clustering/range_image.hpp"

#include <Eigen/Core>

#include <cstddef>
#include <vector>

namespace clustering {

/// Direction of the front face of a patch box.
enum class PatchNormal {
    Ray,      ///< towards the LiDAR (from the patch points to the sensor)
    Surface,  ///< estimated surface normal of the patch points (PCA), oriented towards the LiDAR; falls back to Ray
              ///< if the patch is not planar or has fewer than 3 points
};

/// Parameters of the static regions.
struct StaticRegionParams {
    double max_fill_factor = 0.1;   ///< a cluster with a lower fill factor ...
    double min_extent = 1.5;        ///< ... and a box side at least this long is a static region [m]
    double fill_voxel = 0.1;        ///< voxel size for the fill factor [m]
    int patch_rows = 4;             ///< pixels per patch in the range image (rows = rings) [-]
    int patch_cols = 4;             ///< pixels per patch (columns = azimuth bins) [-]
    double depth = 0.3;             ///< a patch box reaches this far behind its farthest point (along its normal) [m]
    PatchNormal normal = PatchNormal::Ray;
    double planarity = 0.05;        ///< Surface: planar if the smallest PCA eigenvalue / sum of eigenvalues is lower [-]
    std::size_t min_patch_points = 1;  ///< patches with fewer points are dropped [-]
};

/// A box with arbitrary orientation: center, axes (columns: x, y, z of the box; z = front normal of a patch box,
/// pointing towards the LiDAR) and half extents.
struct OrientedBox {
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    Eigen::Matrix3d axes = Eigen::Matrix3d::Identity();
    Eigen::Vector3d half_extent = Eigen::Vector3d::Zero();

    /// @brief The 6 half-planes (normals out of the box, HalfPlane convention): +x, -x, +y, -y, +z (front), -z.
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

/// @brief Is the cluster a static region: fill factor below max_fill_factor and its longest box side at least
///        min_extent?
bool isStaticRegion(const std::vector<Eigen::Vector3d>& points, const std::vector<HalfPlane>& box,
                    const StaticRegionParams& params);

/// @brief Patch boxes of one cluster: its pixels in the range image are grouped into patches of
///        patch_rows x patch_cols pixels; each patch becomes an oriented box around its points:
///          front face (z axis): through the patch point closest to the sensor along the normal, normal = ray towards
///                               the sensor or the surface normal (params.normal)
///          sides: tight around the points (projections on the two other axes) plus half a pixel footprint
///          back face: depth behind the farthest point
/// @param image range image of the scan (the cluster's points must have been entered: pixelOf)
/// @param points all points of the scan (same indices as in image.build), world frame
/// @param cluster indices of the cluster's points into points
/// @param sensor_origin LiDAR position in the world frame at scan time
std::vector<OrientedBox> patchBoxes(const RangeImage& image, const std::vector<Eigen::Vector3d>& points,
                                    const std::vector<std::size_t>& cluster, const Eigen::Vector3d& sensor_origin,
                                    const StaticRegionParams& params);

}  // namespace clustering
