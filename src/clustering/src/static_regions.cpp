// Static regions, see clustering/static_regions.hpp.
#include "clustering/static_regions.hpp"

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <tuple>
#include <utility>

namespace clustering {

namespace {

constexpr double PI = 3.141592653589793;

/// @brief Front normal of a patch (unit, pointing towards the sensor).
Eigen::Vector3d patchNormal(const std::vector<Eigen::Vector3d>& pts, const Eigen::Vector3d& sensor_origin,
                            const StaticRegionParams& params) {
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (const auto& p : pts) {
        mean += p;
    }
    mean /= static_cast<double>(pts.size());
    Eigen::Vector3d ray = sensor_origin - mean;  // towards the sensor
    if (ray.norm() < 1e-9) {
        ray = Eigen::Vector3d::UnitZ();
    }
    ray.normalize();
    if (params.normal == PatchNormal::Ray || pts.size() < 3) {
        return ray;
    }
    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
    for (const auto& p : pts) {
        const Eigen::Vector3d d = p - mean;
        cov += d * d.transpose();
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(cov);
    const Eigen::Vector3d eig = solver.eigenvalues();  // ascending
    const double sum = eig.sum();
    if (sum <= 1e-12 || eig(0) / sum > params.planarity || eig(1) / sum < 1e-3) {
        return ray;  // not planar (or a line): the surface normal is not defined
    }
    Eigen::Vector3d normal = solver.eigenvectors().col(0);
    if (normal.dot(ray) < 0.0) {
        normal = -normal;  // towards the sensor
    }
    return normal.normalized();
}

/// @brief Axes of a patch box: z = normal, x horizontal (perpendicular to the normal), y = z x x.
Eigen::Matrix3d patchAxes(const Eigen::Vector3d& normal) {
    Eigen::Vector3d x = Eigen::Vector3d::UnitZ().cross(normal);
    if (x.norm() < 1e-6) {
        x = Eigen::Vector3d::UnitX();  // normal (almost) vertical: any horizontal axis
    }
    x.normalize();
    const Eigen::Vector3d y = normal.cross(x).normalized();
    Eigen::Matrix3d axes;
    axes.col(0) = x;
    axes.col(1) = y;
    axes.col(2) = normal;
    return axes;
}

}  // namespace

std::vector<HalfPlane> OrientedBox::planes() const {
    std::vector<HalfPlane> out;
    out.reserve(6);
    for (int k = 0; k < 3; ++k) {
        const Eigen::Vector3d a = axes.col(k);
        const double c = a.dot(center);
        // face at a.x = c + h, normal +a: free side a.x - (c + h) >= 0; face at a.x = c - h, normal -a
        out.push_back(HalfPlane{a, -(c + half_extent(k))});
        out.push_back(HalfPlane{-a, c - half_extent(k)});
    }
    // order +x, -x, +y, -y, +z (front), -z
    return out;
}

double OrientedBox::volume() const {
    return 8.0 * half_extent.prod();
}

bool OrientedBox::contains(const Eigen::Vector3d& p, const double eps) const {
    const Eigen::Vector3d local = axes.transpose() * (p - center);
    return (local.cwiseAbs() - half_extent).maxCoeff() <= eps;
}

Eigen::Vector3d alignedBoxExtent(const std::vector<HalfPlane>& box) {
    if (box.size() != 6) {
        return Eigen::Vector3d::Zero();
    }
    // face at s_max: n = +axis, offset = -s_max; face at s_min: n = -axis, offset = s_min
    return Eigen::Vector3d(-box[0].offset - box[1].offset, -box[2].offset - box[3].offset,
                           -box[4].offset - box[5].offset);
}

double fillFactor(const std::vector<Eigen::Vector3d>& points, const std::vector<HalfPlane>& box, const double voxel) {
    const double volume = alignedBoxExtent(box).prod();
    if (points.empty() || volume <= 0.0 || voxel <= 0.0) {
        return 0.0;
    }
    std::set<std::tuple<long, long, long>> occupied;
    for (const auto& p : points) {
        occupied.emplace(static_cast<long>(std::floor(p.x() / voxel)), static_cast<long>(std::floor(p.y() / voxel)),
                         static_cast<long>(std::floor(p.z() / voxel)));
    }
    return std::min(1.0, static_cast<double>(occupied.size()) * voxel * voxel * voxel / volume);
}

bool isStaticRegion(const std::vector<Eigen::Vector3d>& points, const std::vector<HalfPlane>& box,
                    const StaticRegionParams& params) {
    return alignedBoxExtent(box).maxCoeff() >= params.min_extent &&
           fillFactor(points, box, params.fill_voxel) < params.max_fill_factor;
}

std::vector<OrientedBox> patchBoxes(const RangeImage& image, const std::vector<Eigen::Vector3d>& points,
                                    const std::vector<std::size_t>& cluster, const Eigen::Vector3d& sensor_origin,
                                    const StaticRegionParams& params) {
    const int cols = image.cols();
    const int patch_rows = std::max(1, params.patch_rows);
    const int patch_cols = std::max(1, params.patch_cols);
    const double half_pixel_angle = PI / static_cast<double>(cols);  // half of the azimuth step [rad]

    // points of the cluster per patch (patch = block of patch_rows x patch_cols pixels)
    std::map<std::pair<int, int>, std::vector<Eigen::Vector3d>> patches;
    for (const std::size_t i : cluster) {
        const int pixel = image.pixelOf(i);
        if (pixel < 0) {
            continue;
        }
        patches[{(pixel / cols) / patch_rows, (pixel % cols) / patch_cols}].push_back(points[i]);
    }

    std::vector<OrientedBox> boxes;
    boxes.reserve(patches.size());
    for (const auto& [key, pts] : patches) {
        if (pts.size() < params.min_patch_points) {
            continue;
        }
        const Eigen::Vector3d normal = patchNormal(pts, sensor_origin, params);
        const Eigen::Matrix3d axes = patchAxes(normal);

        // extent of the points in the box frame
        Eigen::Vector3d lo = Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
        Eigen::Vector3d hi = -lo;
        double range_sum = 0.0;
        for (const auto& p : pts) {
            const Eigen::Vector3d local = axes.transpose() * p;
            lo = lo.cwiseMin(local);
            hi = hi.cwiseMax(local);
            range_sum += (p - sensor_origin).norm();
        }
        // sides: half a pixel footprint around the points; front: the point closest to the sensor (largest z);
        // back: depth behind the farthest point
        const double margin = range_sum / static_cast<double>(pts.size()) * half_pixel_angle;
        lo.x() -= margin;
        hi.x() += margin;
        lo.y() -= margin;
        hi.y() += margin;
        lo.z() -= params.depth;

        OrientedBox box;
        box.axes = axes;
        box.half_extent = 0.5 * (hi - lo);
        box.center = axes * (0.5 * (hi + lo));
        boxes.push_back(box);
    }
    return boxes;
}

}  // namespace clustering
