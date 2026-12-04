// Splitting of large, sparsely filled clusters into parts, see clustering/cluster_split.hpp.
#include "clustering/cluster_split.hpp"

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

/// @brief Axes of an upright box: x = direction of the largest horizontal spread (horizontalMainAxis, as in
///        fitAlignedBox), y = x rotated by +90 deg about z, z = map z. Right-handed.
Eigen::Matrix3d uprightAxes(const std::vector<Eigen::Vector3d>& pts) {
    const Eigen::Vector2d u = horizontalMainAxis(pts);
    Eigen::Matrix3d axes;
    axes.col(0) = Eigen::Vector3d(u.x(), u.y(), 0.0);
    axes.col(1) = Eigen::Vector3d(-u.y(), u.x(), 0.0);
    axes.col(2) = Eigen::Vector3d::UnitZ();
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
    // order +x, -x, +y, -y, +z, -z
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

bool needsSplit(const std::vector<Eigen::Vector3d>& points, const std::vector<HalfPlane>& box,
                    const SplitParams& params) {
    return alignedBoxExtent(box).maxCoeff() >= params.min_extent &&
           fillFactor(points, box, params.fill_voxel) < params.max_fill_factor;
}

namespace {

/// A part of a cluster during splitBoxes: its points (indices into the local coordinates) and tight bounds.
struct SplitPart {
    std::vector<std::size_t> idx;
    Eigen::Vector3d lo, hi;
    bool final = false;  ///< no cut found: not split again
};

/// @brief Volume of the box lo..hi with every side at least min_side.
double boxVolume(const Eigen::Vector3d& lo, const Eigen::Vector3d& hi, const double min_side) {
    return (hi - lo).cwiseMax(min_side).prod();
}

/// @brief Tight bounds of the points idx of local.
void partBounds(const std::vector<Eigen::Vector3d>& local, SplitPart& part) {
    part.lo = Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
    part.hi = -part.lo;
    for (const std::size_t i : part.idx) {
        part.lo = part.lo.cwiseMin(local[i]);
        part.hi = part.hi.cwiseMax(local[i]);
    }
}

/// A cut of a part: along axis, points with slice < slice go to the first part.
struct Cut {
    double volume = std::numeric_limits<double>::infinity();  ///< volume of the two parts
    int axis = -1;
    int slice = 0;
};

/// @brief Best cut of the part (smallest volume of the two parts) over all axes and slice boundaries, both parts with
///        at least min_box_points points. axis = -1 if there is none.
Cut bestCut(const std::vector<Eigen::Vector3d>& local, const SplitPart& part, const SplitParams& params) {
    const double inf = std::numeric_limits<double>::infinity();
    const double width = params.slice;
    Cut best;
    for (int axis = 0; axis < 3; ++axis) {
        const int num_slices = static_cast<int>(std::floor((part.hi(axis) - part.lo(axis)) / width)) + 1;
        if (num_slices < 2) {
            continue;
        }
        // bounds and point count per slice
        std::vector<Eigen::Vector3d> slice_lo(num_slices, Eigen::Vector3d::Constant(inf));
        std::vector<Eigen::Vector3d> slice_hi(num_slices, Eigen::Vector3d::Constant(-inf));
        std::vector<std::size_t> count(num_slices, 0);
        for (const std::size_t i : part.idx) {
            const int s = std::min(num_slices - 1, static_cast<int>((local[i](axis) - part.lo(axis)) / width));
            slice_lo[s] = slice_lo[s].cwiseMin(local[i]);
            slice_hi[s] = slice_hi[s].cwiseMax(local[i]);
            ++count[s];
        }
        // suffix bounds: slices s .. end
        std::vector<Eigen::Vector3d> suffix_lo(num_slices), suffix_hi(num_slices);
        std::vector<std::size_t> suffix_count(num_slices);
        suffix_lo[num_slices - 1] = slice_lo[num_slices - 1];
        suffix_hi[num_slices - 1] = slice_hi[num_slices - 1];
        suffix_count[num_slices - 1] = count[num_slices - 1];
        for (int s = num_slices - 2; s >= 0; --s) {
            suffix_lo[s] = suffix_lo[s + 1].cwiseMin(slice_lo[s]);
            suffix_hi[s] = suffix_hi[s + 1].cwiseMax(slice_hi[s]);
            suffix_count[s] = suffix_count[s + 1] + count[s];
        }
        // prefix bounds while going through the cuts: slices 0 .. s-1 | s .. end
        Eigen::Vector3d prefix_lo = Eigen::Vector3d::Constant(inf);
        Eigen::Vector3d prefix_hi = Eigen::Vector3d::Constant(-inf);
        std::size_t prefix_count = 0;
        for (int s = 1; s < num_slices; ++s) {
            prefix_lo = prefix_lo.cwiseMin(slice_lo[s - 1]);
            prefix_hi = prefix_hi.cwiseMax(slice_hi[s - 1]);
            prefix_count += count[s - 1];
            if (prefix_count < params.min_box_points || suffix_count[s] < params.min_box_points) {
                continue;
            }
            const double volume = boxVolume(prefix_lo, prefix_hi, params.min_thickness) +
                                  boxVolume(suffix_lo[s], suffix_hi[s], params.min_thickness);
            if (volume < best.volume) {
                best = Cut{volume, axis, s};
            }
        }
    }
    return best;
}

}  // namespace

std::vector<OrientedBox> splitBoxes(const std::vector<Eigen::Vector3d>& points, const SplitParams& params) {
    if (points.empty()) {
        return {};
    }
    const Eigen::Matrix3d axes = uprightAxes(points);
    std::vector<Eigen::Vector3d> local(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
        local[i] = axes.transpose() * points[i];
    }

    std::vector<SplitPart> parts(1);
    parts[0].idx.resize(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
        parts[0].idx[i] = i;
    }
    partBounds(local, parts[0]);

    const std::size_t max_boxes = static_cast<std::size_t>(std::max(1, params.max_boxes));
    while (parts.size() < max_boxes) {
        // the largest part that may still be split
        std::size_t next = parts.size();
        double next_volume = -1.0;
        for (std::size_t k = 0; k < parts.size(); ++k) {
            const double volume = boxVolume(parts[k].lo, parts[k].hi, params.min_thickness);
            if (!parts[k].final && volume > next_volume) {
                next = k;
                next_volume = volume;
            }
        }
        if (next == parts.size()) {
            break;  // nothing left to split
        }
        const Cut cut = bestCut(local, parts[next], params);
        if (cut.axis < 0 || cut.volume >= params.ratio * next_volume) {
            parts[next].final = true;
            continue;
        }
        // split: slice < cut.slice -> first part
        SplitPart first, second;
        const int num_slices =
            static_cast<int>(std::floor((parts[next].hi(cut.axis) - parts[next].lo(cut.axis)) / params.slice)) + 1;
        for (const std::size_t i : parts[next].idx) {
            // same slice index as in bestCut (clamped to the last slice)
            const int s = std::min(num_slices - 1,
                                   static_cast<int>((local[i](cut.axis) - parts[next].lo(cut.axis)) / params.slice));
            (s < cut.slice ? first : second).idx.push_back(i);
        }
        partBounds(local, first);
        partBounds(local, second);
        parts[next] = std::move(first);
        parts.push_back(std::move(second));
    }

    std::vector<OrientedBox> boxes;
    boxes.reserve(parts.size());
    for (const SplitPart& part : parts) {
        const Eigen::Vector3d mid = 0.5 * (part.lo + part.hi);
        OrientedBox box;
        box.axes = axes;
        box.center = axes * mid;
        box.half_extent = 0.5 * (part.hi - part.lo).cwiseMax(params.min_thickness);
        boxes.push_back(box);
    }
    return boxes;
}

std::vector<OrientedBox> patchBoxes(const RangeImage& image, const std::vector<Eigen::Vector3d>& points,
                                    const std::vector<std::size_t>& cluster, const Eigen::Vector3d& sensor_origin,
                                    const SplitParams& params) {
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
        const Eigen::Matrix3d axes = uprightAxes(pts);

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
        // half a pixel footprint around the points on every axis; every side at least min_thickness (flat patches)
        const double margin = range_sum / static_cast<double>(pts.size()) * half_pixel_angle;
        for (int k = 0; k < 3; ++k) {
            lo(k) -= margin;
            hi(k) += margin;
            const double grow = std::max(0.0, params.min_thickness - (hi(k) - lo(k))) / 2.0;
            lo(k) -= grow;
            hi(k) += grow;
        }

        OrientedBox box;
        box.axes = axes;
        box.half_extent = 0.5 * (hi - lo);
        box.center = axes * (0.5 * (hi + lo));
        boxes.push_back(box);
    }
    return boxes;
}

std::vector<std::vector<Eigen::Vector3d>> partitionByBoxes(const std::vector<Eigen::Vector3d>& points,
                                                           const std::vector<OrientedBox>& boxes) {
    std::vector<std::vector<Eigen::Vector3d>> parts(boxes.size());
    if (boxes.empty()) {
        return parts;
    }
    for (const auto& p : points) {
        std::size_t owner = 0;
        double best = std::numeric_limits<double>::infinity();
        for (std::size_t b = 0; b < boxes.size() && best > 0.0; ++b) {
            const Eigen::Vector3d local = boxes[b].axes.transpose() * (p - boxes[b].center);
            const double d = (local.cwiseAbs() - boxes[b].half_extent).cwiseMax(0.0).norm();
            if (d < best) {
                best = d;
                owner = b;
            }
        }
        parts[owner].push_back(p);
    }
    parts.erase(std::remove_if(parts.begin(), parts.end(), [](const auto& part) { return part.empty(); }), parts.end());
    return parts;
}

std::vector<OrientedBox> reuseBoxes(const std::vector<OrientedBox>& previous, std::vector<bool>& claimed,
                                    const std::vector<Eigen::Vector3d>& points, const SplitParams& params) {
    if (previous.empty() || points.empty()) {
        return {};
    }
    // nearest unclaimed old box of every point and its distance to it (0 inside)
    const std::size_t none = previous.size();
    std::vector<std::size_t> owner(points.size(), none);
    std::vector<double> dist(points.size(), std::numeric_limits<double>::infinity());
    for (std::size_t i = 0; i < points.size(); ++i) {
        for (std::size_t b = 0; b < previous.size(); ++b) {
            if (claimed[b]) {
                continue;
            }
            const OrientedBox& box = previous[b];
            const Eigen::Vector3d local = box.axes.transpose() * (points[i] - box.center);
            const double d = (local.cwiseAbs() - box.half_extent).cwiseMax(0.0).norm();
            if (d < dist[i]) {
                dist[i] = d;
                owner[i] = b;
                if (d == 0.0) {
                    break;
                }
            }
        }
    }

    // enough points matched? the old boxes with a matched point are kept
    std::size_t matched = 0;
    std::vector<bool> keep(previous.size(), false);
    for (std::size_t i = 0; i < points.size(); ++i) {
        if (owner[i] != none && dist[i] <= params.reuse_margin) {
            ++matched;
            keep[owner[i]] = true;
        }
    }
    if (static_cast<double>(matched) < params.reuse_ratio * static_cast<double>(points.size())) {
        return {};
    }

    // the other points go to the nearest kept box
    for (std::size_t i = 0; i < points.size(); ++i) {
        if (owner[i] != none && keep[owner[i]] && dist[i] <= params.reuse_margin) {
            continue;
        }
        double best = std::numeric_limits<double>::infinity();
        for (std::size_t b = 0; b < previous.size(); ++b) {
            if (!keep[b]) {
                continue;
            }
            const OrientedBox& box = previous[b];
            const Eigen::Vector3d local = box.axes.transpose() * (points[i] - box.center);
            const double d = (local.cwiseAbs() - box.half_extent).cwiseMax(0.0).norm();
            if (d < best) {
                best = d;
                owner[i] = b;
            }
        }
    }

    // refit the kept boxes in their own frame: tight around their points, every side at least min_thickness
    std::vector<Eigen::Vector3d> lo(previous.size(), Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity()));
    std::vector<Eigen::Vector3d> hi(previous.size(), Eigen::Vector3d::Constant(-std::numeric_limits<double>::infinity()));
    for (std::size_t i = 0; i < points.size(); ++i) {
        const OrientedBox& box = previous[owner[i]];
        const Eigen::Vector3d local = box.axes.transpose() * (points[i] - box.center);
        lo[owner[i]] = lo[owner[i]].cwiseMin(local);
        hi[owner[i]] = hi[owner[i]].cwiseMax(local);
    }
    std::vector<OrientedBox> boxes;
    double old_volume = 0.0;
    double new_volume = 0.0;
    for (std::size_t b = 0; b < previous.size(); ++b) {
        if (!keep[b]) {
            continue;
        }
        for (int k = 0; k < 3; ++k) {
            const double grow = std::max(0.0, params.min_thickness - (hi[b](k) - lo[b](k))) / 2.0;
            lo[b](k) -= grow;
            hi[b](k) += grow;
        }
        OrientedBox box = previous[b];
        box.half_extent = 0.5 * (hi[b] - lo[b]);
        box.center = previous[b].center + box.axes * (0.5 * (hi[b] + lo[b]));
        old_volume += previous[b].volume();
        new_volume += box.volume();
        boxes.push_back(box);
    }
    if (new_volume > (1.0 + params.reuse_max_growth) * old_volume) {
        return {};
    }
    for (std::size_t b = 0; b < previous.size(); ++b) {
        if (keep[b]) {
            claimed[b] = true;
        }
    }
    return boxes;
}

}  // namespace clustering
