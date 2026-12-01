// FLIC: Fast LiDAR Image Clustering, see clustering/range_image.hpp.
//
// Steps:
//   1. mapping ray -> pixel: row = ring, column = azimuth bin (RangeImage::build, RangeImage::column)
//   2. connections: every pixel against its neighbours within search_rows / search_cols, connected if they pass the
//      criterion: 3D distance below distance_threshold, or the angle beta above angle_threshold (pixelsConnected)
//   3. connected components with union-find (UnionFind), columns wrap around at 360 deg
//   4. labels: components with at least min_cluster_size points get 1, 2, ..., the rest 0 (noise)
#include "clustering/range_image.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <utility>
#include <vector>

namespace clustering {

namespace {

constexpr double TWO_PI = 6.283185307179586;

/// Disjoint sets over the points for the connected components, with path compression and union by size.
class UnionFind {
public:
    explicit UnionFind(std::size_t size);

    /// @brief Representative of the set of element i.
    std::size_t find(std::size_t i);

    /// @brief Merge the sets of a and b.
    void unite(std::size_t a, std::size_t b);

    /// @brief Number of elements in the set of element i.
    std::size_t size(std::size_t i);

private:
    std::vector<std::size_t> parent_;
    std::vector<std::size_t> size_;
};

/// @brief Column index with wrap-around (360 deg) or -1 if outside the image and wrap_around is off.
int wrapColumn(int col, int cols, bool wrap_around);

/// @brief Are points a and b (indices into points / the image) in the same cluster by params.criterion?
bool pixelsConnected(std::size_t a, std::size_t b, const RangeImage& image, const std::vector<Eigen::Vector3d>& points,
                     const FlicParams& params);

}  // namespace

// ---- RangeImage -----------------------------------------------------------------------------------------------------

RangeImage::RangeImage(const RangeImageParams& params) : params_(params) {
    if (params_.rows <= 0 || params_.cols <= 0) {
        throw std::invalid_argument("RangeImage: rows and cols must be positive");
    }
    const auto num_pixels = static_cast<std::size_t>(params_.rows) * static_cast<std::size_t>(params_.cols);
    index_.assign(num_pixels, -1);
    range_.assign(num_pixels, 0.0f);
}

void RangeImage::build(const std::vector<Eigen::Vector3f>& sensor_points, const std::vector<std::uint16_t>& rings,
                       const std::vector<bool>* valid) {
    if (rings.size() != sensor_points.size()) {
        throw std::invalid_argument("RangeImage::build: one ring per point needed");
    }
    if (valid != nullptr && valid->size() != sensor_points.size()) {
        throw std::invalid_argument("RangeImage::build: one valid flag per point needed");
    }
    clear();
    pixel_of_point_.assign(sensor_points.size(), -1);
    sensor_points_ = sensor_points;  // beam directions for the angle criterion

    const auto min_range = static_cast<float>(params_.min_range);
    const auto max_range = static_cast<float>(params_.max_range);
    for (std::size_t i = 0; i < sensor_points.size(); ++i) {
        if (valid != nullptr && !(*valid)[i]) {
            continue;
        }
        const Eigen::Vector3f& p = sensor_points[i];
        const float range = p.norm();
        if (!std::isfinite(range) || range < min_range || range > max_range || rings[i] >= params_.rows) {
            continue;  // no echo (0, 0, 0), too far, or a ring the image does not have
        }
        const int pixel = rings[i] * params_.cols + column(p);
        pixel_of_point_[i] = pixel;
        // the closest point of the pixel is its point; the others are attached to it in flicClustering
        if (index_[pixel] < 0 || range < range_[pixel]) {
            index_[pixel] = static_cast<int>(i);
            range_[pixel] = range;
        }
    }
}

void RangeImage::clear() {
    std::fill(index_.begin(), index_.end(), -1);
    std::fill(range_.begin(), range_.end(), 0.0f);
    pixel_of_point_.clear();
    sensor_points_.clear();
}

int RangeImage::column(const Eigen::Vector3f& sensor_point) const {
    // azimuth in [0, 2 pi), counter-clockwise from x
    double azimuth = std::atan2(static_cast<double>(sensor_point.y()), static_cast<double>(sensor_point.x()));
    if (azimuth < 0.0) {
        azimuth += TWO_PI;
    }
    const int col = static_cast<int>(azimuth / TWO_PI * params_.cols);
    return col >= params_.cols ? params_.cols - 1 : col;  // azimuth just below 2 pi can round up to cols
}

int RangeImage::index(int row, int col) const {
    if (row < 0 || row >= params_.rows || col < 0 || col >= params_.cols) {
        return -1;
    }
    return index_[static_cast<std::size_t>(row) * static_cast<std::size_t>(params_.cols) + static_cast<std::size_t>(col)];
}

float RangeImage::range(int row, int col) const {
    if (row < 0 || row >= params_.rows || col < 0 || col >= params_.cols) {
        return 0.0f;
    }
    return range_[static_cast<std::size_t>(row) * static_cast<std::size_t>(params_.cols) + static_cast<std::size_t>(col)];
}

int RangeImage::pixelOf(std::size_t i) const {
    return i < pixel_of_point_.size() ? pixel_of_point_[i] : -1;
}

std::size_t RangeImage::numPoints() const {
    return pixel_of_point_.size();
}

const Eigen::Vector3f& RangeImage::sensorPoint(std::size_t i) const {
    return sensor_points_.at(i);
}

int RangeImage::rows() const {
    return params_.rows;
}

int RangeImage::cols() const {
    return params_.cols;
}

// ---- FLIC -----------------------------------------------------------------------------------------------------------

std::vector<int> flicClustering(const RangeImage& image, const std::vector<Eigen::Vector3d>& points,
                                const FlicParams& params) {
    if (points.size() != image.numPoints()) {
        throw std::invalid_argument("flicClustering: points must be the points given to RangeImage::build");
    }
    const int rows = image.rows();
    const int cols = image.cols();
    UnionFind sets(points.size());

    // 1. pixel neighbourhoods: compare each pixel only with the "forward" half of its window (same row: columns to
    //    the right; rows below: all columns of the window), so every pair is checked once. All non-empty pixels in
    //    the window are compared, which bridges empty pixels (no echo, removed by the map) in between.
    for (int row = 0; row < rows; ++row) {
        for (int col = 0; col < cols; ++col) {
            const int a = image.index(row, col);
            if (a < 0) {
                continue; // empty
            }
            for (int d_row = 0; d_row <= params.search_rows; ++d_row) {
                const int other_row = row + d_row;
                if (other_row >= rows) {
                    break;
                }
                const int first_d_col = d_row == 0 ? 1 : -params.search_cols;
                for (int d_col = first_d_col; d_col <= params.search_cols; ++d_col) {
                    const int other_col = wrapColumn(col + d_col, cols, params.wrap_around);
                    if (other_col < 0) {
                        continue;
                    }
                    const int b = image.index(other_row, other_col);
                    if (b >= 0 && b != a &&
                        pixelsConnected(static_cast<std::size_t>(a), static_cast<std::size_t>(b), image, points,
                                        params)) {
                        sets.unite(static_cast<std::size_t>(a), static_cast<std::size_t>(b));
                    }
                }
            }
        }
    }

    // 2. points that share a pixel with a closer point: attach them to it if they are close enough
    for (std::size_t i = 0; i < points.size(); ++i) {
        const int pixel = image.pixelOf(i);
        if (pixel < 0) {
            continue;
        }
        const int owner = image.index(pixel / cols, pixel % cols);
        if (owner >= 0 && static_cast<std::size_t>(owner) != i &&
            pixelsConnected(i, static_cast<std::size_t>(owner), image, points, params)) {
            sets.unite(i, static_cast<std::size_t>(owner));
        }
    }

    // 3. labels: components with at least min_cluster_size points get 1, 2, ... in the order of their first point;
    //    smaller ones and points not in the image stay 0 (noise)
    std::vector<int> labels(points.size(), 0);
    std::vector<int> label_of_root(points.size(), 0);
    int next_label = 1;
    for (std::size_t i = 0; i < points.size(); ++i) {
        if (image.pixelOf(i) < 0) {
            continue;
        }
        const std::size_t root = sets.find(i);
        if (sets.size(root) < params.min_cluster_size) {
            continue;
        }
        if (label_of_root[root] == 0) {
            label_of_root[root] = next_label++;
        }
        labels[i] = label_of_root[root];
    }
    return labels;
}

// ---- helpers --------------------------------------------------------------------------------------------------------

namespace {

UnionFind::UnionFind(std::size_t size) : parent_(size), size_(size, 1) {
    std::iota(parent_.begin(), parent_.end(), std::size_t{0});
}

std::size_t UnionFind::find(std::size_t i) {
    std::size_t root = i;
    while (parent_[root] != root) {
        root = parent_[root];
    }
    while (parent_[i] != root) {  // path compression: point every visited element directly to the root
        const std::size_t next = parent_[i];
        parent_[i] = root;
        i = next;
    }
    return root;
}

void UnionFind::unite(std::size_t a, std::size_t b) {
    a = find(a);
    b = find(b);
    if (a == b) {
        return;
    }
    if (size_[a] < size_[b]) {
        std::swap(a, b);  // the larger set becomes the root: keeps the trees flat
    }
    parent_[b] = a;
    size_[a] += size_[b];
}

std::size_t UnionFind::size(std::size_t i) {
    return size_[find(i)];
}

int wrapColumn(int col, int cols, bool wrap_around) {
    if (col >= 0 && col < cols) {
        return col;
    }
    if (!wrap_around) {
        return -1;
    }
    return ((col % cols) + cols) % cols;
}

bool pixelsConnected(const std::size_t a, const std::size_t b, const RangeImage& image,
                     const std::vector<Eigen::Vector3d>& points, const FlicParams& params) {
    if (params.criterion == FlicCriterion::Euclidean) {
        return (points[a] - points[b]).squaredNorm() < params.distance_threshold * params.distance_threshold;
    }
    // angle criterion in the sensor frame: alpha between the two beams, d1 >= d2 the ranges
    const Eigen::Vector3d p = image.sensorPoint(a).cast<double>();
    const Eigen::Vector3d q = image.sensorPoint(b).cast<double>();
    const double range_p = p.norm();
    const double range_q = q.norm();
    const double d1 = std::max(range_p, range_q);
    const double d2 = std::min(range_p, range_q);
    const double alpha = std::atan2(p.cross(q).norm(), p.dot(q));  // stable also for small angles
    const double beta = std::atan2(d2 * std::sin(alpha), d1 - d2 * std::cos(alpha));
    return beta > params.angle_threshold;
}

}  // namespace

}  // namespace clustering
