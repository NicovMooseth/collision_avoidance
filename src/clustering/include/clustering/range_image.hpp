// FLIC: Fast LiDAR Image Clustering. A scan of a rotating multi-beam LiDAR (Hesai JT128: 128 rings, 0.8 deg azimuth
// steps, 10 Hz) is stored as a range image, row = ring, column = azimuth bin. Clusters are the connected components
// of that image: two neighbouring pixels belong to the same cluster if their points are closer than a distance
// threshold in 3D. Empty pixels (no return, removed by the map) are bridged by looking a few pixels further.
// The labels follow the convention of dbscan_fast (0 = noise, 1, 2, ... = cluster), so splitClusters and the tracking
// work unchanged.
// Plain C++ / Eigen only.
#pragma once

#include <Eigen/Core>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace clustering {

/// Layout of the range image. Defaults: Hesai JT128 as recorded in the bags (128 rings x 450 columns of 0.8 deg).
struct RangeImageParams {
    int rows = 128;                       ///< number of rings (row = ring) [-]
    int cols = 450;                       ///< number of azimuth bins over 360 deg (column width 360 / cols deg) [-]
    double min_range = 0.3;               ///< points closer to the sensor are not entered (no-echo points at 0) [m]
    double max_range = 30.0;              ///< points farther away are not entered [m]
};

/// When two neighbouring pixels belong to the same cluster.
enum class FlicCriterion {
    /// their points are closer than distance_threshold (3D distance)
    Euclidean,
    /// the angle beta between the line from the farther to the nearer point and the farther beam is larger than
    /// angle_threshold (Bogoslavskyi & Stachniss 2016). With alpha the angle between the two beams and d1 >= d2 the
    /// ranges: beta = atan2(d2 sin(alpha), d1 - d2 cos(alpha)). Small beta = depth jump (different objects), large
    /// beta = same surface. Independent of the range, so far (sparse) objects do not fall apart.
    Angle,
};

/// Parameters of the FLIC clustering.
struct FlicParams {
    FlicCriterion criterion = FlicCriterion::Euclidean;  ///< which test connects two neighbouring pixels
    double distance_threshold = 0.3;      ///< Euclidean: connected if the points are closer [m]
    double angle_threshold = 0.1745;      ///< Angle: connected if beta is larger [rad] (default 10 deg)
    int search_cols = 2;                  ///< horizontal neighbours checked on each side (bridges empty columns) [-]
    int search_rows = 1;                  ///< vertical neighbours checked above / below (bridges empty rings) [-]
    std::size_t min_cluster_size = 15;    ///< smaller components are labelled noise (0) [-]
    bool wrap_around = true;              ///< column 0 and column cols - 1 are neighbours (360 deg scan) [-]
};

/// Range image of one scan: for every pixel the index of its point (or -1 if empty) and its range.
class RangeImage {
public:
    explicit RangeImage(const RangeImageParams& params);

    /// @brief Fill the image from one scan. A pixel keeps the closest point that falls into it; the other points of
    ///        that pixel remember it (pixelOf), so the clustering can still attach them.
    ///        Points with a ring >= rows or a range outside [min_range, max_range] are not entered.
    /// @param sensor_points points of the scan in the sensor frame (the azimuth is taken from x / y)
    /// @param rings ring of each point (row of the image), same size as sensor_points
    /// @param valid optional, same size: false = do not enter this point (e.g. removed by the offline map);
    ///              the point indices stay those of sensor_points
    /// @throws std::invalid_argument if rings or valid do not have the size of sensor_points
    void build(const std::vector<Eigen::Vector3f>& sensor_points, const std::vector<std::uint16_t>& rings,
               const std::vector<bool>* valid = nullptr);

    /// @brief Remove all points (every pixel empty), keep the layout.
    void clear();

    /// @brief Column of a point in the sensor frame (azimuth bin), in [0, cols).
    int column(const Eigen::Vector3f& sensor_point) const;

    /// @brief Index of the point in pixel (row, col) into the points given to build(), -1 if empty.
    int index(int row, int col) const;

    /// @brief Range of the point in pixel (row, col) [m], 0 if empty.
    float range(int row, int col) const;

    /// @brief Pixel (row * cols + col) that point i fell into, -1 if it was not entered. Several points can share a
    ///        pixel; index() returns the closest of them.
    int pixelOf(std::size_t i) const;

    /// @brief Number of points given to the last build() (entered or not).
    std::size_t numPoints() const;

    /// @brief Point i of the last build() in the sensor frame (the beam direction for the angle criterion).
    const Eigen::Vector3f& sensorPoint(std::size_t i) const;

    int rows() const;
    int cols() const;

private:
    RangeImageParams params_;
    std::vector<int> index_;    ///< row-major, rows * cols, -1 = empty
    std::vector<float> range_;  ///< row-major, rows * cols, 0 = empty
    std::vector<int> pixel_of_point_;  ///< per point of the last build(): its pixel, -1 = not entered
    std::vector<Eigen::Vector3f> sensor_points_;  ///< copy of the points of the last build(), sensor frame
};

/// @brief FLIC: connected components of the range image.
///        Every non-empty pixel is connected to the non-empty pixels within search_rows / search_cols of it that pass
///        params.criterion (Euclidean distance or angle, union-find). Points that lost their pixel to a closer point
///        join it if they pass the same test. Components with fewer than min_cluster_size
///        points become noise. Labels are numbered in the order of the first point of each cluster.
/// @param image range image of the scan (RangeImage::build)
/// @param points the same points as in build() (same indices), in any frame: the Euclidean test only uses distances
///               (world-frame points work as well), the angle test uses the sensor-frame points kept by the image
/// @return label of each point: 0 = noise or not in the image, 1, 2, ... = cluster (as dbscan_fast)
/// @throws std::invalid_argument if points does not have the size of the points given to image.build()
std::vector<int> flicClustering(const RangeImage& image, const std::vector<Eigen::Vector3d>& points,
                                const FlicParams& params);

// TODO(integration):
//  - cloudToPoints drops the ring field: keep it (one ring per point) for build().
//  - removeKnownPoints erases points, which breaks the indexing: use a mask (valid in build()) instead.
//  - scan accumulation (accumulation.num_scans > 1) does not fit a single range image: one image per scan, or
//    FLIC only on the current scan.

}  // namespace clustering
