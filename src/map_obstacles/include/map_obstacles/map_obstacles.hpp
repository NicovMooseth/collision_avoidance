// Obstacles of the offline map: convex polytopes given by half-planes, loaded from a CSV file.
// Shared by every package that needs the map (cbf_safety_filter: collision checks, clustering: removal of known
// points), so that none of them depends on another.
// Plain C++ / Eigen only — no ROS includes (convention rule 1).
//
// Convention (HalfPlane, half_plane.hpp): the unit normal points out of the obstacle towards free space, the free
// side of a plane is normal.dot(p) + offset >= 0, and p is inside the obstacle iff normal.dot(p) + offset < 0 for
// all its planes. Map / world frame.
#pragma once

#include "map_obstacles/half_plane.hpp"

#include <Eigen/Core>

#include <array>
#include <string>
#include <vector>

namespace map_obstacles {

/// @brief Convex obstacle of the offline map: the intersection of the obstacle sides of its half-planes.
struct MapObstacle {
    int id;                         ///< obstacle column of the CSV
    std::vector<HalfPlane> planes;  ///< unit normals, out of the obstacle
};

struct MapObstacles {
    std::vector<MapObstacle> map_obstacle;
};

/// @brief Read the obstacles of the offline map from a CSV file: header line "nx,ny,nz,offset,obstacle", then one
///        half-plane per row, obstacle = integer ID of the convex obstacle the plane belongs to. The normal is
///        scaled to unit length (offset with it). Rows of one obstacle need not be contiguous; obstacles are
///        returned in the order their ID first appears. Empty lines and lines starting with '#' are skipped.
///        Obstacles that are not closed (isClosedObstacle) are removed, with a warning listing their IDs on
///        std::cerr.
/// @param path CSV file
/// @param horizontal_tol_deg [deg] passed to isClosedObstacle
/// @throws std::runtime_error if the file cannot be opened, the header is wrong or a row is not 4 numbers +
///         1 integer / has a zero normal
MapObstacles loadMapObstacles(const std::string& path, double horizontal_tol_deg = 5.0);

/// @brief Is the obstacle a closed (bounded) shape?
///        Needs a top plane (normal within horizontal_tol_deg of +z), a bottom plane (within horizontal_tol_deg of
///        -z) and side planes (all others, sloped ones included) whose normals, seen from above, surround the
///        obstacle: no gap of 180 deg - horizontal_tol_deg or more between neighbouring directions. That implies at
///        least 3 non-parallel sides (3 sides facing 0, 30 and 60 deg are not enough: open towards 210 deg).
///        Only the normals are checked, not whether the planes enclose a non-empty region.
/// @param obstacle normals of unit length, out of the obstacle
/// @param horizontal_tol_deg [deg] max angle of a top / bottom normal from vertical
bool isClosedObstacle(const MapObstacle& obstacle, double horizontal_tol_deg = 5.0);

/// Surface of a convex obstacle, e.g. for drawing it (RViz).
struct PolytopeMesh {
    std::vector<Eigen::Vector3d> vertices;      ///< corners, map frame
    std::vector<std::array<int, 3>> triangles;  ///< indices into vertices, counter-clockwise seen from outside
    std::vector<std::array<int, 2>> edges;      ///< indices into vertices, each edge once
};

/// @brief Corners, faces (as triangles) and edges of the convex obstacle given by its half-planes.
///        Corners: intersection points of three planes that lie inside all other planes. Faces: per plane its
///        corners, sorted by angle around their center (a convex polygon), as a triangle fan.
///        An empty or unbounded region gives an empty mesh. Meant to run once per map (a few hundred 3x3 systems
///        per obstacle with ~15 planes).
/// @param planes unit normals out of the obstacle (HalfPlane convention)
/// @param eps [m] tolerance for "on the plane" / "inside"
PolytopeMesh polytopeMesh(const std::vector<HalfPlane>& planes, double eps = 1e-6);

/// @brief Add redundant side planes ("bevel planes") to a convex obstacle, so that the plane distance
///        max_i (n_i . p + offset_i) is closer to the true distance next to sharp vertical edges. The shape of the
///        obstacle does not change: every new plane is a supporting plane (it touches the obstacle in an edge or a
///        corner).
///
///        Beyond a sharp edge the plane distance is far too small: next to the tip of a narrow wedge whose sides are
///        12 deg apart it grows only by about 0.2 m per metre, so a drone 3 m away looks 0.5 m away. Seen from above,
///        the side normals (sloped ones included, top and bottom excluded) are sorted by direction; every gap between
///        neighbouring directions larger than max_gap_deg (+ 1 deg tolerance, so a box with 90 deg is unchanged at
///        90) is split evenly by ceil(gap / max_gap_deg) - 1 new horizontal normals u, each with the offset of a
///        supporting plane, -max over the corners of u . corner (corners from polytopeMesh). In the gap's direction
///        the plane distance is then at least cos(max_gap_deg / 2) x the true horizontal distance.
///        More planes per obstacle: for the LSE barrier of the CBF the shift log(m) / k grows a little.
/// @param[in,out] obstacle closed obstacle (isClosedObstacle); obstacles without corners are left unchanged
/// @param max_gap_deg [deg] largest allowed gap between neighbouring side normals, > 0
/// @param horizontal_tol_deg [deg] normals within this of +-z are top / bottom planes (not sides)
/// @return number of planes added
int addBevelPlanes(MapObstacle& obstacle, double max_gap_deg, double horizontal_tol_deg = 5.0);

/// @brief Remove the obstacles that are not closed (isClosedObstacle) from map_obstacles (in place).
/// @return IDs of the removed obstacles, in their original order
std::vector<int> obstacleFeasibilityCheck(MapObstacles& map_obstacles, double horizontal_tol_deg = 5.0);

}  // namespace map_obstacles
