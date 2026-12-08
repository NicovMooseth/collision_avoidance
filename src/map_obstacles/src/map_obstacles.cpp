// Implementation of the offline map obstacles: CSV loading and the closed-shape check.
#include "map_obstacles/map_obstacles.hpp"

#include <Eigen/Geometry>
#include <Eigen/LU>

#include <utility>
#include <set>
#include <algorithm>
#include <limits>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace map_obstacles {

MapObstacles loadMapObstacles(const std::string& path, const double horizontal_tol_deg) {
    std::ifstream file(path);
    if (!file) {
        throw std::runtime_error("cannot open map obstacles file " + path);
    }
    std::string line;
    if (!std::getline(file, line) || line.rfind("nx,ny,nz,offset,obstacle", 0) != 0) {
        throw std::runtime_error(path + ":1: expected the header nx,ny,nz,offset,obstacle");
    }

    MapObstacles map_obstacles;
    std::unordered_map<int, std::size_t> index_of_id;  // obstacle ID -> index in map_obstacles.map_obstacle
    for (int row = 2; std::getline(file, line); ++row) {
        const std::size_t first = line.find_first_not_of(" \t\r");
        if (first == std::string::npos || line[first] == '#') {
            continue;
        }
        std::istringstream fields(line);
        double value[4];
        int id;
        char c[4];
        if (!(fields >> value[0] >> c[0] >> value[1] >> c[1] >> value[2] >> c[2] >> value[3] >> c[3] >> id) ||
            c[0] != ',' || c[1] != ',' || c[2] != ',' || c[3] != ',' ||
            (fields >> std::ws, !fields.eof())) {
            throw std::runtime_error(path + ":" + std::to_string(row) +
                                     ": expected 4 numbers + 1 integer nx,ny,nz,offset,obstacle");
        }
        const Eigen::Vector3d normal(value[0], value[1], value[2]);
        const double length = normal.norm();
        if (length < 1e-9) {
            throw std::runtime_error(path + ":" + std::to_string(row) + ": the normal is zero");
        }

        const auto [entry, is_new] = index_of_id.try_emplace(id, map_obstacles.map_obstacle.size());
        if (is_new) {
            map_obstacles.map_obstacle.push_back({id, {}});
        }
        map_obstacles.map_obstacle[entry->second].planes.push_back({normal / length, value[3] / length});
    }

    const std::vector<int> removed = obstacleFeasibilityCheck(map_obstacles, horizontal_tol_deg);
    if (!removed.empty()) {
        std::cerr << path << ": " << removed.size() << " obstacle(s) are not closed and were removed, IDs:";
        for (const int id : removed) {
            std::cerr << ' ' << id;
        }
        std::cerr << '\n';
    }
    return map_obstacles;
}

bool isClosedObstacle(const MapObstacle& obstacle, const double horizontal_tol_deg) {
    const double tol = horizontal_tol_deg * M_PI / 180.0;
    const double cos_tol = std::cos(tol);
    bool has_top = false;
    bool has_bottom = false;
    std::vector<double> side_angles;  // direction of each side normal seen from above [rad]
    for (const HalfPlane& hp : obstacle.planes) {
        const Eigen::Vector3d& n = hp.normal;  // unit length, out of the obstacle
        if (n.z() >= cos_tol) {
            has_top = true;
        } else if (n.z() <= -cos_tol) {
            has_bottom = true;
        } else {
            side_angles.push_back(std::atan2(n.y(), n.x()));  // horizontal part >= sin(tol) > 0
        }
    }
    if (!has_top || !has_bottom || side_angles.size() < 3) {
        return false;
    }

    // closed from the side iff the side normals surround the obstacle: no angular gap of 180 deg or more between
    // neighbouring directions (otherwise the obstacle is open towards the middle of that gap). This also needs at
    // least 3 non-parallel sides.
    std::sort(side_angles.begin(), side_angles.end());
    double max_gap = side_angles.front() + 2.0 * M_PI - side_angles.back();  // wrap-around gap
    for (std::size_t i = 1; i < side_angles.size(); ++i) {
        max_gap = std::max(max_gap, side_angles[i] - side_angles[i - 1]);
    }
    return max_gap < M_PI - tol;
}

std::vector<int> obstacleFeasibilityCheck(MapObstacles& map_obstacles, const double horizontal_tol_deg) {
    std::vector<int> removed;
    auto& obstacles = map_obstacles.map_obstacle;
    obstacles.erase(std::remove_if(obstacles.begin(), obstacles.end(),
                                   [&](const MapObstacle& obs) {
                                       if (isClosedObstacle(obs, horizontal_tol_deg)) {
                                           return false;
                                       }
                                       removed.push_back(obs.id);
                                       return true;
                                   }),
                    obstacles.end());
    return removed;
}

int addBevelPlanes(MapObstacle& obstacle, const double max_gap_deg, const double horizontal_tol_deg) {
    if (max_gap_deg <= 0.0) {
        return 0;
    }
    const double cos_tol = std::cos(horizontal_tol_deg * M_PI / 180.0);
    std::vector<double> side_angles;  // direction of each side normal seen from above [rad]
    for (const HalfPlane& hp : obstacle.planes) {
        if (std::abs(hp.normal.z()) < cos_tol) {
            side_angles.push_back(std::atan2(hp.normal.y(), hp.normal.x()));
        }
    }
    if (side_angles.size() < 2) {
        return 0;
    }
    const std::vector<Eigen::Vector3d> corners = polytopeMesh(obstacle.planes).vertices;
    if (corners.empty()) {
        return 0;
    }

    const double max_gap = max_gap_deg * M_PI / 180.0;
    const double tol = M_PI / 180.0;  // a gap of exactly max_gap (box: 90 deg) is not split
    std::sort(side_angles.begin(), side_angles.end());
    std::vector<HalfPlane> added;
    for (std::size_t i = 0; i < side_angles.size(); ++i) {
        const double start = side_angles[i];
        const double end = i + 1 < side_angles.size() ? side_angles[i + 1] : side_angles.front() + 2.0 * M_PI;
        const double gap = end - start;
        if (gap <= max_gap + tol) {
            continue;
        }
        const int pieces = static_cast<int>(std::ceil(gap / max_gap));
        for (int k = 1; k < pieces; ++k) {
            const double angle = start + gap * k / pieces;
            const Eigen::Vector3d u(std::cos(angle), std::sin(angle), 0.0);
            double support = -std::numeric_limits<double>::infinity();  // max over the corners of u . corner
            for (const Eigen::Vector3d& c : corners) {
                support = std::max(support, u.dot(c));
            }
            added.push_back(HalfPlane{u, -support});  // free side u . p - support >= 0
        }
    }
    obstacle.planes.insert(obstacle.planes.end(), added.begin(), added.end());
    return static_cast<int>(added.size());
}

PolytopeMesh polytopeMesh(const std::vector<HalfPlane>& planes, const double eps) {
    PolytopeMesh mesh;
    const std::size_t m = planes.size();
    if (m < 4) {
        return mesh;  // fewer than 4 planes cannot enclose a volume
    }
    auto inside = [&](const Eigen::Vector3d& p) {
        for (const HalfPlane& plane : planes) {
            if (plane.normal.dot(p) + plane.offset > eps) {
                return false;
            }
        }
        return true;
    };

    // 1. corners: intersection of three planes (n_i . p = -offset_i), kept if inside all planes; duplicates merged
    for (std::size_t i = 0; i < m; ++i) {
        for (std::size_t j = i + 1; j < m; ++j) {
            for (std::size_t k = j + 1; k < m; ++k) {
                Eigen::Matrix3d A;
                A.row(0) = planes[i].normal.transpose();
                A.row(1) = planes[j].normal.transpose();
                A.row(2) = planes[k].normal.transpose();
                if (std::abs(A.determinant()) < 1e-9) {
                    continue;  // two of the planes are parallel (or the three share a line)
                }
                const Eigen::Vector3d p =
                    A.partialPivLu().solve(Eigen::Vector3d(-planes[i].offset, -planes[j].offset, -planes[k].offset));
                if (!inside(p)) {
                    continue;
                }
                const bool known = std::any_of(mesh.vertices.begin(), mesh.vertices.end(),
                                               [&](const Eigen::Vector3d& v) { return (v - p).norm() < 1e3 * eps; });
                if (!known) {
                    mesh.vertices.push_back(p);
                }
            }
        }
    }
    if (mesh.vertices.size() < 4) {
        mesh.vertices.clear();
        return mesh;
    }

    // 2. faces: corners on each plane, sorted by angle around their center, as a triangle fan (outward winding)
    std::set<std::pair<int, int>> edges;
    for (const HalfPlane& plane : planes) {
        std::vector<int> face;
        Eigen::Vector3d center = Eigen::Vector3d::Zero();
        for (int v = 0; v < static_cast<int>(mesh.vertices.size()); ++v) {
            if (std::abs(plane.normal.dot(mesh.vertices[v]) + plane.offset) < 1e3 * eps) {
                face.push_back(v);
                center += mesh.vertices[v];
            }
        }
        if (face.size() < 3) {
            continue;  // the plane only touches the obstacle in an edge or a corner (redundant plane)
        }
        center /= static_cast<double>(face.size());
        // in-plane basis: u perpendicular to the normal, w = n x u (counter-clockwise seen from outside)
        Eigen::Vector3d u = plane.normal.unitOrthogonal();
        const Eigen::Vector3d w = plane.normal.cross(u);
        std::sort(face.begin(), face.end(), [&](int a, int b) {
            const Eigen::Vector3d da = mesh.vertices[a] - center, db = mesh.vertices[b] - center;
            return std::atan2(w.dot(da), u.dot(da)) < std::atan2(w.dot(db), u.dot(db));
        });
        for (std::size_t t = 1; t + 1 < face.size(); ++t) {
            mesh.triangles.push_back({face[0], face[t], face[t + 1]});
        }
        for (std::size_t t = 0; t < face.size(); ++t) {
            const int a = face[t], b = face[(t + 1) % face.size()];
            edges.emplace(std::min(a, b), std::max(a, b));
        }
    }
    for (const auto& [a, b] : edges) {
        mesh.edges.push_back({a, b});
    }
    return mesh;
}

}  // namespace map_obstacles
