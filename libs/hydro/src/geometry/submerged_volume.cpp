/*********************************************************************
 * @file  submerged_volume.cpp
 * @brief MeshSubmergedVolume: divergence theorem with waterplane clipping.
 *
 * Theory (Faltinsen 1990, Ch. 3):
 *   Submerged volume via the divergence theorem. Each triangle (a,b,c)
 *   contributes a signed tetrahedron volume V_tet = a . (b x c) / 6
 *   and centroid moment M_tet = (a+b+c) * V_tet / 4 to the enclosed
 *   region's volume integral.
 *
 *   For the integral to be correct the surface must be closed.
 *   Triangles intersecting the waterplane are clipped, and the
 *   resulting waterplane cap polygon is triangulated to close the
 *   clipped region. This explicit cap ensures the divergence theorem
 *   yields the correct submerged volume.
 *********************************************************************/

#include <seastack/hydro/geometry/submerged_volume.h>

#include "vec3.h"

#include <array>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace seastack::hydro::geometry {

// ═══════════════════════════════════════════════════════════════════════
// Construction + validation
// ═══════════════════════════════════════════════════════════════════════

MeshSubmergedVolume::MeshSubmergedVolume(TriangleMesh mesh)
    : mesh_(std::move(mesh)) {
    auto topo = mesh_.AnalyzeTopology();
    if (!topo.is_closed) {
        std::ostringstream oss;
        oss << "Mesh has " << topo.num_boundary_edges
            << " boundary edges (mean boundary z = "
            << topo.boundary_z_mean << "). "
            << "Nonlinear hydrostatics requires a closed (watertight) mesh. "
            << "If this mesh represents only the wetted surface below the "
            << "waterline, provide a full-hull mesh instead. "
            << "See documentation for mesh requirements.";
        throw std::runtime_error(oss.str());
    }
}

// ═══════════════════════════════════════════════════════════════════════
// Signed tetrahedron primitives
// ═══════════════════════════════════════════════════════════════════════

namespace {

constexpr double kVolumeEpsilon = 1.0e-15;

// Points are Vec3 (plain doubles, see vec3.h) in the loop over the faces.

// Signed volume of the tetrahedron formed by triangle (a,b,c) and the origin.
inline double SignedTetVolume(const Vec3& a, const Vec3& b, const Vec3& c) {
    return Dot(a, Cross(b, c)) / 6.0;
}

// Accumulate a triangle's contribution to volume and first moment.
inline void AccumulateTriangle(const Vec3& a, const Vec3& b, const Vec3& c, double& volume, Vec3& moment) {
    const double v = SignedTetVolume(a, b, c);
    volume += v;
    // Centroid of the tetrahedron (origin, a, b, c) is (a+b+c)/4
    moment += v * (a + b + c) / 4.0;
}

// Linearly interpolate between two points at a given z-level.
inline Vec3 LerpAtZ(const Vec3& below, const Vec3& above, double z) {
    const double t = (z - below.z) / (above.z - below.z);
    return below + t * (above - below);
}

}  // namespace

// ═══════════════════════════════════════════════════════════════════════
// Compute submerged volume
// ═══════════════════════════════════════════════════════════════════════

SubmergedVolumeResult MeshSubmergedVolume::Compute(
    const Eigen::Affine3d& body_to_world,
    double waterplane_z) const {

    const int nf = mesh_.num_faces();

    // Transform all vertices to world frame, one vertex per column
    Eigen::Matrix3Xd world_verts;
    mesh_.TransformVertices(body_to_world, world_verts);

    double total_volume = 0.0;
    Vec3 total_moment;

    // Collect waterplane intersection edges for cap polygon
    std::vector<std::pair<Vec3, Vec3>> cap_edges;
    cap_edges.reserve(256);

    for (int f = 0; f < nf; ++f) {
        const Vec3 v0 = Column(world_verts, mesh_.faces(f, 0));
        const Vec3 v1 = Column(world_verts, mesh_.faces(f, 1));
        const Vec3 v2 = Column(world_verts, mesh_.faces(f, 2));

        const bool b0 = v0.z <= waterplane_z;
        const bool b1 = v1.z <= waterplane_z;
        const bool b2 = v2.z <= waterplane_z;

        const int below_count = static_cast<int>(b0) + static_cast<int>(b1) + static_cast<int>(b2);

        if (below_count == 0) {
            // Entirely above waterplane -- skip
            continue;
        }

        if (below_count == 3) {
            // Entirely below waterplane -- accumulate full triangle
            AccumulateTriangle(v0, v1, v2, total_volume, total_moment);
            continue;
        }

        // Mixed: clip triangle against waterplane z = waterplane_z
        // Separate vertices into below/above sets while preserving winding order.
        // We iterate the three edges; when an edge crosses the waterplane,
        // we compute the intersection point.

        const Vec3* verts[3] = {&v0, &v1, &v2};
        const bool below[3] = {b0, b1, b2};

        std::array<Vec3, 4> submerged_poly;  // a clipped triangle has at most 4 submerged points
        int poly_size = 0;
        // Waterline segment of this face, taken in the face's own winding
        // order: it runs from the point where the boundary leaves the water
        // (below -> above) to the point where it re-enters (above -> below).
        // The order must not depend on which vertex happens to be first.
        Vec3 clip_exit, clip_entry;
        bool has_exit = false;
        bool has_entry = false;

        for (int e = 0; e < 3; ++e) {
            int next = (e + 1) % 3;
            const Vec3& va = *verts[e];
            const Vec3& vb = *verts[next];

            if (below[e]) {
                submerged_poly[poly_size++] = va;
            }

            // Check if edge crosses waterplane
            if (below[e] != below[next]) {
                const Vec3& lo = below[e] ? va : vb;
                const Vec3& hi = below[e] ? vb : va;
                const Vec3 ip = LerpAtZ(lo, hi, waterplane_z);
                submerged_poly[poly_size++] = ip;

                if (below[e]) {
                    clip_exit = ip;
                    has_exit = true;
                } else {
                    clip_entry = ip;
                    has_entry = true;
                }
            }
        }

        // Fan-triangulate the submerged polygon and accumulate
        for (int i = 1; i + 1 < poly_size; ++i) {
            AccumulateTriangle(submerged_poly[0], submerged_poly[i],
                               submerged_poly[i + 1],
                               total_volume, total_moment);
        }

        // Record the waterplane clipping edge (for cap polygon)
        if (has_exit && has_entry) {
            cap_edges.emplace_back(clip_exit, clip_entry);
        }
    }

    // Close the submerged region with waterplane cap triangles.
    // The cap is a planar polygon at z = waterplane_z formed by the clipping
    // edges. We fan-triangulate from the centroid of all clipping points.
    if (!cap_edges.empty()) {
        Vec3 cap_centroid;
        int cap_point_count = 0;
        for (const auto& [a, b] : cap_edges) {
            cap_centroid += a + b;
            cap_point_count += 2;
        }
        cap_centroid = cap_centroid / static_cast<double>(cap_point_count);
        cap_centroid.z = waterplane_z;

        // Each clipping edge forms a cap triangle with the centroid.
        // Winding: cap normal should point upward (+z) to close the volume
        // from below. The clipping edges come from the hull surface where
        // the below-to-above crossing direction is consistent, so we use
        // (centroid, b, a) ordering to get outward (+z) cap normals.
        for (const auto& [a, b] : cap_edges) {
            AccumulateTriangle(cap_centroid, b, a, total_volume, total_moment);
        }
    }

    SubmergedVolumeResult result;
    if (std::abs(total_volume) < kVolumeEpsilon) {
        result.volume = 0.0;
        result.centroid = Eigen::Vector3d::Zero();
    } else {
        result.volume = total_volume;
        result.centroid = ToEigen(total_moment / total_volume);
    }

    return result;
}

}  // namespace seastack::hydro::geometry
