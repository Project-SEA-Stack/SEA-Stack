/*********************************************************************
 * @file  vec3.h
 * @brief Three-component vector of plain doubles for the loops over mesh
 *        faces.
 *
 * The submerged-volume and pressure integrals apply a few vector
 * operations to every triangle of a hull mesh at every time step. With
 * Eigen::Vector3d these loops were measured to run an order of magnitude
 * slower than the same formulas on plain doubles (MSVC with AVX2, Eigen 5).
 * They therefore use the type below, which the compiler turns into ordinary
 * scalar arithmetic.
 *
 * Internal to the geometry sources; the public interfaces keep Eigen types.
 *********************************************************************/

#ifndef SEASTACK_HYDRO_GEOMETRY_VEC3_H
#define SEASTACK_HYDRO_GEOMETRY_VEC3_H

#include <Eigen/Dense>

#include <cmath>

namespace seastack::hydro::geometry {

struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

inline Vec3 operator+(const Vec3& a, const Vec3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(const Vec3& a, const Vec3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(double s, const Vec3& a) { return {s * a.x, s * a.y, s * a.z}; }
inline Vec3 operator*(const Vec3& a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline Vec3 operator/(const Vec3& a, double s) { return {a.x / s, a.y / s, a.z / s}; }

inline Vec3& operator+=(Vec3& a, const Vec3& b) {
    a.x += b.x;
    a.y += b.y;
    a.z += b.z;
    return a;
}

inline Vec3& operator-=(Vec3& a, const Vec3& b) {
    a.x -= b.x;
    a.y -= b.y;
    a.z -= b.z;
    return a;
}

inline double Dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

inline Vec3 Cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

inline double Norm(const Vec3& a) { return std::sqrt(Dot(a, a)); }

/// Column j of a 3 x N matrix (one point per column).
inline Vec3 Column(const Eigen::Matrix3Xd& points, Eigen::Index j) {
    return {points(0, j), points(1, j), points(2, j)};
}

inline Vec3 FromEigen(const Eigen::Vector3d& a) { return {a.x(), a.y(), a.z()}; }
inline Eigen::Vector3d ToEigen(const Vec3& a) { return Eigen::Vector3d(a.x, a.y, a.z); }

}  // namespace seastack::hydro::geometry

#endif  // SEASTACK_HYDRO_GEOMETRY_VEC3_H
