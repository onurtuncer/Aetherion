// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

// -----------------------------------------------------------------------------
// ADR-0002 acceptance tests: invariants of the frame conventions, stated once and
// checked against independent references rather than against the implementation's
// own formulas.
//
//   * rotation composition, inverse and norm preservation (R_AC = R_AB R_BC)
//   * the NED basis is right handed and R_IN has the documented columns
//   * quaternion q and -q describe the same rotation, at every public boundary
//   * longitude wrapping and the poles, within the declared domain
//   * velocity across the rotating Earth, against a finite-difference reference,
//     including a stationary Earth-fixed point
//
// These tests do not change any behaviour; they pin what ADR-0002 already says.
// -----------------------------------------------------------------------------

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cmath>
#include <numbers>

#include <Aetherion/Coordinate/InertialToLocal.h>
#include <Aetherion/Coordinate/LocalToInertial.h>
#include <Aetherion/Environment/WGS84.h>

namespace C = Aetherion::Coordinate;
using C::Mat3;
using C::Quat;
using C::Vec3;
using Catch::Approx;

namespace {

    constexpr double kPi = std::numbers::pi_v<double>;
    constexpr double kOmegaE = Aetherion::Environment::WGS84::kRotationRate_rad_s;

    using V = Vec3<double>;

    V cross(const V& a, const V& b)
    {
        return { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] };
    }
    double dot(const V& a, const V& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
    double norm(const V& a) { return std::sqrt(dot(a, a)); }
    V sub(const V& a, const V& b) { return { a[0] - b[0], a[1] - b[1], a[2] - b[2] }; }
    V add(const V& a, const V& b) { return { a[0] + b[0], a[1] + b[1], a[2] + b[2] }; }
    V scale(const V& a, double s) { return { a[0] * s, a[1] * s, a[2] * s }; }

    // Row-major 3x3 helpers.
    V mul(const Mat3<double>& R, const V& v)
    {
        return { R[0] * v[0] + R[1] * v[1] + R[2] * v[2],
            R[3] * v[0] + R[4] * v[1] + R[5] * v[2],
            R[6] * v[0] + R[7] * v[1] + R[8] * v[2] };
    }
    Mat3<double> mul(const Mat3<double>& A, const Mat3<double>& B)
    {
        Mat3<double> C_{};
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                for (int k = 0; k < 3; ++k) C_[3 * r + c] += A[3 * r + k] * B[3 * k + c];
        return C_;
    }
    Mat3<double> transpose(const Mat3<double>& A)
    {
        return { A[0], A[3], A[6], A[1], A[4], A[7], A[2], A[5], A[8] };
    }
    double det(const Mat3<double>& A)
    {
        return A[0] * (A[4] * A[8] - A[5] * A[7]) - A[1] * (A[3] * A[8] - A[5] * A[6]) +
               A[2] * (A[3] * A[7] - A[4] * A[6]);
    }
    void requireIdentity(const Mat3<double>& A, double tol)
    {
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c) REQUIRE(A[3 * r + c] == Approx(r == c ? 1.0 : 0.0).margin(tol));
    }
    void requireNear(const V& a, const V& b, double tol)
    {
        for (int i = 0; i < 3; ++i) REQUIRE(a[i] == Approx(b[i]).margin(tol));
    }

    // Reference rotation about +Z by angle t, as a matrix (the passive ECEF->ECI map is R3(-theta)).
    Mat3<double> R3(double t)
    {
        const double c = std::cos(t), s = std::sin(t);
        return { c, -s, 0, s, c, 0, 0, 0, 1 };
    }

    // Reference geodetic NED basis in ECEF, written from the textbook definition
    // (north, east, down), independent of the library's own N/E/D expressions.
    struct Basis
    {
        V N, E, D;
    };
    Basis nedBasisECEF(double lat, double lon)
    {
        const V up{ std::cos(lat) * std::cos(lon), std::cos(lat) * std::sin(lon), std::sin(lat) };
        const V east{ -std::sin(lon), std::cos(lon), 0.0 };
        const V north = cross(up, east);
        return { north, east, scale(up, -1.0) };
    }

    const std::array<double, 7> kLats{ -1.2, -0.7, -0.1, 0.0, 0.3, 0.9, 1.4 };
    const std::array<double, 6> kLons{ -3.0, -1.5, -0.2, 0.4, 2.0, 3.1 };

} // namespace

// -----------------------------------------------------------------------------
// 1. Rotation composition, inverse and norm
// -----------------------------------------------------------------------------
TEST_CASE("Frames - ECEF<->ECI composes, inverts and preserves norm", "[adr0002][frames]")
{
    const V v{ 1234.5, -987.6, 4321.0 };
    for (double a : { -2.5, -0.3, 0.0, 0.7, 3.0 })
        for (double b : { -1.1, 0.2, 2.4 })
        {
            // R(a+b) = R(a) R(b): epoch changes add.
            requireNear(C::ECEFToECI(v, a + b), C::ECEFToECI(C::ECEFToECI(v, b), a), 1e-9);
            // Inverse.
            requireNear(C::ECIToECEF(C::ECEFToECI(v, a), a), v, 1e-9);
            // A rotation preserves length.
            REQUIRE(norm(C::ECEFToECI(v, a)) == Approx(norm(v)).epsilon(1e-14));
            // The Z axis is the rotation axis.
            REQUIRE(C::ECEFToECI(V{ 0, 0, 1 }, a)[2] == Approx(1.0));
        }
    // A full turn is the identity.
    requireNear(C::ECEFToECI(v, 2.0 * kPi), v, 1e-9);
    // ECEFToECI(theta) is R3(+theta) on components, ECIToECEF is its transpose.
    requireNear(C::ECEFToECI(v, 0.8), mul(R3(0.8), v), 1e-9);
    requireNear(C::ECIToECEF(v, 0.8), mul(transpose(R3(0.8)), v), 1e-9);
}

// -----------------------------------------------------------------------------
// 2. NED basis: right handed, orthonormal, documented columns of R_IN
// -----------------------------------------------------------------------------
TEST_CASE("Frames - NED basis is right handed and R_IN has the documented columns", "[adr0002][frames][ned]")
{
    for (double lat : kLats)
        for (double lon : kLons)
            for (double theta : { 0.0, 0.9, -2.2 })
            {
                const Basis b = nedBasisECEF(lat, lon);

                // Library NED<->ECEF agrees with the textbook basis for the three unit vectors.
                requireNear(C::NEDToECEF(V{ 1, 0, 0 }, lat, lon), b.N, 1e-12);
                requireNear(C::NEDToECEF(V{ 0, 1, 0 }, lat, lon), b.E, 1e-12);
                requireNear(C::NEDToECEF(V{ 0, 0, 1 }, lat, lon), b.D, 1e-12);

                // Right handed: N x E = D.
                requireNear(cross(b.N, b.E), b.D, 1e-12);

                // R_IN: v_eci = R_IN v_ned, columns are N, E, D in ECI, rotation (det +1).
                const Mat3<double> R_IN = C::NEDToInertialRotationMatrix(lat, lon, theta);
                REQUIRE(det(R_IN) == Approx(1.0).epsilon(1e-12));
                requireIdentity(mul(transpose(R_IN), R_IN), 1e-12);
                requireNear(mul(R_IN, V{ 1, 0, 0 }), C::ECEFToECI(b.N, theta), 1e-12);
                requireNear(mul(R_IN, V{ 0, 1, 0 }), C::ECEFToECI(b.E, theta), 1e-12);
                requireNear(mul(R_IN, V{ 0, 0, 1 }), C::ECEFToECI(b.D, theta), 1e-12);

                // Composition R_IN = R_IE R_EN, with R_EN assembled from the reference basis.
                const Mat3<double> R_EN{ b.N[0], b.E[0], b.D[0], b.N[1], b.E[1], b.D[1], b.N[2], b.E[2], b.D[2] };
                const Mat3<double> R_IN_ref = mul(R3(theta), R_EN);
                for (int i = 0; i < 9; ++i) REQUIRE(R_IN[i] == Approx(R_IN_ref[i]).margin(1e-12));

                // ECIToNED is the transpose of R_IN (free-vector, no origin shift).
                const V w{ 3.0, -4.0, 12.0 };
                requireNear(C::ECIToNED(w, lat, lon, theta), mul(transpose(R_IN), w), 1e-12);
            }
}

// -----------------------------------------------------------------------------
// 3. Quaternion sign equivalence and ordering ([w, x, y, z], body -> ECI)
// -----------------------------------------------------------------------------
TEST_CASE("Frames - q and -q are the same rotation at every public boundary", "[adr0002][frames][quaternion]")
{
    // 90 degrees about +Z: x_B -> y_I, y_B -> -x_I. Coefficient order is [w, x, y, z].
    const double h = std::sqrt(0.5);
    const Quat<double> qz{ h, 0.0, 0.0, h };
    const Mat3<double> Rz = C::detail::QuaternionToRotationMatrix(qz);
    requireNear(mul(Rz, V{ 1, 0, 0 }), V{ 0, 1, 0 }, 1e-12);
    requireNear(mul(Rz, V{ 0, 1, 0 }), V{ -1, 0, 0 }, 1e-12);
    requireNear(mul(Rz, V{ 0, 0, 1 }), V{ 0, 0, 1 }, 1e-12);

    const std::array<Quat<double>, 3> qs{ Quat<double>{ 0.5, 0.5, 0.5, 0.5 },
        Quat<double>{ 0.9, -0.1, 0.3, 0.1 },
        Quat<double>{ 0.0, 0.6, 0.0, 0.8 } };
    for (auto q : qs)
    {
        const double n = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
        for (auto& c : q) c /= n;
        Quat<double> m{ -q[0], -q[1], -q[2], -q[3] };

        // Matrix is identical for q and -q, and is a proper rotation.
        const Mat3<double> Rp = C::detail::QuaternionToRotationMatrix(q);
        const Mat3<double> Rm = C::detail::QuaternionToRotationMatrix(m);
        for (int i = 0; i < 9; ++i) REQUIRE(Rp[i] == Approx(Rm[i]).margin(1e-14));
        REQUIRE(det(Rp) == Approx(1.0).epsilon(1e-12));
        requireIdentity(mul(transpose(Rp), Rp), 1e-12);

        // Matrix -> quaternion returns q or -q, never anything else.
        const V cx{ Rp[0], Rp[3], Rp[6] }, cy{ Rp[1], Rp[4], Rp[7] }, cz{ Rp[2], Rp[5], Rp[8] };
        const Quat<double> back = C::detail::RotationMatrixToQuaternion(cx, cy, cz);
        const double same = std::abs(back[0] - q[0]) + std::abs(back[1] - q[1]) + std::abs(back[2] - q[2]) +
                            std::abs(back[3] - q[3]);
        const double flipped = std::abs(back[0] - m[0]) + std::abs(back[1] - m[1]) + std::abs(back[2] - m[2]) +
                               std::abs(back[3] - m[3]);
        REQUIRE(std::min(same, flipped) < 1e-12);

        // Body attitude in NED depends on q only through the rotation: q and -q give the same
        // rotation matrix, so the resulting quaternions agree up to sign.
        const double lat = 0.5, lon = 1.2, theta = 0.7;
        const Quat<double> ap = C::BodyQuaternionInNED(q, lat, lon, theta);
        const Quat<double> am = C::BodyQuaternionInNED(m, lat, lon, theta);
        const Mat3<double> Rap = C::detail::QuaternionToRotationMatrix(ap);
        const Mat3<double> Ram = C::detail::QuaternionToRotationMatrix(am);
        for (int i = 0; i < 9; ++i) REQUIRE(Rap[i] == Approx(Ram[i]).margin(1e-12));

        // And it equals R_NI R_IB, built independently.
        const Mat3<double> R_NB_ref = mul(transpose(C::NEDToInertialRotationMatrix(lat, lon, theta)), Rp);
        for (int i = 0; i < 9; ++i) REQUIRE(Rap[i] == Approx(R_NB_ref[i]).margin(1e-12));
    }
}

TEST_CASE("Frames - launch quaternion columns are the body axes in ECI", "[adr0002][frames][quaternion]")
{
    // Body axes: x forward, y right, z down (aerospace default). With zero roll and a horizontal
    // heading due east, x_B = East, y_B = South, z_B = Down (right handed).
    const double lat = 0.4, lon = -0.9, theta = 1.3;
    const auto s = C::MakeLaunchStateECI(lat, lon, 0.0, kPi / 2.0, kPi / 2.0, 0.0, theta);
    const Mat3<double> R = C::detail::QuaternionToRotationMatrix(s.q_EB);
    const Mat3<double> R_IN = C::NEDToInertialRotationMatrix(lat, lon, theta);
    requireNear(V{ R[0], R[3], R[6] }, mul(R_IN, V{ 0, 1, 0 }), 1e-9);  // x_B = East
    requireNear(V{ R[1], R[4], R[7] }, mul(R_IN, V{ -1, 0, 0 }), 1e-9); // y_B = South
    requireNear(V{ R[2], R[5], R[8] }, mul(R_IN, V{ 0, 0, 1 }), 1e-9);  // z_B = Down
    REQUIRE(det(R) == Approx(1.0).epsilon(1e-12));
    requireNear(s.dir0_eci, V{ R[0], R[3], R[6] }, 1e-12);
}

// -----------------------------------------------------------------------------
// 4. Longitude wrapping and poles, within the declared domain
//    (geodetic latitude in [-pi/2, pi/2], height -100 m .. 1000 km)
// -----------------------------------------------------------------------------
TEST_CASE("Frames - longitude wraps by 2 pi without changing anything", "[adr0002][frames][domain]")
{
    for (double lat : kLats)
        for (double lon : kLons)
        {
            const V r0 = C::GeodeticToECEF(lat, lon, 1500.0);
            requireNear(C::GeodeticToECEF(lat, lon + 2.0 * kPi, 1500.0), r0, 1e-6);
            requireNear(C::GeodeticToECEF(lat, lon - 2.0 * kPi, 1500.0), r0, 1e-6);

            const Mat3<double> A = C::NEDToInertialRotationMatrix(lat, lon, 0.3);
            const Mat3<double> B = C::NEDToInertialRotationMatrix(lat, lon + 2.0 * kPi, 0.3);
            for (int i = 0; i < 9; ++i) REQUIRE(A[i] == Approx(B[i]).margin(1e-12));
        }
}

TEST_CASE("Frames - geodetic round trip, including near the date line and the poles", "[adr0002][frames][domain]")
{
    const std::array<double, 5> heights{ -100.0, 0.0, 1500.0, 100000.0, 1000000.0 };

    // Off the poles: latitude, longitude and height all return. Longitude comes back in (-pi, pi].
    for (double lat : { -1.5, -0.8, 0.0, 0.8, 1.5 })
        for (double lon : { -kPi + 1e-6, -2.0, 0.0, 2.0, kPi - 1e-6 })
            for (double h : heights)
            {
                const V r = C::GeodeticToECEF(lat, lon, h);
                double la = 0, lo = 0, hh = 0;
                C::ECEFToGeodeticWGS84<double>(r, la, lo, hh);
                REQUIRE(la == Approx(lat).margin(1e-9));
                REQUIRE(lo == Approx(lon).margin(1e-9));
                REQUIRE(hh == Approx(h).margin(1e-4));
            }

    // On the pole longitude is undefined: latitude and height must still be exact, and the
    // returned longitude must be finite and in range (any value is acceptable).
    for (double lat : { -kPi / 2.0, kPi / 2.0 })
        for (double h : heights)
        {
            const V r = C::GeodeticToECEF(lat, 0.7, h);
            REQUIRE(std::abs(r[0]) < 1e-6);
            REQUIRE(std::abs(r[1]) < 1e-6);
            double la = 0, lo = 0, hh = 0;
            C::ECEFToGeodeticWGS84<double>(r, la, lo, hh);
            REQUIRE(la == Approx(lat).margin(1e-9));
            REQUIRE(hh == Approx(h).margin(1e-4));
            REQUIRE(std::isfinite(lo));
            REQUIRE(std::abs(lo) <= kPi + 1e-12);
        }

    // A point exactly on the polar axis (x = y = 0, not the ~4e-10 m that GeodeticToECEF(pi/2) returns). The
    // height formula h = p / cos(lat) - N gave h = -N (about -6.4e6 m) there: p = 0 and cos(lat) is ~6e-17, not 0.
    // The oracle is the polar radius b = a (1 - f): a point at z = +-(b + h) is at height h above the pole.
    {
        namespace W = Aetherion::Environment::WGS84;
        const double b = W::kSemiMajorAxis_m * (1.0 - W::kFlattening);
        for (double sign : { -1.0, 1.0 })
            for (double h : heights)
            {
                double la = 0, lo = 0, hh = 0;
                C::ECEFToGeodeticWGS84<double>(V{ 0.0, 0.0, sign * (b + h) }, la, lo, hh);
                INFO("sign " << sign << ", h " << h << " m, returned " << hh << " m");
                REQUIRE(la == Approx(sign * kPi / 2.0).margin(1e-12));
                REQUIRE(hh == Approx(h).margin(1e-6));
                REQUIRE(std::isfinite(lo));
            }

        // Continuity off the axis: from 1 m down to 1e-12 m from it the height must not jump.
        for (double p : { 1.0, 1e-3, 1e-6, 1e-9, 1e-12 })
        {
            double la = 0, lo = 0, hh = 0;
            C::ECEFToGeodeticWGS84<double>(V{ p, 0.0, b + 1500.0 }, la, lo, hh);
            INFO("distance from the axis " << p << " m");
            // 1 m off the axis lowers the point by p^2 / (2 R_polar), below 1e-6 m.
            REQUIRE(hh == Approx(1500.0).margin(1e-6));
        }
    }

    // The NED basis stays a right-handed orthonormal frame at the poles.
    for (double lat : { -kPi / 2.0, kPi / 2.0 })
    {
        const Mat3<double> R = C::NEDToInertialRotationMatrix(lat, 0.7, 0.2);
        REQUIRE(det(R) == Approx(1.0).epsilon(1e-12));
        requireIdentity(mul(transpose(R), R), 1e-12);
    }
}

// -----------------------------------------------------------------------------
// 5. Rotating Earth: velocity is not just a rotation of components
//
// Reference: differentiate position in time numerically, independent of the
// transport-term formula v_I = R v_E + omega x r that the library's call sites use.
// -----------------------------------------------------------------------------
namespace {
    // Reference transport formula; lives in the test only. See the ADR-0002 inventory: the
    // library has no single canonical function for it yet.
    V velocityECEFRelativeToECI(const V& v_ecef_rel, const V& r_ecef, double theta)
    {
        const V omega_eci{ 0.0, 0.0, kOmegaE };
        const V r_eci = C::ECEFToECI(r_ecef, theta);
        return add(C::ECEFToECI(v_ecef_rel, theta), cross(omega_eci, r_eci));
    }
} // namespace

TEST_CASE("Frames - a stationary Earth-fixed point moves at omega x r in ECI", "[adr0002][frames][velocity]")
{
    const double dt = 0.5;
    for (double lat : { 0.0, 0.5, 1.2, kPi / 2.0 })
        for (double theta0 : { 0.0, 1.0, -2.0 })
        {
            const V r_ecef = C::GeodeticToECEF(lat, 0.9, 250.0); // fixed in ECEF
            // Central difference of the ECI position, theta advancing at the Earth rate.
            const V rp = C::ECEFToECI(r_ecef, theta0 + kOmegaE * dt);
            const V rm = C::ECEFToECI(r_ecef, theta0 - kOmegaE * dt);
            const V v_fd = scale(sub(rp, rm), 1.0 / (2.0 * dt));

            // The transport formula with zero relative velocity reproduces it.
            const V v_ref = velocityECEFRelativeToECI(V{ 0, 0, 0 }, r_ecef, theta0);
            requireNear(v_ref, v_fd, 1e-8);

            // Magnitude is omega * (distance from the rotation axis); zero on the axis.
            const double rho = std::hypot(r_ecef[0], r_ecef[1]);
            REQUIRE(norm(v_ref) == Approx(kOmegaE * rho).margin(1e-8));

            // Merely rotating components would give zero: a different operation, not an approximation.
            const V rotated_only = C::ECEFToECI(V{ 0, 0, 0 }, theta0);
            if (rho > 1.0) REQUIRE(norm(sub(v_ref, rotated_only)) > 1e-3);
        }
}

TEST_CASE("Frames - a point at rest in ECI moves at -omega x r relative to ECEF", "[adr0002][frames][velocity]")
{
    const double dt = 0.5, theta0 = 0.6;
    const V r_eci0{ 6.9e6, -1.1e6, 2.3e6 };
    // r_ecef(t) = ECIToECEF(r_eci0, theta0 + omega t), r_eci fixed.
    const V rp = C::ECIToECEF(r_eci0, theta0 + kOmegaE * dt);
    const V rm = C::ECIToECEF(r_eci0, theta0 - kOmegaE * dt);
    const V v_fd = scale(sub(rp, rm), 1.0 / (2.0 * dt));

    const V r_ecef = C::ECIToECEF(r_eci0, theta0);
    const V omega_ecef{ 0.0, 0.0, kOmegaE }; // Z is the rotation axis in both frames
    requireNear(v_fd, scale(cross(omega_ecef, r_ecef), -1.0), 1e-8);
}

TEST_CASE("Frames - ECEF-relative velocity maps to inertial velocity and back", "[adr0002][frames][velocity]")
{
    // A body flying due east at 300 m/s over the equator, ECEF-relative.
    const double lat = 0.0, lon = 0.3, theta = 0.8;
    const V r_ecef = C::GeodeticToECEF(lat, lon, 10000.0);
    const V v_ned{ 0.0, 300.0, 0.0 };
    const V v_ecef = C::NEDToECEF(v_ned, lat, lon);
    const V v_eci = velocityECEFRelativeToECI(v_ecef, r_ecef, theta);

    // Eastward flight adds to the Earth's own rotation speed at that radius.
    const double rho = std::hypot(r_ecef[0], r_ecef[1]);
    REQUIRE(norm(v_eci) == Approx(300.0 + kOmegaE * rho).epsilon(1e-12));

    // Inverse: subtract omega x r, then rotate components.
    const V r_eci = C::ECEFToECI(r_ecef, theta);
    const V v_rel_eci = sub(v_eci, cross(V{ 0, 0, kOmegaE }, r_eci));
    requireNear(C::ECIToECEF(v_rel_eci, theta), v_ecef, 1e-9);
}

TEST_CASE("Frames - the Earth rotation rate is the single WGS-84 value", "[adr0002][frames][constants]")
{
    REQUIRE(Aetherion::Environment::WGS84::kRotationRate_rad_s == 7.2921150e-5);
}
