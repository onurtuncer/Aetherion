// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

// ADR-0002: spatial power f . v is invariant only when the twist and the wrench
// are moved together to the same reference point and frame. Verified against the
// rigid-body point-velocity and moment-shift rules, written out here
// independently of the library.
//
// Convention pinned by these tests (see the finding in doc/adr/0002-inventory.rst):
// the translation r of MotionTransformMatrix / ForceTransformMatrix is the
// position of the SOURCE origin relative to the TARGET origin, in target axes.

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <Eigen/Dense>

#include "Aetherion/Spatial/Power.h"
#include "Aetherion/Spatial/Transform.h"
#include "Aetherion/Spatial/Twist.h"
#include "Aetherion/Spatial/Wrench.h"
#include "Aetherion/Spatial/WrenchShift.h"

using namespace Aetherion::Spatial;
using Catch::Approx;
using V3 = Eigen::Vector3d;
using M3 = Eigen::Matrix3d;

namespace {
    // Deterministic pseudo-random doubles in [-1, 1].
    struct Lcg
    {
        unsigned long long s = 88172645463325252ULL;
        double next()
        {
            s = s * 6364136223846793005ULL + 1442695040888963407ULL;
            return (static_cast<double>(s >> 11) / 9007199254740992.0) * 2.0 - 1.0;
        }
        V3 vec(double scale) { return V3(next(), next(), next()) * scale; }
        M3 rotation()
        {
            V3 a = vec(1.0);
            if (a.norm() < 1e-3) a = V3(1, 0, 0);
            return Eigen::AngleAxisd(2.5 * next(), a.normalized()).toRotationMatrix();
        }
    };

    Twist<double> twist(const V3& w, const V3& v)
    {
        Twist<double> t{};
        t.v << w, v;
        return t;
    }
    Wrench<double> wrench(const V3& m, const V3& f)
    {
        Wrench<double> w{};
        w.f << m, f;
        return w;
    }

    // Rigid-body rules, written directly. O and P are points of the body, d = P - O.
    Twist<double> twistAtP(const Twist<double>& at_O, const V3& d)
    {
        const V3 w = at_O.v.head<3>(), v = at_O.v.tail<3>();
        return twist(w, v + w.cross(d)); // v_P = v_O + omega x (P - O)
    }
    Wrench<double> wrenchAtP(const Wrench<double>& at_O, const V3& d)
    {
        const V3 m = at_O.f.head<3>(), f = at_O.f.tail<3>();
        return wrench(m - d.cross(f), f); // M_P = M_O - (P - O) x F
    }
} // namespace

TEST_CASE("PointShift - library rules agree with the rigid-body rules", "[adr0002][spatial][power]")
{
    Lcg g;
    for (int k = 0; k < 50; ++k)
    {
        const Twist<double> tO = twist(g.vec(2.0), g.vec(30.0));
        const Wrench<double> fO = wrench(g.vec(40.0), g.vec(500.0));
        const V3 d = g.vec(3.0); // P - O

        // r = source origin (O) relative to target origin (P) = -d, same axes (R = I).
        const Twist<double> tP = TransformMotion<double>(M3::Identity(), -d, tO);
        const Wrench<double> fP = TransformForce<double>(M3::Identity(), -d, fO);
        REQUIRE((tP.v - twistAtP(tO, d).v).norm() < 1e-12 * (1.0 + tO.v.norm()));
        REQUIRE((fP.f - wrenchAtP(fO, d).f).norm() < 1e-12 * (1.0 + fO.f.norm()));

        // ShiftWrenchToNewPoint(f_at_P, P - Q) moves a wrench from P to Q: here from O to P.
        const Wrench<double> fS = ShiftWrenchToNewPoint<double>(fO, -d);
        REQUIRE((fS.f - fP.f).norm() < 1e-12 * (1.0 + fO.f.norm()));
    }
}

TEST_CASE("PointShift - power is invariant when twist and wrench move together", "[adr0002][spatial][power]")
{
    Lcg g;
    for (int k = 0; k < 100; ++k)
    {
        const Twist<double> tO = twist(g.vec(2.0), g.vec(30.0));
        const Wrench<double> fO = wrench(g.vec(40.0), g.vec(500.0));
        const M3 R = g.rotation();
        const V3 r = g.vec(4.0);

        const double P0 = Power(fO, tO);
        const double P1 = Power(TransformForce<double>(R, r, fO), TransformMotion<double>(R, r, tO));
        REQUIRE(P1 == Approx(P0).margin(1e-9 * (1.0 + std::abs(P0))));
    }
}

TEST_CASE("PointShift - moving only one of them changes the power by exactly the moment term",
    "[adr0002][spatial][power]")
{
    Lcg g;
    for (int k = 0; k < 50; ++k)
    {
        const Twist<double> tO = twist(g.vec(2.0), g.vec(30.0));
        const Wrench<double> fO = wrench(g.vec(40.0), g.vec(500.0));
        const V3 d = g.vec(3.0);

        // Wrench shifted, twist left at O: power is paired across two points.
        const Wrench<double> fP = wrenchAtP(fO, d);
        const double mismatch = Power(fP, tO) - Power(fO, tO);
        const double predicted = -d.cross(fO.f.tail<3>()).dot(tO.v.head<3>());
        REQUIRE(mismatch == Approx(predicted).margin(1e-9 * (1.0 + std::abs(predicted))));
        // For generic data the mismatch is not small: this is the failure the ADR rules out.
        REQUIRE(std::abs(mismatch) > 1e-6);
    }
}

TEST_CASE("PointShift - shifts compose and invert", "[adr0002][spatial]")
{
    Lcg g;
    const Twist<double> tO = twist(g.vec(2.0), g.vec(30.0));
    const Wrench<double> fO = wrench(g.vec(40.0), g.vec(500.0));
    const V3 a = g.vec(3.0), b = g.vec(3.0); // P = O + a, Q = P + b

    // O -> P -> Q equals O -> Q.
    const Twist<double> t2 = twistAtP(twistAtP(tO, a), b);
    const Twist<double> t1 = twistAtP(tO, a + b);
    REQUIRE((t1.v - t2.v).norm() < 1e-12 * (1.0 + t1.v.norm()));
    const Wrench<double> f2 = wrenchAtP(wrenchAtP(fO, a), b);
    const Wrench<double> f1 = wrenchAtP(fO, a + b);
    REQUIRE((f1.f - f2.f).norm() < 1e-12 * (1.0 + f1.f.norm()));

    // And back.
    REQUIRE((twistAtP(twistAtP(tO, a), -a).v - tO.v).norm() < 1e-12 * (1.0 + tO.v.norm()));
    REQUIRE((wrenchAtP(wrenchAtP(fO, a), -a).f - fO.f).norm() < 1e-12 * (1.0 + fO.f.norm()));
}

TEST_CASE("PointShift - power does not depend on the reference point (finite perturbation)",
    "[adr0002][spatial][power]")
{
    // d/ds Power(f_P(s d), v_P(s d)) = 0 for every direction d, checked by central differences.
    Lcg g;
    const Twist<double> tO = twist(g.vec(2.0), g.vec(30.0));
    const Wrench<double> fO = wrench(g.vec(40.0), g.vec(500.0));
    const V3 d = g.vec(1.0);
    const double h = 1e-3;
    auto p = [&](double s) { return Power(wrenchAtP(fO, s * d), twistAtP(tO, s * d)); };
    REQUIRE((p(h) - p(-h)) / (2.0 * h) == Approx(0.0).margin(1e-8));
    REQUIRE(p(1.7) == Approx(p(0.0)).margin(1e-9 * (1.0 + std::abs(p(0.0)))));
}
