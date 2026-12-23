// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------

#include <Aetherion/Coordinate/InertialToLocal.h>
#include <Aetherion/Coordinate/Math.h>
#include <Aetherion/Environment/WGS84.h>

namespace Aetherion::Coordinate {

    template <class Scalar>
    void ECEFToGeodeticWGS84(const Vec3<Scalar>& r_ecef,
        Scalar& lat_rad,
        Scalar& lon_rad,
        Scalar& h_m)
    {
        using detail::ArcTangent2;
        using detail::Sine;
        using detail::Cosine;
        using detail::SquareRoot;

        const Scalar x = r_ecef[0];
        const Scalar y = r_ecef[1];
        const Scalar z = r_ecef[2];

        const Scalar a = Scalar(Environment::WGS84::kSemiMajorAxis_m);
        const Scalar f = Scalar(Environment::WGS84::kFlattening);
        const Scalar e2 = Scalar(Environment::WGS84::kEccentricitySq);

        const Scalar one = Scalar(1);

        lon_rad = ArcTangent2(y, x);

        const Scalar p = SquareRoot(x * x + y * y);

        Scalar lat = ArcTangent2(z, p * (one - e2));
        Scalar h = Scalar(0);

        for (int i = 0; i < 5; ++i) {
            const Scalar sLat = Sine(lat);
            const Scalar cLat = Cosine(lat);

            const Scalar W = SquareRoot(one - e2 * sLat * sLat);
            const Scalar N = a / W;
            // Exact at every latitude, including the poles; see ECEFtoGeodetic.cpp.
            h = p * cLat + z * sLat - a * W;

            lat = ArcTangent2(z, p * (one - e2 * N / (N + h)));
        }

        lat_rad = lat;
        h_m = h;
    }

    // double is handled by the explicit specialization in ECEFtoGeodetic.cpp.
    // Add explicit instantiations here for other scalar types as needed.

} // namespace Aetherion::Coordinate
