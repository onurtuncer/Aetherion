// ------------------------------------------------------------------------------
// Project: Aetherion
// Copyright(c) 2025-2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: MIT
// License-Filename: LICENSE
// ------------------------------------------------------------------------------
//
// Consumer of Aetherion::Estimation only (ADR-0001): estimator headers plus the Environment code they rely on, linked
// without the Dynamics library.
// ------------------------------------------------------------------------------

#include <cstdio>

#include <Aetherion/Coordinate/InertialToLocal.h>
#include <Aetherion/Environment/Atmosphere.h>
#include <Aetherion/Estimation/EKF.h>
#include <Aetherion/Estimation/Replay/Replay.h>

int main()
{
    std::puts("estimation component: OK");
    return 0;
}
